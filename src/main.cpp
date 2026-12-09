// ============================================================================
// MyWhoosh Shifter (Seeed Studio XIAO nRF52840 / Adafruit Bluefruit)
// ----------------------------------------------------------------------------
// 概要:
//   2つのタクトスイッチ (D0: シフトアップ 'k', D1: シフトダウン 'i') を
//   BLE HID キーボードとして送信し、あわせて BLE バッテリーサービス (BAS) で
//   LiPo バッテリー残量をホストへ通知するファームウェア。
//
// 主な省電力設計:
//   1. GPIOTE PORT (SENSE) 割り込み + FreeRTOS タスク通知による System ON 待機
//   2. 無操作タイムアウトによる System OFF (ディープスリープ) とボタン復帰
//   3. 内蔵 DC/DC コンバータ有効化・接続 LED 無効化・BLE 送信出力/接続間隔の最適化
//   4. 内蔵 QSPI フラッシュ (P25Q16H) の Deep Power-Down (0xB9) 移行
//   5. バッテリー測定時のみ VBAT_ENABLE を LOW にして分圧抵抗のリーク電流を防止
// ============================================================================

#include <Arduino.h>
#include <bluefruit.h>
#include <nrf_gpio.h>
#include <nrf_soc.h>

namespace {

// ----------------------------------------------------------------------------
// ボタン・キー割り当て設定
// ----------------------------------------------------------------------------
constexpr uint8_t SHIFT_UP_PIN = D0;       // シフトアップ用ボタン接続ピン (内部プルアップ、押下でLOW)
constexpr uint8_t SHIFT_DOWN_PIN = D1;     // シフトダウン用ボタン接続ピン (内部プルアップ、押下でLOW)
constexpr char SHIFT_UP_KEY = 'k';         // MyWhoosh シフトアップに割り当てる送信キー
constexpr char SHIFT_DOWN_KEY = 'i';       // MyWhoosh シフトダウンに割り当てる送信キー
constexpr uint32_t DEBOUNCE_MS = 25;       // チャタリング除去の確定待ち時間 [ms]
constexpr uint32_t ACTIVE_POLL_MS = 5;     // ボタン押下中・デバウンス中の確認周期 [ms]

// ----------------------------------------------------------------------------
// BLE 通信・省電力設定（用途に応じて調整可能）
// ----------------------------------------------------------------------------
// 電波強度 [dBm] (+4dBm -> 0dBm に抑えて消費電流を削減。途切れる場合は 4 に戻す)
constexpr int8_t BLE_TX_POWER_DBM = 0;
// 接続間隔 [ms] (小さいほど低遅延だが消費電力増。15〜30ms はシフター用途のバランス値)
constexpr uint16_t BLE_CONN_INTERVAL_MIN_MS = 15;
constexpr uint16_t BLE_CONN_INTERVAL_MAX_MS = 30;
// Slave Latency (データ未送信時に最大4回まで接続イベントをスキップして節電)
constexpr uint16_t BLE_CONN_SLAVE_LATENCY = 4;
// 切断検出タイムアウト [ms] (Slave Latency 利用時は十分長めに設定する)
constexpr uint16_t BLE_CONN_SUPERVISION_TIMEOUT_MS = 4000;
// アドバタイズ間隔 [0.625ms 単位]: 起動後30秒は高速(20ms)、以降は低速(500ms)で省電力化
constexpr uint16_t BLE_ADV_INTERVAL_FAST = 32;   // 32 * 0.625ms = 20ms
constexpr uint16_t BLE_ADV_INTERVAL_SLOW = 800;  // 800 * 0.625ms = 500ms
constexpr uint16_t BLE_ADV_FAST_TIMEOUT_SEC = 30;

// ----------------------------------------------------------------------------
// 自動ディープスリープ (System OFF) タイムアウト設定
// ----------------------------------------------------------------------------
constexpr uint32_t IDLE_SLEEP_DISCONNECTED_MS = 3UL * 60UL * 1000UL;  // 未接続のまま3分で System OFF
constexpr uint32_t IDLE_SLEEP_CONNECTED_MS = 30UL * 60UL * 1000UL;    // 接続中で30分無操作なら System OFF

// ----------------------------------------------------------------------------
// バッテリー残量計測設定 (XIAO nRF52840 内蔵 VBAT 分圧回路向け)
// ----------------------------------------------------------------------------
constexpr uint32_t BATTERY_UPDATE_INTERVAL_MS = 5UL * 60UL * 1000UL;  // 接続中の定期更新間隔 (5分)
constexpr uint8_t BATTERY_ADC_SAMPLES = 4;                            // ノイズ低減のための平均化サンプル数
constexpr uint32_t BATTERY_ADC_REF_MV = 2400;                         // 内部基準電圧 2.4V (AR_INTERNAL_2_4) [mV]
constexpr uint32_t BATTERY_ADC_MAX = 4096;                            // 12bit ADC の最大値 (2^12)
constexpr uint32_t BATTERY_DIVIDER_NUM = 1510;                        // 内蔵分圧抵抗の分子 (1MΩ + 510kΩ = 1510kΩ)
constexpr uint32_t BATTERY_DIVIDER_DEN = 510;                         // 内蔵分圧抵抗の分母 (510kΩ)

// ----------------------------------------------------------------------------
// BLE サービス・グローバル状態
// ----------------------------------------------------------------------------
BLEDis deviceInfo;         // Device Information Service (メーカー名・モデル名)
BLEBas batteryService;     // Battery Service (残量 % を通知)
BLEHidAdafruit bleHid;     // HID Keyboard Service (キー入力を送信)

TaskHandle_t loopTaskHandle = nullptr;     // ISR・BLEコールバックから loop() を起こすためのハンドル
volatile uint32_t lastActivityAt = 0;      // 最後にボタン操作・接続/切断があった時刻 [ms]
volatile bool batteryReportPending = false; // BLE接続直後にバッテリー残量を強制通知するフラグ
uint32_t lastBatteryUpdateAt = 0;          // 最後にバッテリー残量を更新した時刻 [ms]
uint8_t lastBatteryPercent = 255;          // 前回通知した残量 (255 = 未計測の初期値)

// ボタンごとのデバウンス状態
struct Button {
  uint8_t pin;            // Arduino ピン番号
  char key;               // 押下確定時に送信する文字
  uint8_t lastReading;    // 直前の生のデジタル読み取り値
  uint8_t stableReading;  // デバウンス確定済みの状態 (HIGH: 離, LOW: 押)
  uint32_t lastChangeAt;  // lastReading が最後に変化した時刻 [ms]
};

Button shiftUpButton{SHIFT_UP_PIN, SHIFT_UP_KEY, HIGH, HIGH, 0};
Button shiftDownButton{SHIFT_DOWN_PIN, SHIFT_DOWN_KEY, HIGH, HIGH, 0};

// ----------------------------------------------------------------------------
// GPIOTE PORT 割り込み制御
// ----------------------------------------------------------------------------

// PORT イベント割り込みを有効化する（System ON スリープに入る直前に呼ぶ）
void enableButtonPortInterrupt() {
  NRF_GPIOTE->EVENTS_PORT = 0;
  NRF_GPIOTE->INTENSET = GPIOTE_INTENSET_PORT_Msk;
}

// PORT イベント割り込みを無効化する（ボタン押下中の連続割り込みやスリープ移行前に呼ぶ）
void disableButtonPortInterrupt() {
  NRF_GPIOTE->INTENCLR = GPIOTE_INTENCLR_PORT_Msk;
  NRF_GPIOTE->EVENTS_PORT = 0;
}

// ----------------------------------------------------------------------------
// 内蔵 QSPI フラッシュの省電力化
// ----------------------------------------------------------------------------

// XIAO nRF52840 内蔵 QSPI フラッシュ (P25Q16H) を Deep Power-Down 状態にする。
// ハードウェア QSPI ペリフェラルではなくソフト SPI で 0xB9 コマンドを送ることで、
// 既にスリープ状態でもハングせず確実に完了させる。
void putQspiFlashToSleep() {
  pinMode(PIN_QSPI_CS, OUTPUT);
  digitalWrite(PIN_QSPI_CS, HIGH);
  pinMode(PIN_QSPI_SCK, OUTPUT);
  digitalWrite(PIN_QSPI_SCK, LOW);
  pinMode(PIN_QSPI_IO0, OUTPUT);
  digitalWrite(PIN_QSPI_IO0, LOW);
  pinMode(PIN_QSPI_IO1, INPUT);
  pinMode(PIN_QSPI_IO2, OUTPUT);
  digitalWrite(PIN_QSPI_IO2, HIGH);  // WP# = HIGH (ライトプロテクト無効)
  pinMode(PIN_QSPI_IO3, OUTPUT);
  digitalWrite(PIN_QSPI_IO3, HIGH);  // HOLD# = HIGH (ホールド無効)
  delayMicroseconds(5);

  // CS を LOW にしてコマンド送信開始 (SPI Mode 0, MSB first)
  digitalWrite(PIN_QSPI_CS, LOW);
  delayMicroseconds(2);

  constexpr uint8_t kDeepPowerDownCmd = 0xB9;
  for (int8_t bit = 7; bit >= 0; --bit) {
    digitalWrite(PIN_QSPI_IO0, (kDeepPowerDownCmd & (1U << bit)) ? HIGH : LOW);
    delayMicroseconds(1);
    digitalWrite(PIN_QSPI_SCK, HIGH);
    delayMicroseconds(1);
    digitalWrite(PIN_QSPI_SCK, LOW);
    delayMicroseconds(1);
  }

  // CS 立ち上がりで Deep Power-Down 実行。データシート規定 tDP (3us) 以上待つ
  digitalWrite(PIN_QSPI_CS, HIGH);
  delayMicroseconds(10);

  // CS は HIGH (非選択) を維持し、他の QSPI ピンは入力バッファ切断してリーク電流を防止
  nrf_gpio_cfg_default(g_ADigitalPinMap[PIN_QSPI_SCK]);
  nrf_gpio_cfg_default(g_ADigitalPinMap[PIN_QSPI_IO0]);
  nrf_gpio_cfg_default(g_ADigitalPinMap[PIN_QSPI_IO1]);
  nrf_gpio_cfg_default(g_ADigitalPinMap[PIN_QSPI_IO2]);
  nrf_gpio_cfg_default(g_ADigitalPinMap[PIN_QSPI_IO3]);
}

// ----------------------------------------------------------------------------
// タスク起床・アクティビティ記録・BLE コールバック
// ----------------------------------------------------------------------------

// 別タスク (BLE コールバック等) からスリープ中の loop() タスクを起床させる
void wakeLoopTask() {
  if (loopTaskHandle != nullptr) {
    xTaskNotifyGive(loopTaskHandle);
  }
}

// 無操作タイマーの基準時刻を現在時刻に更新する
void recordActivity() {
  lastActivityAt = millis();
}

// BLE 接続時に呼ばれるコールバック (ada_callback タスク上で実行)
void onBleConnect(uint16_t connHandle) {
  (void)connHandle;
  recordActivity();
  batteryReportPending = true;  // 接続直後に最新のバッテリー残量をホストへ送る
  wakeLoopTask();
}

// BLE 切断時に呼ばれるコールバック (ada_callback タスク上で実行)
void onBleDisconnect(uint16_t connHandle, uint8_t reason) {
  (void)connHandle;
  (void)reason;
  recordActivity();
  wakeLoopTask();  // 未接続用タイムアウト (3分) へ切り替えるため loop() を起こす
}

// ----------------------------------------------------------------------------
// ボタン初期化・デバウンス・キー送信
// ----------------------------------------------------------------------------

// ボタンピンをプルアップ入力＋LOW検知 (SENSE) で初期化する。
// 高消費電流な GPIOTE IN イベント (attachInterrupt) を避け、
// 超低消費電力な PORT (SENSE) 割り込みを利用する。
void initializeButton(Button& button) {
  nrf_gpio_cfg_sense_input(g_ADigitalPinMap[button.pin],
                           NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW);
  button.lastReading = digitalRead(button.pin);
  button.stableReading = button.lastReading;
  button.lastChangeAt = millis();
}

// デバウンス処理を行い、ボタンが「離 -> 押」に確定した瞬間だけ true を返す
bool wasPressed(Button& button, uint32_t now) {
  const uint8_t reading = digitalRead(button.pin);
  if (reading != button.lastReading) {
    button.lastReading = reading;
    button.lastChangeAt = now;
  }

  // 状態変化なし、またはデバウンス時間未経過なら確定しない
  if (reading == button.stableReading ||
      now - button.lastChangeAt < DEBOUNCE_MS) {
    return false;
  }

  button.stableReading = reading;
  return reading == LOW;
}

// ボタンが押下中、またはデバウンス遷移中かどうかを返す。
// true の間は System ON スリープに入らず短周期ポーリングを継続する。
bool isButtonActive(const Button& button) {
  return digitalRead(button.pin) == LOW ||
         button.lastReading != button.stableReading ||
         button.stableReading == LOW;
}

// BLE 接続中であれば指定した1文字を HID キーボード入力として送信する
void sendKey(char key) {
  if (!Bluefruit.connected()) {
    return;
  }

  const char sequence[] = {key, '\0'};
  bleHid.keySequence(sequence);
}

// ----------------------------------------------------------------------------
// バッテリー残量計測・変換・BLE 通知
// ----------------------------------------------------------------------------

// VBAT ピンの ADC を複数回サンプリングし、バッテリー電圧 [mV] を返す
uint16_t readBatteryMillivolts() {
  digitalWrite(VBAT_ENABLE, LOW);  // Active LOW: 分圧回路を有効化
  delay(2);                        // 分圧回路の電圧安定待ち

  uint32_t sum = 0;
  for (uint8_t i = 0; i < BATTERY_ADC_SAMPLES; ++i) {
    sum += analogRead(PIN_VBAT);
  }

  digitalWrite(VBAT_ENABLE, HIGH);  // 測定終了後すぐ OFF にしてリーク電流を遮断

  // FPU を使わず整数演算 (四捨五入) で mV に変換する:
  // Vbat[mV] = (sum / SAMPLES) * (REF_MV / ADC_MAX) * (DIVIDER_NUM / DIVIDER_DEN)
  const uint64_t numerator =
      static_cast<uint64_t>(sum) * BATTERY_ADC_REF_MV * BATTERY_DIVIDER_NUM;
  const uint64_t denominator =
      static_cast<uint64_t>(BATTERY_ADC_SAMPLES) * BATTERY_ADC_MAX * BATTERY_DIVIDER_DEN;
  return static_cast<uint16_t>((numerator + denominator / 2) / denominator);
}

// 1セル LiPo の放電カーブ (折れ線近似テーブル) を使って電圧 [mV] を残量 [%] に変換する
uint8_t batteryMillivoltsToPercent(uint16_t mv) {
  struct VoltagePoint {
    uint16_t mv;
    uint8_t percent;
  };
  // 降順に並べた電圧-残量対応表（使用するバッテリー特性に合わせて微調整可能）
  static constexpr VoltagePoint kCurve[] = {
      {4120, 100}, {4080, 95}, {4040, 90}, {3980, 80}, {3920, 70},
      {3870, 60},  {3840, 50}, {3800, 40}, {3770, 30}, {3730, 20},
      {3690, 10},  {3610, 5},  {3300, 0},
  };

  if (mv >= kCurve[0].mv) {
    return 100;
  }
  constexpr size_t kCount = sizeof(kCurve) / sizeof(kCurve[0]);
  if (mv <= kCurve[kCount - 1].mv) {
    return 0;
  }

  // 該当区間を探して線形補間する
  for (size_t i = 0; i + 1 < kCount; ++i) {
    if (mv >= kCurve[i + 1].mv) {
      const uint16_t highMv = kCurve[i].mv;
      const uint16_t lowMv = kCurve[i + 1].mv;
      const uint8_t highPct = kCurve[i].percent;
      const uint8_t lowPct = kCurve[i + 1].percent;
      const uint32_t scaled =
          static_cast<uint32_t>(mv - lowMv) * (highPct - lowPct);
      return static_cast<uint8_t>(lowPct + scaled / (highMv - lowMv));
    }
  }
  return 0;
}

// バッテリー残量を計測し、前回値から変化したか forceNotify=true の場合に BLE へ反映・通知する
void updateBatteryLevel(bool forceNotify) {
  const uint8_t percent = batteryMillivoltsToPercent(readBatteryMillivolts());
  lastBatteryUpdateAt = millis();

  if (percent != lastBatteryPercent || forceNotify) {
    lastBatteryPercent = percent;
    batteryService.write(percent);
    if (Bluefruit.connected()) {
      batteryService.notify(percent);
    }
  }
}

// ----------------------------------------------------------------------------
// BLE アドバタイズ・ディープスリープ (System OFF)
// ----------------------------------------------------------------------------

// HID キーボードとしての BLE アドバタイズを構成・開始する
void startAdvertising() {
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addAppearance(BLE_APPEARANCE_HID_KEYBOARD);
  Bluefruit.Advertising.addService(bleHid);
  Bluefruit.Advertising.addName();

  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(BLE_ADV_INTERVAL_FAST, BLE_ADV_INTERVAL_SLOW);
  Bluefruit.Advertising.setFastTimeout(BLE_ADV_FAST_TIMEOUT_SEC);
  Bluefruit.Advertising.start(0);  // 0 = タイムアウトなしで継続（System OFF 側で時間管理）
}

// BLE・周辺回路を安全に停止して nRF52840 の System OFF (数uA以下) へ移行する。
// 復帰はどちらかのシフトボタン押下によるリセット起動となる。
void enterDeepSleep() {
  Bluefruit.Advertising.restartOnDisconnect(false);
  Bluefruit.Advertising.stop();

  if (Bluefruit.connected()) {
    Bluefruit.disconnect(Bluefruit.connHandle());
    delay(100);  // 切断パケット送信完了待ち
  }

  disableButtonPortInterrupt();
  NVIC_DisableIRQ(GPIOTE_IRQn);

  // ボタンが押されたまま即復帰しないよう、離されるまで待機（最大2秒）
  const uint32_t waitStart = millis();
  while ((digitalRead(shiftUpButton.pin) == LOW ||
          digitalRead(shiftDownButton.pin) == LOW) &&
         (millis() - waitStart < 2000)) {
    delay(10);
  }

  // どちらのシフトボタンを押しても System OFF から復帰できるよう SENSE を設定
  nrf_gpio_cfg_sense_input(g_ADigitalPinMap[shiftUpButton.pin],
                           NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW);
  nrf_gpio_cfg_sense_input(g_ADigitalPinMap[shiftDownButton.pin],
                           NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW);

  putQspiFlashToSleep();
  digitalWrite(VBAT_ENABLE, HIGH);  // スリープ中の分圧回路リーク電流を防止

  sd_power_system_off();
  // 通常ここには戻らないが、デバッグ接続時などで System OFF にならない場合の安全策
  while (true) {
    waitForEvent();
  }
}

}  // namespace

// ----------------------------------------------------------------------------
// GPIOTE 割り込みハンドラ (System ON スリープからのボタン起床)
// ----------------------------------------------------------------------------
extern "C" void GPIOTE_IRQHandler(void) {
  if (NRF_GPIOTE->EVENTS_PORT) {
    NRF_GPIOTE->EVENTS_PORT = 0;
    // ボタン押下中 (LOW 継続中) に割り込みが連発しないよう一時停止。
    // loop() 側で次のスリープ待機に入る直前に再有効化する。
    NRF_GPIOTE->INTENCLR = GPIOTE_INTENCLR_PORT_Msk;

    if (loopTaskHandle != nullptr) {
      BaseType_t higherPriorityTaskWoken = pdFALSE;
      vTaskNotifyGiveFromISR(loopTaskHandle, &higherPriorityTaskWoken);
      portYIELD_FROM_ISR(higherPriorityTaskWoken);
    }
  }
  __DSB();  // レジスタ書き込み完了を保証し、割り込みの二重発火を防止
}

// ----------------------------------------------------------------------------
// 初期化処理
// ----------------------------------------------------------------------------
void setup() {
  // ISR や BLE コールバックから loop() タスクへ通知できるようハンドルを保存
  loopTaskHandle = xTaskGetCurrentTaskHandle();

  // 未使用の内蔵 QSPI フラッシュをスリープさせて待機電流を削減
  putQspiFlashToSleep();

  // バッテリー電圧測定用のピンと ADC 設定 (12bit / 2.4V 内部基準)
  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, HIGH);  // 測定時以外は分圧回路を OFF にして省電力化
  analogReference(AR_INTERNAL_2_4);
  analogReadResolution(12);
  analogSampleTime(40);

  // シフトボタンの初期化と低消費電力 PORT 割り込みの設定
  initializeButton(shiftUpButton);
  initializeButton(shiftDownButton);

  NVIC_DisableIRQ(GPIOTE_IRQn);
  NVIC_ClearPendingIRQ(GPIOTE_IRQn);
  // SoftDevice + FreeRTOS の FromISR API を安全に呼べる割り込み優先度 (6) を指定
  NVIC_SetPriority(GPIOTE_IRQn, 6);
  NVIC_EnableIRQ(GPIOTE_IRQn);
  enableButtonPortInterrupt();

  // BLE スタックの初期化と省電力パラメータ設定
  Bluefruit.autoConnLed(false);  // 接続/アドバタイズ LED を無効化して数 mA 削減
  Bluefruit.begin();
  sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE);  // 内蔵 DC/DC レギュレータを有効化

  Bluefruit.setTxPower(BLE_TX_POWER_DBM);
  Bluefruit.setName("MyWhoosh Shifter");

  Bluefruit.Periph.setConnIntervalMS(BLE_CONN_INTERVAL_MIN_MS, BLE_CONN_INTERVAL_MAX_MS);
  Bluefruit.Periph.setConnSlaveLatency(BLE_CONN_SLAVE_LATENCY);
  Bluefruit.Periph.setConnSupervisionTimeoutMS(BLE_CONN_SUPERVISION_TIMEOUT_MS);
  Bluefruit.Periph.setConnectCallback(onBleConnect);
  Bluefruit.Periph.setDisconnectCallback(onBleDisconnect);

  // 各 GATT サービスを開始
  deviceInfo.setManufacturer("DIY");
  deviceInfo.setModel("XIAO nRF52840 MyWhoosh Shifter");
  deviceInfo.begin();

  batteryService.begin();
  updateBatteryLevel(true);  // 起動時の初期バッテリー残量を設定

  bleHid.begin();
  startAdvertising();
  recordActivity();
}

// ----------------------------------------------------------------------------
// メインループ (イベント駆動 + System ON / System OFF スリープ制御)
// ----------------------------------------------------------------------------
void loop() {
  // 1. ボタン押下のデバウンス判定とキー送信
  const uint32_t now = millis();
  if (wasPressed(shiftUpButton, now)) {
    recordActivity();
    sendKey(shiftUpButton.key);
  }
  if (wasPressed(shiftDownButton, now)) {
    recordActivity();
    sendKey(shiftDownButton.key);
  }

  // デバウンス処理中またはボタン押下中は短周期で状態を確認し続ける
  if (isButtonActive(shiftUpButton) || isButtonActive(shiftDownButton)) {
    delay(ACTIVE_POLL_MS);
    return;
  }

  // 2. 接続中のバッテリー残量更新 (接続直後または定期更新間隔の経過時)
  const bool connected = Bluefruit.connected();
  if (connected &&
      (batteryReportPending ||
       now - lastBatteryUpdateAt >= BATTERY_UPDATE_INTERVAL_MS)) {
    const bool forceNotify = batteryReportPending;
    batteryReportPending = false;
    updateBatteryLevel(forceNotify);
  }

  // 3. 無操作タイムアウト判定 (経過していれば System OFF へ移行)
  const uint32_t timeoutMs =
      connected ? IDLE_SLEEP_CONNECTED_MS : IDLE_SLEEP_DISCONNECTED_MS;
  const uint32_t elapsedMs = now - lastActivityAt;
  if (elapsedMs >= timeoutMs) {
    enterDeepSleep();
  }

  // 4. 次のイベント (ボタン割り込み・バッテリー更新・スリープタイムアウト) までの待機時間を算出
  uint32_t waitMs = timeoutMs - elapsedMs;
  if (connected) {
    const uint32_t batteryElapsedMs = millis() - lastBatteryUpdateAt;
    const uint32_t batteryRemainingMs =
        (batteryElapsedMs >= BATTERY_UPDATE_INTERVAL_MS)
            ? 0
            : (BATTERY_UPDATE_INTERVAL_MS - batteryElapsedMs);
    if (batteryRemainingMs < waitMs) {
      waitMs = batteryRemainingMs;
    }
  }

  // 5. System ON スリープ待機に入る前に PORT 割り込みを再有効化。
  //    有効化直前のボタン押下を取りこぼさないよう状態を再確認してから寝る。
  enableButtonPortInterrupt();
  if (isButtonActive(shiftUpButton) || isButtonActive(shiftDownButton)) {
    disableButtonPortInterrupt();
    delay(ACTIVE_POLL_MS);
    return;
  }

  // 次の通知または waitMs 経過まで FreeRTOS の tickless idle (System ON スリープ) で待機
  ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(waitMs));
}
