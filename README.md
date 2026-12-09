# MyWhoosh BLEシフター

Seeed XIAO nRF52840をBluetooth LEキーボードとして動作させ、MyWhooshのMyShift用キーを送信します。省電力スリープ機能およびBLEバッテリー残量通知（Battery Service）に対応しています。

## 配線

- シフトアップボタン: D0とGNDの間にモーメンタリスイッチを接続
- シフトダウンボタン: D1とGNDの間にモーメンタリスイッチを接続
- 内蔵プルアップを使うため、外付け抵抗は不要です
- バッテリー駆動時は、XIAO nRF52840のバッテリーパッド（BAT+ / BAT-）に3.7V（1セル）LiPoバッテリーを接続します

ボタンを押すと、D0は`K`、D1は`I`を1回送信します。MyWhooshのバージョンや設定で操作方向が異なる場合は、`src/main.cpp`の`SHIFT_UP_KEY`と`SHIFT_DOWN_KEY`を入れ替えてください。

## バッテリー残量表示機能

- XIAO nRF52840内蔵のバッテリー電圧分圧回路（`PIN_VBAT` / `VBAT_ENABLE`）で1セルLiPoバッテリーの電圧を計測し、BLE Battery Service（BAS）としてホスト側へ残量（%）を通知します。
- ペアリング先のPC・タブレット・スマートフォンのBluetooth設定画面やバッテリーウィジェット等から「MyWhoosh Shifter」の残量を確認できます。
- 残量は起動時・BLE接続直後に即時更新され、接続中は5分ごと（`src/main.cpp`の`BATTERY_UPDATE_INTERVAL_MS`）に定期更新されます。
- 測定時以外は分圧回路をOFF（`VBAT_ENABLE = HIGH`）にしてリーク電流を防いでいます。
- 使用するバッテリーの特性に合わせて残量カーブを調整したい場合は、`src/main.cpp`の`batteryMillivoltsToPercent()`内の電圧テーブルを編集してください。

## 省電力機能

- **System ON スリープ**: ボタン操作時以外はGPIOTE PORT（SENSE）割り込み待ちでCPUを低消費電力待機させます。
- **System OFF（ディープスリープ）**: 未接続のまま3分、または接続中で30分無操作が続くと自動的にディープスリープに入ります。D0またはD1のどちらかのボタンを押すと復帰し、再アドバタイズを開始します。
- **ハードウェア・BLE最適化**: 内蔵DC/DCレギュレータ有効化、接続LED無効化、内蔵QSPIフラッシュのDeep Power-Down移行、BLE送信出力（`0dBm`）および接続間隔・Slave Latencyの最適化を行っています。

## ビルドと利用

1. `platformio run`でビルドし、XIAO nRF52840へ書き込みます。
2. PC/タブレットのBluetooth設定から「MyWhoosh Shifter」をペアリングします。
3. MyWhooshでMyShiftを有効にし、D0/D1のボタンで動作を確認します。
