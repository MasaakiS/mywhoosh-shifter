# MyWhoosh BLEシフター

Seeed XIAO nRF52840をBluetooth LEキーボードとして動作させ、MyWhooshのMyShift用キーを送信します。

## 配線

- シフトアップボタン: D0とGNDの間にモーメンタリスイッチを接続
- シフトダウンボタン: D1とGNDの間にモーメンタリスイッチを接続
- 内蔵プルアップを使うため、外付け抵抗は不要です

ボタンを押すと、D0は`K`、D1は`I`を1回送信します。MyWhooshのバージョンや設定で操作方向が異なる場合は、`src/main.cpp`の`SHIFT_UP_KEY`と`SHIFT_DOWN_KEY`を入れ替えてください。

## ビルドと利用

1. `platformio run`でビルドし、XIAO nRF52840へ書き込みます。
2. PC/タブレットのBluetooth設定から「MyWhoosh Shifter」をペアリングします。
3. MyWhooshでMyShiftを有効にし、D0/D1のボタンで動作を確認します。
