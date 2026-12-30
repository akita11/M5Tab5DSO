# M5Tab5DSO ファームウエア

M5Stack Tab5 + 拡張ボード(rev 0.6)用。PlatformIO + M5Unified。

## 書き込み

VSCodeのPlatformIOで `FW` フォルダを開き、Upload を実行する。初回はESP32-P4用のプラットフォーム(pioarduino版)とライブラリを自動で取得する。

拡張ボードが見つからないときは、模擬信号で動く **DEMO** 表示になる。Tab5だけでも画面と操作を試せる。

## 最初に一度だけ行うこと (UTILITY)

1. **CH/CLOCK CHECK**: CH1だけに1V以上(乾電池など)を加えて実行する。どちらの標本がCH1かと、データを読むクロックのエッジを決める
2. **ZERO CAL**: 両CHをGNDに短絡して実行する。DIPスイッチの1:2と1:20のそれぞれで行う
3. **CH1/CH2 GAIN TRIM**: 基準の電圧をDMMで測り、値が合うように調整する(0.1%刻み、減衰比ごと)
4. トリマコンデンサ: CAL端子の1kHz方形波を入れ、角が平らになるように回す

結果は変更の3秒後に保存される。DEFAULT SETUPを実行しても校正値は残る。

## 操作

| 操作 | はたらき |
|---|---|
| 下のタブ | メニューを開く。同じタブをもう一度押すと、つまみの対象が切り替わる(V/div⇔位置、T/div⇔水平位置 など) |
| つまみ | 橙色の枠の項目を変える。画面の − / + でも同じ(押し続けると連続) |
| 波形を上下 / 左右にドラッグ | 選択中のCHの位置 / 水平位置 |
| 左の番号 / 右のT をドラッグ | CHの位置 / トリガレベル |
| 2本指を横 / 縦に広げる | T/div / V/div |
| RUN/STOP, SINGLE, AUTO SET, DSO/DMM | 右上のボタン。STOP中も拡大・移動できる |

## 仕様

- 時間軸 500ns〜5s/div。100ms/div以上はロール表示(トリガがAUTOのとき)
- 電圧軸 1:2で20mV〜500mV/div、1:20で100mV〜5V/div。表示範囲に合わせて利得を自動で選ぶ(1:20の200mV以下は拡大表示)
- トリガ: CH1/CH2、立上り/立下り/両方、AUTO/NORMAL/SINGLE、ホールドオフ
- 取り込み: SAMPLE / PEAK(初期値) / HI-RES、平均2〜64回
- 測定: Vpp Max Min Mean RMS Freq Period +Width Rise Fall Duty、カーソル(時間/電圧)、X-Y、FFT
- DMM: 2ch同時、DC / AC / AC+DC、自動レンジ、最大最小、HOLD、相対値、推移グラフ

## 実機に合わせて変える定数 (src/config.h)

- `ENC_DIR`: つまみの向き
- `SCREEN_ROTATION`: 画面の上下

USBシリアル(115200)に5秒ごとに動作状況が出る。`overrun` が増え続けるときは取り込みの処理が間に合っていない。`draw` は波形の更新回数、`calc` `plot` は1回あたりの計算と描画の時間。DEMOでも `acq load` は実際の取り込みと同じ処理量で測る。

## 構成

- `acq.*` 取り込みエンジン(間引き・トリガ・DMM集計)、`scope_math.*` 測定・補間・FFT。どちらもハードウエアに依存しない
- `app.*` 設定と操作、`ui.cpp` 描画
- `hw_tab5.*` PARLIO+DMA、PCA9555、エンコーダ、保存
- `test_host/run.sh` エンジンの自動テスト、`test_host/shots.sh` 画面をPNGに出力(LinuxまたはWSL。後者はSDL2が必要)
