// Tab5と拡張ボードの実装 (PARLIO+DMA取り込み, PCA9555, エンコーダ, CAL出力, 設定の保存)
#pragma once
#include "app.h"
struct Tab5Hw : HwIf {
  bool begin(Acq* acq);                 // 戻り値: 拡張ボードが見つかったか
  void setAnalog(int g1, int g2, uint8_t chMask) override;
  bool div20(int ch) override;
  int encoder() override;
  void setCal(bool on) override;
  void setEdge(bool neg) override;
  void setBright(int pct) override;
  bool load(void* p, size_t n) override;
  void save(const void* p, size_t n) override;
  bool demo() override { return demo_; }
  void acqChanged(const AcqCfg& c) override;
  bool blitColumn(int x, int y, int n, const uint16_t* b) override;
  bool blitSprite(int x, int y, int w, int h, const uint16_t* src) override;
  void blitInvalidate() override;
  void blitDone(int x, int y, int w, int h) override;
  bool flush() override;
  uint32_t micros() override;
  void initBlit();                      // 画面メモリの並びを調べる
  bool fast() const { return fb_; }
  uint16_t* ring = nullptr;
 private:
  bool startDma();
  void stopDma();
  static void acqTask(void*);
  static void ioTask(void*);
  void readInputs();
  bool demo_ = true, neg_ = false;
  Acq* acq_ = nullptr;
  uint32_t* seg_ = nullptr;             // 縦16画素ごとの内容の要約
  int fx0_ = 9999, fx1_ = -1;           // まだ反映していない範囲(x)
  bool swap_ = false;                   // 画素のバイト順が逆か
  uint16_t* fb_ = nullptr;              // 画面(0,0)の画素
  int dx_ = 0, dy_ = 0;                 // x, y が1増えたときの画素の移動量
};
