// 波形の描画用の計算と自動測定(ハードウエア非依存)
#pragma once
#include <math.h>
#include "acq.h"

static const int PLOT_W = 1000;

struct Meas {
  bool ok = false, clip = false;
  float vmax = NAN, vmin = NAN, vpp = NAN, mean = NAN, rms = NAN, top = NAN, base = NAN;
  float freq = NAN, period = NAN, duty = NAN, pwidth = NAN, rise = NAN, fall = NAN;
};

float ptVolt(const Frame& f, int ch, int i);                 // i番目の点の電圧(最小と最大の中央)
// 画面の列ごとの電圧の範囲。lo[x] > hi[x] はデータなし
void curveColumns(const Frame& f, int ch, float tLeft, float tPerPx, bool sinc, float* lo, float* hi);
Meas measure(const Frame& f, int ch, float tFrom, float tTo);
// ハン窓のFFT。outDb: 0..n/2-1 [dBV(実効値)]。戻り値=使った点数(2の冪)
int spectrum(const Frame& f, int ch, float* outDb, int maxN, float* work);
