// デモ用の模擬信号。拡張ボードがないときに、リングへ周期波形を書いておく
#pragma once
#include <math.h>
#include "acq.h"
inline void simFill(uint16_t* ring, const AcqCfg& c) {
  static uint32_t rnd = 1;
  const float w = 2 * (float)M_PI / RING_WORDS;
  for (uint32_t i = 0; i < RING_WORDS; i++) {
    int ch = c.chMask == 3 ? (int)(i & 1) : (c.chMask == 2);
    float v;
    if (ch == 0) v = 1.2f * sinf(w * ((i * 4) % RING_WORDS));             // 約1.24kHz 正弦波 2.4Vpp
    else {                                                                 // 同じ周波数の方形波 0-3.3V (RCでなまる)
      uint32_t T = RING_WORDS / 4, p = i % T;
      float e = 400.f;
      v = p < T / 2 ? 3.3f * (1 - expf(-(float)p / e)) : 3.3f * expf(-(float)(p - T / 2) / e);
    }
    rnd = rnd * 1664525 + 1013904223;
    int k = (int)floorf(v / c.sc[ch].lsb + c.sc[ch].zero + ((rnd >> 16) / 65536.f - .5f) * 2.2f + .5f);
    k = k < 0 ? 0 : k > 1023 ? 1023 : k;
    ring[i] = (uint16_t)((1023 - k) << DATA_SHIFT | (ch ? BIT_CHID : 0));
  }
}
