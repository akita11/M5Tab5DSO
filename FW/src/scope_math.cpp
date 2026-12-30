#include "scope_math.h"
#include <math.h>
#include <algorithm>

static inline float toV(const Scale& s, float q4) { return (q4 * (1 / 16.f) - s.zero) * s.lsb; }
float ptVolt(const Frame& f, int ch, int i) { const Pt& p = f.p[ch][i]; return toV(f.sc[ch], (p.mn + p.mx) * .5f); }

// 8点の窓付きsinc補間の係数表 (32分割)
static float kSinc[33][8];
static void initSinc() {
  static bool ok = false;
  if (ok) return;
  for (int i = 0; i <= 32; i++) {
    float fr = i / 32.f, sum = 0;
    for (int k = 0; k < 8; k++) {
      float x = (k - 3) - fr, w = 0.5f + 0.5f * cosf((float)M_PI * x / 4.5f);
      float s = fabsf(x) < 1e-6f ? 1 : sinf((float)M_PI * x) / ((float)M_PI * x);
      sum += kSinc[i][k] = s * w;
    }
    for (float& v : kSinc[i]) v /= sum;
  }
  ok = true;
}

void curveColumns(const Frame& f, int ch, float tLeft, float tPerPx, bool sinc, float* lo, float* hi) {
  initSinc();
  const Pt* p = f.p[ch];
  const Scale sc = f.sc[ch];
  const int n = f.n;
  const float step = tPerPx / f.dt;                 // 1列あたりの点数
  float pos = (tLeft - f.t0[ch]) / f.dt;
  auto at = [&](float x, float& v) -> bool {        // 点の番号xでの値(コードx16)
    if (x < 0 || x > n - 1) return false;
    int i = (int)x;
    float fr = x - i;
    if (sinc && i >= 3 && i + 4 < n) {
      const float* k = kSinc[(int)(fr * 32 + .5f)];
      v = 0;
      for (int j = 0; j < 8; j++) v += k[j] * p[i - 3 + j].mn;
      return true;
    }
    if (i >= n - 1) { v = (p[n - 1].mn + p[n - 1].mx) * .5f; return true; }
    float a = (p[i].mn + p[i].mx) * .5f, b = (p[i + 1].mn + p[i + 1].mx) * .5f;
    v = a + (b - a) * fr;
    return true;
  };
  float vl = 0;
  bool okl = at(pos, vl);
  for (int x = 0; x < PLOT_W; x++) {
    float x1 = pos + step * (x + 1), x0 = pos + step * x, vr = 0;
    bool okr = at(x1, vr);
    float a = 1e9f, b = -1e9f;
    if (okl) a = b = vl;
    if (okr) { a = std::min(a, vr); b = std::max(b, vr); }
    int i0 = (int)ceilf(std::max(0.f, x0)), i1 = (int)floorf(std::min((float)(n - 1), x1));
    if (x1 >= 0) for (int i = i0; i <= i1; i++) { a = std::min<float>(a, p[i].mn); b = std::max<float>(b, p[i].mx); }
    if (a > b) { lo[x] = 1; hi[x] = -1; }
    else {
      float u = toV(sc, a), w = toV(sc, b);
      lo[x] = std::min(u, w); hi[x] = std::max(u, w);
    }
    vl = vr; okl = okr;
  }
}

Meas measure(const Frame& f, int ch, float tFrom, float tTo) {
  Meas m;
  const Pt* p = f.p[ch];
  int i0 = std::max(0, (int)ceilf((tFrom - f.t0[ch]) / f.dt)), i1 = std::min(f.n - 1, (int)floorf((tTo - f.t0[ch]) / f.dt));
  int n = i1 - i0 + 1;
  if (n < 8) return m;
  const Scale s = f.sc[ch];
  int mn = 1 << 20, mx = -1;
  int64_t sum = 0, sq = 0;                          // コードx32の整数で積算
  for (int i = i0; i <= i1; i++) {
    mn = std::min<int>(mn, p[i].mn); mx = std::max<int>(mx, p[i].mx);
    int v = p[i].mn + p[i].mx;
    sum += v; sq += (int64_t)v * v;
  }
  const float k = s.lsb / 16;
  m.ok = true;
  m.clip = mn <= 16 || mx >= 1022 * 16;
  m.vmax = toV(s, mx); m.vmin = toV(s, mn); m.vpp = m.vmax - m.vmin;
  const double av = (double)sum / n, z = s.zero * 32.0;
  m.mean = (float)(av - z) * .5f * k;
  m.rms = (float)sqrt(std::max(0.0, (double)sq / n - 2 * z * av + z * z)) * .5f * k;
  // 上下の平坦部: ヒストグラムの最頻値。はっきりしなければ最大/最小
  static const int B = 64;
  uint32_t hist[B] = {0};
  int span = std::max(1, mx - mn);
  for (int i = i0; i <= i1; i++) hist[std::min(B - 1, ((p[i].mn + p[i].mx) / 2 - mn) * B / span)]++;
  auto flat = [&](int a, int b, int lim) {
    int bi = a;
    for (int j = a; j < b; j++) if (hist[j] > hist[bi]) bi = j;
    return hist[bi] > (uint32_t)n / 20 ? mn + (bi + .5f) * span / B : (float)lim;
  };
  float base = flat(0, B * 3 / 8, mn), top = flat(B * 5 / 8, B, mx);
  m.base = toV(s, base); m.top = toV(s, top);
  if (span < 12 * 16) return m;                     // 振幅が小さすぎて時間の測定はできない
  float mid = (top + base) / 2, hy = (top - base) * .12f;
  float l10 = base + (top - base) * .1f, l90 = base + (top - base) * .9f;
  auto v = [&](int i) { return (p[i].mn + p[i].mx) * .5f; };
  // 中央を横切る時刻を順に集める
  int st = 0, cand = -1, nr = 0, nf = 0;
  float firstR = 0, lastR = 0, prevR = -1, highSum = 0, tr = 0, tf = 0;
  int nt = 0, ntf = 0, highN = 0;
  auto lerp = [&](int i, float L) { float a = v(i - 1), b = v(i); return i - 1 + (b == a ? 1 : (L - a) / (b - a)); };
  auto edge = [&](int c, bool up) {                 // cの前後で10%→90%の時間
    int a = c, b = c;
    while (a > i0 && (up ? v(a) > l10 : v(a) < l90)) a--;
    while (b < i1 && (up ? v(b) < l90 : v(b) > l10)) b++;
    if (a == i0 || b == i1) return -1.f;
    return lerp(b, up ? l90 : l10) - lerp(a + 1, up ? l10 : l90);
  };
  for (int i = i0 + 1; i <= i1; i++) {
    float a = v(i - 1), b = v(i);
    if ((a < mid) != (b < mid)) cand = i;
    if (b > mid + hy && st != 1) {
      if (st == -1 && cand > 0) {
        float t = lerp(cand, mid);
        if (!nr) firstR = t;
        lastR = prevR = t; nr++;
        float e = nt < 16 ? edge(cand, true) : -1;
        if (e >= 0) { tr += e; nt++; }
      }
      st = 1;
    } else if (b < mid - hy && st != -1) {
      if (st == 1 && cand > 0) {
        float t = lerp(cand, mid);
        nf++;
        if (prevR >= 0) { highSum += t - prevR; highN++; }
        float e = ntf < 16 ? edge(cand, false) : -1;
        if (e >= 0) { tf += e; ntf++; }
      }
      st = -1;
    }
  }
  if (nr >= 2) {
    m.period = (lastR - firstR) / (nr - 1) * f.dt;
    m.freq = 1 / m.period;
  }
  if (highN) {
    m.pwidth = highSum / highN * f.dt;
    if (nr >= 2) m.duty = m.pwidth / m.period * 100;
  }
  if (nt) m.rise = tr / nt * f.dt;
  if (ntf) m.fall = tf / ntf * f.dt;
  return m;
}

int spectrum(const Frame& f, int ch, float* out, int maxN, float* w) {
  int n = 1;
  while (n * 2 <= f.n && n * 2 <= maxN) n *= 2;
  if (n < 64) return 0;
  float mean = 0;
  for (int i = 0; i < n; i++) mean += ptVolt(f, ch, i);
  mean /= n;
  for (int i = 0; i < n; i++) {
    w[2 * i] = (ptVolt(f, ch, i) - mean) * (0.5f - 0.5f * cosf(2 * (float)M_PI * i / n));
    w[2 * i + 1] = 0;
  }
  for (int i = 1, j = 0; i < n; i++) {
    int b = n >> 1;
    for (; j & b; b >>= 1) j ^= b;
    j ^= b;
    if (i < j) { std::swap(w[2 * i], w[2 * j]); std::swap(w[2 * i + 1], w[2 * j + 1]); }
  }
  for (int len = 2; len <= n; len <<= 1) {
    float a = -2 * (float)M_PI / len, cr = cosf(a), ci = sinf(a);
    for (int i = 0; i < n; i += len) {
      float ur = 1, ui = 0;
      for (int k = 0; k < len / 2; k++) {
        float* x = w + 2 * (i + k);
        float* y = x + len;
        float tr = y[0] * ur - y[1] * ui, ti = y[0] * ui + y[1] * ur;
        y[0] = x[0] - tr; y[1] = x[1] - ti; x[0] += tr; x[1] += ti;
        float t = ur * cr - ui * ci; ui = ur * ci + ui * cr; ur = t;
      }
    }
  }
  for (int i = 0; i < n / 2; i++) {                 // 片側振幅 x 窓の補正2 / √2
    float mag = sqrtf(w[2 * i] * w[2 * i] + w[2 * i + 1] * w[2 * i + 1]) * 2 / n * 2 * 0.70710678f;
    out[i] = 20 * log10f(mag + 1e-9f);
  }
  return n;
}
