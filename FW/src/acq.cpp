#include "acq.h"
#include <math.h>
#include <string.h>
#include <algorithm>

__attribute__((always_inline)) static inline int val(uint16_t w) { return 1023 - (w >> DATA_SHIFT); }  // 入力回路は反転なので電圧の向きに直す

void Acq::begin(const uint16_t* ring, void* (*alloc)(size_t), void* (*fast)(size_t)) {
  ring_ = ring;
  for (auto& f : fr_) for (auto& p : f.p) p = (Pt*)alloc(sizeof(Pt) * MAX_PTS);
  for (auto& p : h_) {
    p = fast ? (Pt*)fast(sizeof(Pt) * HN) : nullptr;
    if (!p) p = (Pt*)alloc(sizeof(Pt) * HN);
  }
}

void Acq::setCfg(const AcqCfg& c) {
  std::lock_guard<std::mutex> g(mtx_);
  req_ = c;
  genReq_.fetch_add(1);
}

void Acq::restart(uint64_t wp) {
  rp_ = (wp + 1) & ~1ull;
  base_ = rp_;
  sp_ = waitFrom_ = raw_ ? rp_ : 0;
  if (!raw_) base_ = 0;
  hc_[0] = hc_[1] = 0;
  for (auto& d : d_) d = {0, 0, 0xFFFF, 0};
  haveTrig_ = armR_ = armF_ = ovr_ = false;
  dStart_ = rp_;
  for (auto& a : a_) a = {0, 0, 0, 1 << 30, -1, false, 0, 0, 0};
}

void Acq::process(uint64_t wp) {
  if (genReq_.load() != gen_) {
    std::lock_guard<std::mutex> g(mtx_);
    c_ = req_;
    gen_ = genReq_.load();
    nch_ = c_.chMask == 3 ? 2 : 1;
    uint32_t words = (uint32_t)std::min(4e9, (double)c_.tdiv * 10 * FS_HZ);
    raw_ = words <= RAW_LIMIT && !c_.roll && !c_.dmm;
    // 以下、raw_のときは語、間引き時は点を単位とする
    double unit;
    if (raw_) {
      dec_ = 1;
      unit = 1.0 / FS_HZ;
    } else {
      dec_ = std::max<uint32_t>(1, (words / nch_ + DEC_TARGET - 1) / DEC_TARGET);
      unit = (double)dec_ * nch_ / FS_HZ;
    }
    double t = c_.tdiv, h = std::max(-5 * t, std::min(5 * t, (double)c_.hpos));
    uint32_t m = 8 * nch_;                          // 補間用の余白
    pre_ = ((uint32_t)((5 * t - h) / unit) + m) & ~1u;
    post_ = ((uint32_t)((5 * t + h) / unit) + m + 1) & ~1u;
    total_ = pre_ + post_;
    hold_ = (uint32_t)(c_.holdoff / unit);
    autoN_ = (uint32_t)(std::max(0.04, 12 * t) / unit);
    const Scale& s = c_.sc[c_.trigCh];
    lv_ = (int)lroundf((c_.level / s.lsb + s.zero) * 16);
    hy_ = std::max(32, (int)lroundf(c_.hyst / s.lsb * 16));
    done_ = false;
    restart(wp + c_.settleWords);
    return;
  }
  if (rp_ > wp) return;
  if (wp - rp_ > RING_WORDS - 3 * BLOCK_WORDS) {    // 処理が間に合わず上書きされた
    stat.overrun++;
    restart(wp);
    return;
  }
  if (!c_.dmm && (!c_.run || done_)) { rp_ = wp & ~1ull; stat.armed = false; return; }
  stat.armed = !haveTrig_;
  if (wp >= 2) {
    uint64_t i = (wp - 1) & ~1ull;                  // 偶数番目の語がどちらのCHか
    par_ = nch_ == 1 ? (c_.chMask == 2) : (((ring_[i % RING_WORDS] & BIT_CHID) ? 1 : 0) ^ (c_.swapCh ? 1 : 0));
  }
  if (c_.dmm) procDmm(wp);
  else if (raw_) procRaw(wp);
  else procDec(wp);
}

int Acq::freeFrame() {
  int r = ready_.load();
  std::lock_guard<std::mutex> g(mtx_);
  for (int i = 0; i < 3; i++) if (i != r && i != held_ && i != ready_.load()) return i;
  return -1;
}

const Frame* Acq::takeFrame() {
  std::lock_guard<std::mutex> g(mtx_);
  int r = ready_.exchange(-1);
  if (r < 0) return nullptr;
  held_ = r;
  return &fr_[r];
}

void Acq::publish(int i) {
  Frame& f = fr_[i];
  f.seq = ++seq_;
  f.gen = gen_;
  f.chMask = c_.chMask;
  f.sc[0] = c_.sc[0];
  f.sc[1] = c_.sc[1];
  f.tdiv = c_.tdiv;
  f.ovr = ovr_;
  ovr_ = false;
  stat.frames++;
  std::lock_guard<std::mutex> g(mtx_);
  ready_.store(i);
}

// 電圧側の値vに対し、v'>=v となる語の最大 / v'<=v となる語の最小
static inline int rawMax(int v) { return ((1023 - v) << DATA_SHIFT) | ((1 << DATA_SHIFT) - 1); }
static inline int rawMin(int v) { return (1023 - v) << DATA_SHIFT; }

// 条件に合う最初の語を探す(4語ずつ)。なければe以降を返す
#define SCAN(name, op)                                                                                  \
  static const uint16_t* name(const uint16_t* p, const uint16_t* e, int st, int T) {                    \
    const uint16_t* e4 = e - 3 * st;                                                                    \
    for (; p < e4; p += 4 * st) {                                                                       \
      if (p[0] op T) return p;                                                                          \
      if (p[st] op T) return p + st;                                                                    \
      if (p[2 * st] op T) return p + 2 * st;                                                            \
      if (p[3 * st] op T) return p + 3 * st;                                                            \
    }                                                                                                   \
    for (; p < e; p += st) if (*p op T) return p;                                                       \
    return p;                                                                                           \
  }
SCAN(scanGE, >=)
SCAN(scanLE, <=)

// ---- トリガ条件: lo/hi は点の最小/最大 ----
#define TRIG_STEP(lo, hi)                                          \
  {                                                                \
    if (armR && (hi) >= L) { hit = true; break; }                  \
    if (armF && (lo) <= L) { hit = true; break; }                  \
    if (useR && (lo) <= L - H) armR = true;                        \
    if (useF && (hi) >= L + H) armF = true;                        \
  }

// ---- 間引かない場合: リングを直接調べ、必要な範囲だけ写す ----
void Acq::procRaw(uint64_t wp) {
  wp &= ~1ull;
  rp_ = wp;
  if (!haveTrig_) {
    if (pending()) {                                // 表示がまだ前の波形を使っていない
      sp_ = wp; armR_ = armF_ = false; waitFrom_ = wp;
      return;
    }
    uint64_t oldest = wp > RING_WORDS - 4 * BLOCK_WORDS ? wp - (RING_WORDS - 4 * BLOCK_WORDS) : 0;
    uint64_t lo = std::max(base_, oldest) + pre_;
    if (sp_ < lo) { sp_ = (lo + 1) & ~1ull; armR_ = armF_ = false; }
    if (wp > sp_ + 8 * BLOCK_WORDS && wp - 8 * BLOCK_WORDS >= lo) {  // 探索が遅れたら古い分は飛ばす
      sp_ = wp - 8 * BLOCK_WORDS; armR_ = armF_ = false;
    }
    if (sp_ < wp) {
      const int st = nch_, L = lv_ >> 4, H = std::max(1, hy_ >> 4);
      const bool useR = c_.slope != SLOPE_FALL, useF = c_.slope != SLOPE_RISE;
      bool armR = armR_, armF = armF_, hit = false;
      uint64_t i = sp_ + (st == 2 ? (par_ ^ c_.trigCh) : 0);
      // 比較は語のまま行う。電圧が上がると語は小さくなる
      const int rFire = rawMax(L), rArm = rawMin(L - H), fFire = rawMin(L), fArm = rawMax(L + H);
      while (i < wp && !hit) {
        uint32_t o = i % RING_WORDS;
        const uint16_t* q = ring_ + o;
        const uint16_t* e = ring_ + std::min<uint64_t>(RING_WORDS, o + (wp - i));
        const uint16_t* p = q;
        if (useR && useF) {
          for (; p < e; p += st) {
            int w = *p;
            if ((armR && w <= rFire) || (armF && w >= fFire)) { hit = true; break; }
            if (w >= rArm) armR = true;
            if (w <= fArm) armF = true;
          }
        } else if (useR) {
          if (!armR) { p = scanGE(p, e, st, rArm); armR = p < e; }
          if (armR) { p = scanLE(p, e, st, rFire); hit = p < e; }
        } else {
          if (!armF) { p = scanLE(p, e, st, fArm); armF = p < e; }
          if (armF) { p = scanGE(p, e, st, fFire); hit = p < e; }
        }
        i += p - q;
      }
      armR_ = armR; armF_ = armF;
      const int v = hit ? val(ring_[i % RING_WORDS]) : 0, pv = hit && i >= (uint64_t)st ? val(ring_[(i - st) % RING_WORDS]) : v;
      if (hit) {
        trig_ = i;
        float a = pv * 16.f, b = v * 16.f;
        frac_ = fabsf(b - a) > 1 ? std::min(1.f, std::max(0.f, (b - lv_) / (b - a))) * st : 0;
        haveTrig_ = trigReal_ = true;
      } else {
        sp_ = wp;
      }
    }
    if (!haveTrig_ && c_.trigMode == TRIG_AUTO && !c_.single && wp - waitFrom_ > autoN_ && wp > lo + post_) {
      trig_ = wp - post_; frac_ = 0;
      haveTrig_ = true; trigReal_ = false;
    }
  }
  if (haveTrig_ && wp >= trig_ + post_) {
    emit(trig_, frac_, trigReal_);
    haveTrig_ = armR_ = armF_ = false;
    sp_ = std::max(wp, trig_ + hold_) & ~1ull;
    waitFrom_ = wp;
    if (c_.single) done_ = true;
  }
}

// ---- 間引き ----
template <int ST> __attribute__((always_inline)) static inline void minmax(const uint16_t* p, uint32_t k, uint32_t& mn, uint32_t& mx) {
  uint32_t a = mn, b = mx;
#define MM(i) { uint32_t w = p[(i) * ST]; if (w < a) a = w; if (w > b) b = w; }
  for (; k >= 8; k -= 8, p += 8 * ST) { MM(0) MM(1) MM(2) MM(3) MM(4) MM(5) MM(6) MM(7) }
  for (; k; k--, p += ST) MM(0)
#undef MM
  mn = a; mx = b;
}
template <int ST> __attribute__((always_inline)) static inline uint32_t total(const uint16_t* p, uint32_t k) {  // k <= 65536
  uint32_t s = 0;
  for (; k >= 8; k -= 8, p += 8 * ST) s += p[0] + p[ST] + p[2 * ST] + p[3 * ST] + p[4 * ST] + p[5 * ST] + p[6 * ST] + p[7 * ST];
  for (; k; k--, p += ST) s += *p;
  return s;
}

template <int ST> void Acq::decim(int ch, const uint16_t* p, uint32_t n) {
  Dec d = d_[ch];
  Pt* const h = h_[ch];
  uint32_t c = (uint32_t)hc_[ch];                    // 下位だけで数え、最後に加える
  const uint32_t c0 = c, D = dec_;
  uint32_t left = (n + ST - 1) / ST;                 // このCHの標本数
  if (c_.mode == ACQ_SAMPLE) {                       // cnt: 次に採る標本までの数
    if (d.cnt >= left) d.cnt -= left;
    else {
      uint32_t k = d.cnt;
      for (; k < left; k += D) { int16_t v = (int16_t)(val(p[k * ST]) << 4); h[c++ & (HN - 1)] = {v, v}; }
      d.cnt = k - left;
    }
  } else if (c_.mode == ACQ_PEAK) {
    auto put = [&](uint32_t mn, uint32_t mx) { h[c++ & (HN - 1)] = {(int16_t)(val(mx) << 4), (int16_t)(val(mn) << 4)}; };
    if (d.cnt || left < D) {                         // 前回の続き
      uint32_t k = std::min(D - d.cnt, left);
      minmax<ST>(p, k, d.mn, d.mx);
      p += k * ST; left -= k; d.cnt += k;
      if (d.cnt == D) { put(d.mn, d.mx); d = {0, 0, 0xFFFF, 0}; }
    }
    if (D <= 8) {
      for (; left >= D; left -= D) {
        uint32_t a = p[0], b = a;
        for (uint32_t i = 1; i < D; i++) { uint32_t w = p[i * ST]; if (w < a) a = w; if (w > b) b = w; }
        put(a, b);
        p += D * ST;
      }
    } else for (; left >= D; left -= D, p += D * ST) { uint32_t a = 0xFFFF, b = 0; minmax<ST>(p, D, a, b); put(a, b); }
    if (left && !d.cnt) { minmax<ST>(p, left, d.mn, d.mx); d.cnt = left; }
  } else {
    const float g = 16.f / (1 << DATA_SHIFT) / D;
    auto put = [&](uint64_t s) { int16_t v = (int16_t)(1023.5f * 16 - 8 + .5f - (float)s * g); h[c++ & (HN - 1)] = {v, v}; };
    if (d.cnt || left < D) {
      uint32_t k = std::min(D - d.cnt, left);
      d.sum += total<ST>(p, k);
      p += k * ST; left -= k; d.cnt += k;
      if (d.cnt == D) { put(d.sum); d.cnt = 0; d.sum = 0; }
    }
    for (; left >= D; left -= D, p += D * ST) put(total<ST>(p, D));
    if (left && !d.cnt) { d.sum = total<ST>(p, left); d.cnt = left; }
  }
  d_[ch] = d;
  hc_[ch] += c - c0;
}

void Acq::decimate(int ch, const uint16_t* p, uint32_t n) { if (nch_ == 2) decim<2>(ch, p, n); else decim<1>(ch, p, n); }

void Acq::procDec(uint64_t wp) {
  wp &= ~1ull;
  while (rp_ < wp) {
    uint32_t o = rp_ % RING_WORDS, n = (uint32_t)std::min<uint64_t>(RING_WORDS - o, wp - rp_);
    n = std::min<uint32_t>(n, 4096);                // 2CH分をキャッシュに載ったまま読めるように区切る
    const uint16_t* p = ring_ + o;
    if (nch_ == 2) {
      decimate(0, p + par_, n - par_);
      decimate(1, p + (par_ ^ 1), n - (par_ ^ 1));
    } else {
      decimate(c_.chMask == 2, p, n);
    }
    rp_ += n;
  }
  const uint64_t w = nch_ == 2 ? std::min(hc_[0], hc_[1]) : hc_[c_.chMask == 2];

  if (c_.roll) {                                    // ロール: 40msごとに最新の1画面を渡す
    uint32_t step = std::max<uint32_t>(1, (uint32_t)(0.04 * FS_HZ / nch_ / dec_));
    if (w - waitFrom_ >= step && !pending()) {
      waitFrom_ = w;
      uint32_t n = (uint32_t)std::min<uint64_t>(w, std::min<uint32_t>(total_, MAX_PTS));
      int fi = freeFrame();
      if (fi < 0 || n < 2) return;
      Frame& f = fr_[fi];
      f.n = n; f.roll = true; f.triggered = false;
      f.dt = (float)((double)dec_ * nch_ / FS_HZ);
      for (int c = 0; c < 2; c++) {
        if (!(c_.chMask >> c & 1)) continue;
        for (uint32_t k = 0; k < n; k++) f.p[c][k] = h_[c][(w - n + k) & (HN - 1)];
        f.t0[c] = c_.hpos + 5 * c_.tdiv - n * f.dt;
      }
      publish(fi);
    }
    return;
  }

  if (!haveTrig_ && !c_.single && pending()) {      // 表示が前の波形を使うまでは、探索も写しもしない
    sp_ = w; armR_ = armF_ = false; waitFrom_ = w;
    return;
  }
  if (!haveTrig_) {
    uint64_t oldest = w > HN - 64 ? w - (HN - 64) : 0;
    uint64_t lo = std::max(base_, oldest) + pre_;
    if (sp_ < lo) { sp_ = lo; armR_ = armF_ = false; }
    const int L = lv_, H = hy_, tc = nch_ == 2 ? c_.trigCh : (c_.chMask == 2);
    const bool useR = c_.slope != SLOPE_FALL, useF = c_.slope != SLOPE_RISE;
    bool armR = armR_, armF = armF_, hit = false;
    const Pt* h = h_[tc];
    uint64_t i = sp_;
    for (; i < w; i++) { Pt q = h[i & (HN - 1)]; TRIG_STEP(q.mn, q.mx) }
    armR_ = armR; armF_ = armF; sp_ = i;
    if (hit) {
      Pt a = h[(i - 1) & (HN - 1)], b = h[i & (HN - 1)];
      float x = (a.mn + a.mx) * .5f, y = (b.mn + b.mx) * .5f;
      frac_ = fabsf(y - x) > 1 ? std::min(1.f, std::max(0.f, (y - lv_) / (y - x))) : 0;
      trig_ = i; haveTrig_ = trigReal_ = true;
    } else if (c_.trigMode == TRIG_AUTO && !c_.single && w - waitFrom_ > autoN_ && w > lo + post_) {
      trig_ = w - post_; frac_ = 0; haveTrig_ = true; trigReal_ = false;
    }
  }
  if (haveTrig_ && w >= trig_ + post_) {
    emit(trig_, frac_, trigReal_);
    haveTrig_ = armR_ = armF_ = false;
    base_ = 0;
    sp_ = std::max<uint64_t>(w, trig_ + hold_);
    waitFrom_ = w;
    if (c_.single) done_ = true;
  }
}

// ---- 波形を1画面分写す。trigは語(raw)または点(間引き)の番号 ----
void Acq::emit(uint64_t trig, float frac, bool triggered) {
  int fi = freeFrame();
  if (fi < 0) return;
  Frame& f = fr_[fi];
  f.triggered = triggered;
  f.roll = false;
  uint64_t s = trig - pre_;
  if (raw_) {
    f.n = std::min<int>(total_ / nch_, MAX_PTS);
    f.dt = (float)nch_ / FS_HZ;
    for (int c = 0; c < 2; c++) {
      if (!(c_.chMask >> c & 1)) continue;
      uint64_t i = s;
      if (nch_ == 2 && ((i & 1) ^ par_) != (uint64_t)c) i++;
      f.t0[c] = (float)(((double)i - (double)trig + frac) / FS_HZ);
      uint32_t o = i % RING_WORDS;
      uint16_t any = 0;
      for (int k = 0; k < f.n; k++) {
        uint16_t x = ring_[o];
        any |= x;
        int16_t v = (int16_t)(val(x) << 4);
        f.p[c][k] = {v, v};
        o += nch_;
        if (o >= RING_WORDS) o -= RING_WORDS;
      }
      if (any & BIT_OVR) ovr_ = true;
    }
  } else {
    f.n = std::min<int>(total_, MAX_PTS);
    f.dt = (float)((double)dec_ * nch_ / FS_HZ);
    for (int c = 0; c < 2; c++) {
      if (!(c_.chMask >> c & 1)) continue;
      for (int k = 0; k < f.n; k++) f.p[c][k] = h_[c][(s + k) & (HN - 1)];
      f.t0[c] = (-(float)pre_ + frac) * f.dt;
    }
  }
  publish(fi);
}

// ---- DMM: 平均・実効値・最大最小・周波数 ----
void Acq::procDmm(uint64_t wp) {
  wp &= ~3ull;
  rp_ = (rp_ + 3) & ~3ull;
  while (rp_ < wp) {
    uint32_t o = rp_ % RING_WORDS, n = (uint32_t)std::min<uint64_t>(RING_WORDS - o, wp - rp_);
    if (n > 8192) n = 8192;                         // 32bitの積算があふれない長さ
    for (int c = 0; c < 2; c++) {
      if (!(c_.chMask >> c & 1)) continue;
      // 最大最小と周波数は4語に1つ、積算は8語に1つの標本で行う(負荷を抑えるため)
      const uint32_t off = nch_ == 2 ? (par_ ^ c) : 0;
      DAcc a = a_[c];
      uint32_t s = 0, q = 0, k = 0, mn = rawMin(a.mx < 0 ? 0 : a.mx), mx = a.mn > 1023 ? 0 : rawMax(a.mn);
      if (a.mx < 0) mn = 0xFFFF;
      const uint32_t up = rawMax(mid_[c] + dhy_[c] + 1), dn = rawMin(mid_[c] - dhy_[c] - 1);  // 上 / 下へ抜けた語
      bool hi = a.hi;
      const uint16_t *b = ring_ + o, *p = b + off, *e = b + n;
      for (; p < e; p += 8) {
        uint32_t w = p[0], v = 1023 - (w >> DATA_SHIFT);
        s += v; q += v * v; k++;
        for (int z = 0; ; z = 1) {
          if (w < mn) mn = w;
          if (w > mx) mx = w;
          if (hi) { if (w >= dn) hi = false; }
          else if (w <= up) { hi = true; a.last = rp_ + (p - b) + z * 4; if (!a.cross++) a.first = a.last; }
          if (z || p + 4 >= e) break;
          w = p[4];
        }
      }
      a.hi = hi;
      a.sum += s; a.sq += q; a.n += k; a.mn = val(mx); a.mx = val(mn);
      a_[c] = a;
    }
    rp_ += n;
  }
  if (rp_ - dStart_ < c_.dmmWords) return;
  DmmOut out;
  for (int c = 0; c < 2; c++) {
    if (!(c_.chMask >> c & 1) || !a_[c].n) continue;
    const DAcc& a = a_[c];
    const Scale& s = c_.sc[c];
    double m = (double)a.sum / a.n, var = (double)a.sq / a.n - m * m;
    auto& r = out.ch[c];
    r.dc = (float)((m - s.zero) * s.lsb);
    r.acrms = (float)(sqrt(std::max(0.0, var - 1.0 / 12)) * s.lsb);
    r.mn = (a.mn - s.zero) * s.lsb;
    r.mx = (a.mx - s.zero) * s.lsb;
    r.clip = a.mn <= 1 || a.mx >= 1022;
    // 最初の比較は前回の中央値がないので、周波数は2回目から有効
    int pp = a.mx - a.mn;
    r.freq = (a.cross >= 3 && pp >= 12 && mid_[c] - dhy_[c] > a.mn && mid_[c] + dhy_[c] < a.mx)
                 ? (float)((double)(a.cross - 1) * FS_HZ / (double)(a.last - a.first)) : 0;
    r.valid = true;
    mid_[c] = (a.mx + a.mn) / 2;
    dhy_[c] = std::max(4, pp / 8);
  }
  for (auto& a : a_) a = {0, 0, 0, 1 << 30, -1, false, 0, 0, 0};
  dStart_ = rp_;
  std::lock_guard<std::mutex> g(mtx_);
  out.seq = dm_.seq + 1;
  out.gen = gen_;
  dm_ = out;
  dmNew_ = true;
}

bool Acq::takeDmm(DmmOut& o) {
  std::lock_guard<std::mutex> g(mtx_);
  if (!dmNew_) return false;
  o = dm_;
  dmNew_ = false;
  return true;
}
