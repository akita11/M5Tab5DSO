#include "acq.h"
#include <math.h>
#include <string.h>
#include <algorithm>

__attribute__((always_inline)) static inline int val(uint16_t w) { return (~w) & 1023; }  // 入力回路は反転なので電圧の向きに直す

void Acq::begin(const uint16_t* ring, void* (*alloc)(size_t)) {
  ring_ = ring;
  for (auto& f : fr_) for (auto& p : f.p) p = (Pt*)alloc(sizeof(Pt) * MAX_PTS);
  for (auto& p : h_) p = (Pt*)alloc(sizeof(Pt) * HN);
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
  for (auto& d : d_) d = {0, 0, 1 << 30, -1};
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
      const int st = nch_, L = lv_ >> 4, H = hy_ >> 4;
      const bool useR = c_.slope != SLOPE_FALL, useF = c_.slope != SLOPE_RISE;
      bool armR = armR_, armF = armF_, hit = false;
      uint64_t i = sp_ + (st == 2 ? (par_ ^ c_.trigCh) : 0);
      int v = prev_, pv = prev_;
      while (i < wp) {
        uint32_t o = i % RING_WORDS;
        uint32_t end = (uint32_t)std::min<uint64_t>(RING_WORDS, o + (wp - i));
        const uint16_t* r = ring_;
        uint32_t k = o;
        for (; k < end; k += st) { pv = v; v = val(r[k]); TRIG_STEP(v, v) }
        i += k - o;
        if (hit) break;
      }
      armR_ = armR; armF_ = armF; prev_ = v;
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
void Acq::decimate(int ch, const uint16_t* p, uint32_t n) {
  Dec d = d_[ch];
  Pt* h = h_[ch];
  uint64_t c = hc_[ch];
  const uint32_t D = dec_, st = nch_;
  const uint16_t* e = p + n;
  if (c_.mode == ACQ_SAMPLE) {
    // cnt: 次に採る標本までの数
    while (true) {
      uint32_t left = (uint32_t)((e - p + st - 1) / st);
      if (p >= e || d.cnt >= left) { if (p < e) d.cnt -= left; break; }
      p += d.cnt * st;
      int16_t v = (int16_t)(val(*p) << 4);
      h[c++ & (HN - 1)] = {v, v};
      p += st;
      d.cnt = D - 1;
    }
  } else if (c_.mode == ACQ_PEAK) {
    while (p < e) {
      uint32_t k = std::min<uint32_t>(D - d.cnt, (uint32_t)((e - p + st - 1) / st));
      d.cnt += k;
      int mn = d.mn, mx = d.mx;
      for (; k; k--, p += st) { int v = val(*p); if (v < mn) mn = v; if (v > mx) mx = v; }
      d.mn = mn; d.mx = mx;
      if (d.cnt == D) { h[c++ & (HN - 1)] = {(int16_t)(mn << 4), (int16_t)(mx << 4)}; d = {0, 0, 1 << 30, -1}; }
    }
  } else {
    while (p < e) {
      uint32_t k = std::min<uint32_t>(D - d.cnt, (uint32_t)((e - p + st - 1) / st));
      d.cnt += k;
      uint32_t s = d.sum;
      for (; k; k--, p += st) s += val(*p);
      d.sum = s;
      if (d.cnt == D) { int16_t v = (int16_t)(((uint64_t)s * 16 + D / 2) / D); h[c++ & (HN - 1)] = {v, v}; d.cnt = d.sum = 0; }
    }
  }
  d_[ch] = d;
  hc_[ch] = c;
}

void Acq::procDec(uint64_t wp) {
  wp &= ~1ull;
  while (rp_ < wp) {
    uint32_t o = rp_ % RING_WORDS, n = (uint32_t)std::min<uint64_t>(RING_WORDS - o, wp - rp_);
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
    if (n > 2048) n = 2048;                         // 32bitの積算があふれない長さ
    for (int c = 0; c < 2; c++) {
      if (!(c_.chMask >> c & 1)) continue;
      const uint32_t off = nch_ == 2 ? (par_ ^ c) : 0, st = 4;   // 負荷を抑えるため間を抜く
      DAcc a = a_[c];
      uint32_t s = 0, q = 0, k = 0;
      int mn = a.mn, mx = a.mx;
      const int hi = mid_[c] + dhy_[c], lo = mid_[c] - dhy_[c];
      const uint16_t* p = ring_ + o + off;
      for (uint32_t i = off; i < n; i += st, p += st, k++) {
        int v = val(*p);
        s += v; q += v * v;
        if (v < mn) mn = v;
        if (v > mx) mx = v;
        if (a.hi) { if (v < lo) a.hi = false; }
        else if (v > hi) { a.hi = true; if (!a.cross++) a.first = rp_ + i; a.last = rp_ + i; }
      }
      a.sum += s; a.sq += q; a.n += k; a.mn = mn; a.mx = mx;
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
