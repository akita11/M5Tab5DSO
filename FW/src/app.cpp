// 設定・操作・自動処理
#include "app.h"
#include <math.h>
#include <string.h>
#include <algorithm>

static const float VD[] = {.02f, .05f, .1f, .2f, .5f, 1, 2, 5};
static const float TD[] = {500e-9f, 1e-6f, 2e-6f, 5e-6f, 10e-6f, 20e-6f, 50e-6f, 100e-6f, 200e-6f, 500e-6f, 1e-3f,
                           2e-3f, 5e-3f, 10e-3f, 20e-3f, 50e-3f, .1f, .2f, .5f, 1, 2, 5};
static const int TN = sizeof(TD) / sizeof(TD[0]);
static const float HO[] = {0, 10e-6f, 100e-6f, 1e-3f, 10e-3f, 100e-3f, 1};
static const int AVN[] = {0, 2, 4, 8, 16, 32, 64};
static const uint32_t SETTLE = FS_HZ / 1000 * 3;    // 利得・CH切替後に捨てる3ms

template <class T> static T clampT(T v, T a, T b) { return v < a ? a : v > b ? b : v; }

const char* eng(char* b, float v, const char* unit, int dg, bool sign) {
  if (!isfinite(v)) { strcpy(b, "----"); return b; }
  float a = fabsf(v);
  const char* p = "";
  if (a >= 999.95e6f) { v /= 1e9f; p = "G"; } else if (a >= 999.95e3f) { v /= 1e6f; p = "M"; }
  else if (a >= 999.95f) { v /= 1e3f; p = "k"; } else if (a >= .99995f || a < 1e-12f) {}
  else if (a >= .99995e-3f) { v *= 1e3f; p = "m"; } else if (a >= .99995e-6f) { v *= 1e6f; p = "u"; } else { v *= 1e9f; p = "n"; }
  a = fabsf(v);
  int dec = dg - (a >= 100 ? 3 : a >= 10 ? 2 : 1);
  if (dec < 0) dec = 0;
  snprintf(b, 24, sign ? "%+.*f%s%s" : "%.*f%s%s", dec, v, p, unit);
  return b;
}
static void shortNum(char* b, float v, const char* unit) {  // 切りのよい値 (500mV など)
  const char* p = "";
  float a = fabsf(v);
  if (a >= .9999f) {} else if (a >= .9999e-3f) { v *= 1e3f; p = "m"; } else if (a >= .9999e-6f) { v *= 1e6f; p = "u"; } else { v *= 1e9f; p = "n"; }
  snprintf(b, 20, "%g%s%s", roundf(v * 100) / 100, p, unit);
}

float App::vdiv(int ch) const { return VD[s.vi[ch]]; }
float App::tdiv() const { return TD[s.ti]; }

void App::begin(lgfx::LovyanGFX* lcd, Acq* acq, HwIf* hw, void* (*alloc)(size_t)) {
  d_ = lcd; acq_ = acq; hw_ = hw;
  for (int c = 0; c < 2; c++) {
    lo_[c] = (float*)alloc(PLOT_W * 4); hi_[c] = (float*)alloc(PLOT_W * 4);
    av_[c] = (float*)alloc(PLOT_W * 4); db_[c] = (float*)alloc(2048 * 4);
  }
  work_ = (float*)alloc(4096 * 8);
  xy_ = (uint8_t*)alloc(512 * 512);
  Settings t;
  if (hw_->load(&t, sizeof t) && t.magic == s.magic) s = t;
  s.ti = clampT<int>(s.ti, 0, TN - 1);
  for (int c = 0; c < 2; c++) { s.vi[c] = clampT<int>(s.vi[c], 0, 7); div20_[c] = hw_->div20(c); clampV(c); dMin_[c] = 1e9f; dMax_[c] = -1e9f; }
  hw_->setBright(s.bright);
  hw_->setCal(s.calOut);
  hw_->setEdge(s.edgeNeg);
  if (s.dmm) tab = T_DMM;
}

void App::clampV(int c) { s.vi[c] = div20_[c] ? clampT<int>(s.vi[c], 2, 7) : clampT<int>(s.vi[c], 0, 4); }

int App::gainFor(int c) {                            // 画面に見える範囲が入る最大の利得
  float need = (4 + fabsf(s.pos[c])) * vdiv(c) * .98f;
  for (int g = 3; g > 0; g--) if (FS_VOLT[div20_[c]][g] >= need) return g;
  return 0;
}

void App::setLevel(float v) {
  int c = s.trigCh;
  s.level = clampT(v, (-4 - s.pos[c]) * vdiv(c), (4 - s.pos[c]) * vdiv(c));
  lvlShow_ = now_ + 1500;
}

void App::apply(bool analog) {
  AcqCfg c;
  uint8_t mask = (s.on[0] ? 1 : 0) | (s.on[1] ? 2 : 0);
  if (!mask) { mask = 1; s.on[0] = 1; }
  if (s.dmm) mask = 3;
  if (s.view == V_XY && !s.dmm) mask = 3;
  if (!s.dmm && !(mask >> s.trigCh & 1)) s.trigCh ^= 1;
  for (int i = 0; i < 2; i++) gain_[i] = s.dmm ? dg_[i] : gainFor(i);
  if (gain_[0] != hwG_[0] || gain_[1] != hwG_[1] || mask != hwMask_) {
    hw_->setAnalog(gain_[0], gain_[1], mask);
    hwG_[0] = gain_[0]; hwG_[1] = gain_[1]; hwMask_ = mask;
    analog = true;
  }
  roll_ = !s.dmm && s.view == V_YT && s.rollAuto && tdiv() >= .099f && s.trigMode == TRIG_AUTO && !single_;
  c.run = run; c.single = single_; c.dmm = s.dmm; c.roll = roll_;
  c.chMask = mask; c.swapCh = s.swapCh; c.tdiv = tdiv(); c.hpos = roll_ ? 0 : s.hpos * tdiv();
  c.mode = (AcqMode)s.acq; c.trigCh = s.trigCh; c.slope = (TrigSlope)s.slope; c.trigMode = (TrigMode)s.trigMode;
  c.level = s.level; c.hyst = .15f * vdiv(s.trigCh); c.holdoff = HO[s.hold];
  for (int i = 0; i < 2; i++) {
    c.sc[i].lsb = 2 * FS_VOLT[div20_[i]][gain_[i]] / 1024 * s.gain[i][div20_[i]];
    c.sc[i].zero = s.zero[i][div20_[i]][gain_[i]];
  }
  c.settleWords = analog ? SETTLE : 0;
  hw_->acqChanged(c);
  acq_->setCfg(c);
  avN_ = 0;
  redraw_ = true;
}

void App::toast(const char* t, uint32_t ms) { snprintf(toast_, sizeof toast_, "%s", t); toastEnd_ = now_ + ms; }

// ---- メニュー ----
int App::items(Item* it) {
  int n = 0;
  char b[24];
  auto add = [&](Id id, const char* name, const char* v, bool knob, bool on = false) {
    Item& i = it[n++];
    i.id = id; i.name = name; i.knob = knob; i.on = on;
    snprintf(i.val, sizeof i.val, "%s", v);
  };
  static const char* CHN[] = {"CH1", "CH2"};
  switch (tab) {
    case T_CH1: case T_CH2: {
      int c = tab;
      shortNum(b, vdiv(c) * scaleOf(c), "V"); add(c ? I_V2 : I_V1, "VOLTS/DIV", b, true);
      snprintf(b, sizeof b, "%+.2f div", s.pos[c]); add(c ? I_P2 : I_P1, "POSITION", b, true);
      add(c ? I_CENTER2 : I_CENTER1, "0V TO CENTER", "", false);
      add(c ? I_ON2 : I_ON1, "DISPLAY", s.on[c] ? "ON" : "OFF", false, s.on[c]);
      add(c ? I_PR2 : I_PR1, "PROBE", s.probe[c] ? "10X" : "1X", false, s.probe[c]);
      break;
    }
    case T_TIME:
      shortNum(b, tdiv(), "s"); add(I_TDIV, "TIME/DIV", b, true);
      eng(b, s.hpos * tdiv(), "s", 3, true); add(I_HPOS, "H POSITION", b, true);
      add(I_HZERO, "H POS TO 0", "", false);
      add(I_VIEW, "VIEW", s.view == V_YT ? "Y-T" : s.view == V_XY ? "X-Y" : "FFT", false, s.view != V_YT);
      add(I_ROLL, "ROLL >=100ms", s.rollAuto ? "AUTO" : "OFF", false, s.rollAuto);
      break;
    case T_TRIG:
      eng(b, s.level * scaleOf(s.trigCh), "V", 3, true); add(I_TLEV, "LEVEL", b, true);
      add(I_T50, "SET TO 50%", "", false);
      add(I_TSRC, "SOURCE", CHN[s.trigCh], false);
      add(I_TSLOPE, "SLOPE", s.slope == 0 ? "RISING" : s.slope == 1 ? "FALLING" : "BOTH", false);
      add(I_TMODE, "MODE", s.trigMode ? "NORMAL" : "AUTO", false);
      if (s.hold) shortNum(b, HO[s.hold], "s"); else strcpy(b, "OFF");
      add(I_THOLD, "HOLDOFF", b, true);
      break;
    case T_MEAS:
      add(I_MEAS, "MEASURE", s.meas ? "ON" : "OFF", false, s.meas);
      add(I_MSRC, "SOURCE", s.mch == 0 ? "CH1+CH2" : CHN[s.mch - 1], false);
      add(I_MPAGE, "ITEMS (1CH)", s.mpage ? "TIME" : "VOLT", false);
      break;
    case T_CURS:
      add(I_CMODE, "CURSOR", s.cmode == 0 ? "OFF" : s.cmode == 1 ? "TIME" : "VOLT", false, s.cmode);
      add(I_CSRC, "SOURCE", CHN[s.csrc], false);
      add(I_CA, "CURSOR A", "", true); add(I_CB, "CURSOR B", "", true); add(I_CAB, "MOVE A+B", "", true);
      break;
    case T_DISP:
      add(I_ACQ, "ACQUIRE", s.acq == 0 ? "SAMPLE" : s.acq == 1 ? "PEAK" : "HI-RES", false, s.acq);
      if (s.avg) snprintf(b, sizeof b, "%d", AVN[s.avg]); else strcpy(b, "OFF");
      add(I_AVG, "AVERAGE", b, true);
      add(I_INTERP, "INTERPOLATE", s.sinc ? "SIN(X)/X" : "LINEAR", false);
      add(I_GRID, "GRID", s.grid ? "ON" : "OFF", false, s.grid);
      add(I_LINE, "TRACE", s.thick ? "THICK" : "THIN", false);
      snprintf(b, sizeof b, "%d%%", s.bright); add(I_BRIGHT, "BRIGHTNESS", b, true);
      break;
    case T_UTIL:
      add(I_ZERO, "ZERO CAL", "START", false);
      for (int c = 0; c < 2; c++) { snprintf(b, sizeof b, "%+.1f%%", (s.gain[c][div20_[c]] - 1) * 100); add(c ? I_GAIN2 : I_GAIN1, c ? "CH2 GAIN TRIM" : "CH1 GAIN TRIM", b, true); }
      add(I_HWCHK, "CH/CLOCK CHECK", s.swapCh ? (s.edgeNeg ? "SWAP / NEG" : "SWAP / POS") : (s.edgeNeg ? "NORM / NEG" : "NORM / POS"), false);
      add(I_CALOUT, "CAL OUT 1kHz", s.calOut ? "ON" : "OFF", false, s.calOut);
      add(I_DEFAULT, "DEFAULT SETUP", now_ < defAt_ ? "TAP AGAIN" : "", false, now_ < defAt_);
      break;
    default:
      add(I_DMODE, "FUNCTION", s.dmode == 0 ? "DC V" : s.dmode == 1 ? "AC V" : "AC+DC V", false);
      add(I_DHOLD, "HOLD", hold_ ? "ON" : "OFF", false, hold_);
      add(I_DREL, "RELATIVE", rel_ ? "ON" : "OFF", false, rel_);
      add(I_DMM, "MIN/MAX", "RESET", false);
      add(I_DRANGE, "RANGE", s.drange ? "HOLD" : "AUTO", false, s.drange);
      add(I_DZERO, "ZERO CAL", "START", false);
  }
  return n;
}

void App::press(Id id) {
  if (job_ && id != I_RUN) return;
  Item it[8];
  int n = items(it);
  for (int i = 0; i < n; i++) if (it[i].id == id && it[i].knob) { focus = id; return; }
  bool analog = false, ap = true;
  switch (id) {
    case I_RUN:
      if (job_) { job_ = 0; ap = true; hwG_[0] = -1; toast("中止しました"); break; }
      run = !run; single_ = false; break;
    case I_SINGLE: run = true; single_ = true; break;
    case I_AUTOSET: startJob(1); return;
    case I_DSODMM: s.dmm ^= 1; tab = s.dmm ? T_DMM : T_CH1; focus = s.dmm ? I_NONE : I_V1; dmOk_ = false; run = true; single_ = false; hold_ = rel_ = false; histN_ = 0; dg_[0] = dg_[1] = 0; memset(hash_, 0, sizeof hash_); plotKey_ = 0; if (d_) { d_->fillRect(0, 56, 1066, 570, 0u); hw_->blitInvalidate(); } break;
    case I_ON1: case I_ON2: { int c = id == I_ON2; if (s.on[c] && !s.on[!c]) { toast("CHを両方OFFにはできません"); return; } s.on[c] ^= 1; break; }
    case I_PR1: s.probe[0] ^= 1; break;
    case I_PR2: s.probe[1] ^= 1; break;
    case I_CENTER1: s.pos[0] = 0; break;
    case I_CENTER2: s.pos[1] = 0; break;
    case I_HZERO: s.hpos = 0; break;
    case I_VIEW: s.view = (s.view + 1) % 3; break;
    case I_ROLL: s.rollAuto ^= 1; break;
    case I_TSRC: s.trigCh ^= 1; s.on[s.trigCh] = 1; setLevel(s.level); break;
    case I_TSLOPE: s.slope = (s.slope + 1) % 3; break;
    case I_TMODE: s.trigMode ^= 1; break;
    case I_T50: { const Meas& m = m_[s.trigCh]; if (m.ok) setLevel((m.vmax + m.vmin) / 2); else toast("波形がないので決められません"); break; }
    case I_MEAS: s.meas ^= 1; ap = false; break;
    case I_MSRC: s.mch = (s.mch + 1) % 3; s.meas = 1; ap = false; break;
    case I_MPAGE: s.mpage ^= 1; if (s.mch == 0) s.mch = 1; s.meas = 1; ap = false; break;
    case I_CMODE: s.cmode = (s.cmode + 1) % 3; focus = s.cmode ? I_CA : I_TDIV; ap = false; break;
    case I_CSRC: s.csrc ^= 1; ap = false; break;
    case I_ACQ: acqKeep_ = -1; s.acq = (s.acq + 1) % 3; break;
    case I_INTERP: s.sinc ^= 1; ap = false; break;
    case I_GRID: s.grid ^= 1; ap = false; break;
    case I_LINE: s.thick ^= 1; ap = false; break;
    case I_ZERO: case I_DZERO: startJob(2); return;
    case I_HWCHK: startJob(3); return;
    case I_CALOUT: s.calOut ^= 1; hw_->setCal(s.calOut); ap = false; break;
    case I_DEFAULT:
      if (now_ >= defAt_) { defAt_ = now_ + 3000; return; }
      { Settings t; memcpy(t.zero, s.zero, sizeof t.zero); memcpy(t.gain, s.gain, sizeof t.gain); t.swapCh = s.swapCh; t.edgeNeg = s.edgeNeg; s = t; acqKeep_ = -1; }
      for (int c = 0; c < 2; c++) clampV(c);
      hw_->setBright(s.bright); hw_->setCal(s.calOut); defAt_ = 0; run = true; single_ = false; toast("初期設定に戻しました(校正値は残しています)"); break;
    case I_DMODE: s.dmode = (s.dmode + 1) % 3; rel_ = false; histN_ = 0; for (int c = 0; c < 2; c++) { dMin_[c] = 1e9f; dMax_[c] = -1e9f; } ap = false; break;
    case I_DHOLD: hold_ ^= 1; ap = false; break;
    case I_DREL: rel_ ^= 1; if (rel_ && dmOk_) for (int c = 0; c < 2; c++) { const auto& r = dm_.ch[c]; relV_[c] = s.dmode == 0 ? r.dc : s.dmode == 1 ? r.acrms : hypotf(r.dc, r.acrms); } ap = false; break;
    case I_DMM: for (int c = 0; c < 2; c++) { dMin_[c] = 1e9f; dMax_[c] = -1e9f; } histN_ = 0; ap = false; break;
    case I_DRANGE: s.drange ^= 1; ap = false; break;
    default: return;
  }
  redraw_ = true;
  needSave_ = true; lastChange_ = now_;
  if (ap) dirty(analog);
}

void App::adjust(Id id, int d) {
  if (!d || job_) return;
  int ad = abs(d);
  float acc = ad >= 6 ? d * 4 : ad >= 3 ? d * 2 : d;  // 速く回すと大きく動く
  bool ap = true;
  switch (id) {
    case I_V1: case I_V2: { int c = id == I_V2, o = s.vi[c]; s.vi[c] += clampT(d, -2, 2); clampV(c); if (o == s.vi[c]) { toast(div20_[c] ? (d > 0 ? "これが最大です" : "これより小さくするには DIPスイッチを1:2に") : (d > 0 ? "これより大きくするには DIPスイッチを1:20に" : "これが最小です"), 1500); return; } if (c == s.trigCh) setLevel(s.level); break; }
    case I_P1: case I_P2: { int c = id == I_P2; s.pos[c] = clampT(roundf((s.pos[c] + acc * .05f) * 100) / 100, -4.f, 4.f); if (c == s.trigCh) setLevel(s.level); break; }
    case I_TDIV: s.ti = clampT<int>(s.ti + clampT(d, -3, 3), 0, TN - 1); break;
    case I_HPOS: s.hpos = clampT(roundf((s.hpos + acc * .05f) * 100) / 100, -5.f, 5.f); break;
    case I_TLEV: setLevel(s.level + acc * .05f * vdiv(s.trigCh)); break;
    case I_THOLD: s.hold = clampT<int>(s.hold + d, 0, 6); break;
    case I_AVG: s.avg = clampT<int>(s.avg + d, 0, 6); avN_ = 0; ap = false; break;
    case I_BRIGHT: s.bright = clampT<int>(s.bright + d * 5, 10, 100); hw_->setBright(s.bright); ap = false; break;
    case I_GAIN1: case I_GAIN2: { int c = id == I_GAIN2; float& g = s.gain[c][div20_[c]]; g = clampT(g + d * .001f, .9f, 1.1f); break; }
    case I_CA: case I_CB: case I_CAB:
      for (int k = 0; k < 2; k++) {
        if ((k == 0 && id == I_CB) || (k == 1 && id == I_CA)) continue;
        if (s.cmode == 1) s.ct[k] = clampT(s.ct[k] + acc * .02f, -5.f, 5.f); else s.cv[k] = clampT(s.cv[k] + acc * .02f, -4.f, 4.f);
      }
      ap = false; break;
    default: return;
  }
  redraw_ = true;
  needSave_ = true; lastChange_ = now_;
  if (ap) dirty();
}

// ---- 自動処理: 1=オートセット 2=ゼロ校正 3=CH識別とクロックエッジ ----
void App::jobCfg(int g1, int g2, uint8_t mask, bool rawCode, bool swap) {
  hw_->setAnalog(g1, g2, mask);
  hwG_[0] = -1;                                      // 終了後に必ず書き直す
  AcqCfg c;
  c.dmm = true; c.chMask = mask; c.swapCh = swap; c.settleWords = SETTLE;
  int g[2] = {g1, g2};
  for (int i = 0; i < 2; i++) {
    c.sc[i].lsb = rawCode ? 1 : 2 * FS_VOLT[div20_[i]][g[i]] / 1024 * s.gain[i][div20_[i]];
    c.sc[i].zero = rawCode ? 0 : s.zero[i][div20_[i]][g[i]];
  }
  hw_->acqChanged(c);
  acq_->setCfg(c);
  jcnt_ = 0;
}

void App::startJob(int j) {
  job_ = j; step_ = 0;
  needApply_ = false;
  if (j == 1) { toast("オートセット中...", 5000); jobCfg(0, 0, 3, false, s.swapCh); }
  if (j == 2) { toast("ゼロ校正中... 入力端子をGNDに短絡しておいてください", 8000); jobCfg(0, 0, 3, true, s.swapCh); }
  if (j == 3) { toast("CH識別とクロックを確認中... CH1だけに1V以上を加えておいてください", 8000); hw_->setEdge(false); jobCfg(0, 0, 1, true, false); }
}

void App::job(const DmmOut& o) {
  if (o.gen != acq_->gen() || ++jcnt_ < (job_ == 1 ? 2 : 1)) return;
  auto finish = [&](const char* msg, uint32_t ms = 3500) { job_ = 0; toast(msg, ms); dirty(true); };
  if (job_ == 1) {
    static float pp[2], fr[2], mid[2];
    if (step_ == 0) {
      int g[2];
      for (int c = 0; c < 2; c++) {
        float m = std::max(fabsf(o.ch[c].mx), fabsf(o.ch[c].mn)) * 1.1f;
        g[c] = 0;
        for (int k = 3; k > 0; k--) if (FS_VOLT[div20_[c]][k] > m) { g[c] = k; break; }
      }
      step_ = 1;
      jobCfg(g[0], g[1], 3, false, s.swapCh);
      return;
    }
    for (int c = 0; c < 2; c++) { pp[c] = o.ch[c].mx - o.ch[c].mn; fr[c] = o.ch[c].freq; mid[c] = (o.ch[c].mx + o.ch[c].mn) / 2; }
    bool sig[2];
    for (int c = 0; c < 2; c++) sig[c] = pp[c] > FS_VOLT[div20_[c]][3] * .08f;
    bool two = sig[0] && sig[1];
    int any = sig[0] || sig[1];
    s.view = V_YT; s.hpos = 0; s.slope = 0; s.trigMode = TRIG_AUTO; run = true; single_ = false;
    if (any) for (int c = 0; c < 2; c++) s.on[c] = sig[c];
    for (int c = 0; c < 2; c++) {
      if (!s.on[c]) continue;
      float room = two ? 3.4f : 6.4f;               // 使うdiv数
      float ctr = two ? (c ? -2.f : 2.f) : 0;
      s.vi[c] = 0; clampV(c);
      while (s.vi[c] < 7) {
        int o0 = s.vi[c];
        float ps = ctr - mid[c] / vdiv(c);
        if (pp[c] <= room * vdiv(c) && fabsf(ps) <= 4) break;
        s.vi[c]++; clampV(c);
        if (s.vi[c] == o0) break;
      }
      if (pp[c] > room * vdiv(c)) ctr = (c ? -1.f : 1.f) * std::max(0.f, 3.8f - pp[c] / vdiv(c) / 2);  // 最大レンジでも収まらない
      s.pos[c] = clampT(roundf((ctr - mid[c] / vdiv(c)) * 10) / 10, -4.f, 4.f);
    }
    s.trigCh = sig[0] && fr[0] > 0 ? 0 : sig[1] && fr[1] > 0 ? 1 : sig[1] && !sig[0];
    setLevel(mid[s.trigCh]);
    float f = fr[s.trigCh];
    s.ti = f > 0 ? 0 : 13;
    if (f > 0) while (s.ti < TN - 1 && TD[s.ti] * 10 * f < 2.5f) s.ti++;
    tab = T_TIME; focus = I_TDIV;
    finish(any ? "オートセット完了" : "信号が見つかりませんでした", 2000);
  } else if (job_ == 2) {
    for (int c = 0; c < 2; c++) {
      if (o.ch[c].acrms > 12 || fabsf(o.ch[c].dc - 511.5f) > 60) {
        char b[96]; snprintf(b, sizeof b, "ゼロ校正を中止: CH%d に電圧があります。GNDに短絡してください", c + 1);
        finish(b, 5000); return;
      }
      jz_[c][step_] = o.ch[c].dc;
    }
    if (++step_ < 4) { jobCfg(step_, step_, 3, true, s.swapCh); return; }
    for (int c = 0; c < 2; c++) memcpy(s.zero[c][div20_[c]], jz_[c], sizeof jz_[c]);
    char b[96]; snprintf(b, sizeof b, "ゼロ校正完了 (CH1 1:%d / CH2 1:%d)。もう一方の減衰比でも行ってください", div20_[0] ? 20 : 2, div20_[1] ? 20 : 2);
    finish(b, 5000);
  } else if (job_ == 3) {
    // 0: CH1 立上り 1: CH1 立下り 2: CH2 3: 交互
    if (step_ == 0) { jv_[0] = o.ch[0].dc; jv_[1] = o.ch[0].acrms; hw_->setEdge(true); step_ = 1; jobCfg(0, 0, 1, true, false); }
    else if (step_ == 1) {
      jv_[2] = o.ch[0].acrms;
      s.edgeNeg = jv_[2] < jv_[1] * .7f - .2f;       // はっきり良いときだけ立下りにする
      hw_->setEdge(s.edgeNeg); step_ = 2; jobCfg(0, 0, 2, true, false);
    } else if (step_ == 2) { jv_[3] = o.ch[1].dc; step_ = 3; jobCfg(0, 0, 3, true, false); }
    else {
      float a = jv_[0], b = jv_[3], m0 = o.ch[0].dc, m1 = o.ch[1].dc;
      if (fabsf(a - b) < 8) { finish("CH1とCH2の差が小さく判定できません。CH1だけに1V以上を加えてください", 5000); return; }
      s.swapCh = fabsf(m0 - a) + fabsf(m1 - b) > fabsf(m0 - b) + fabsf(m1 - a);
      char t[96]; snprintf(t, sizeof t, "確認完了: CH識別=%s, 読み取り=%s (雑音 %.1f / %.1f LSB)", s.swapCh ? "反転" : "標準", s.edgeNeg ? "立下り" : "立上り", jv_[1], jv_[2]);
      finish(t, 6000);
    }
  }
}

// ---- 毎回の処理 ----
void App::tick(uint32_t ms, const Touch& t) {
  now_ = ms;
  for (int c = 0; c < 2; c++) {
    bool v = hw_->div20(c);
    if (v != div20_[c]) {
      div20_[c] = v; clampV(c); if (job_) { job_ = 0; hwG_[0] = -1; }
      char b[64]; snprintf(b, sizeof b, "CH%d 減衰比 1:%d", c + 1, v ? 20 : 2); toast(b);
      dirty(true);
    }
  }
  touch(t);
  if (int e = hw_->encoder()) {
    int k = e;
    if (ms - lastEnc_ < 60 && abs(e) == 1 && focus != I_V1 && focus != I_V2 && focus != I_TDIV) k = e * 3;
    lastEnc_ = ms;
    if (focus != I_NONE) adjust(focus, k);
  }
  if (needApply_ && !job_) { needApply_ = false; apply(needAnalog_); needAnalog_ = false; }

  DmmOut o;
  if (acq_->takeDmm(o)) {
    if (job_) job(o);
    else if (s.dmm && o.gen == acq_->gen()) {
      bool chg = false;
      if (!s.drange) for (int c = 0; c < 2; c++) {
        float m = std::max(fabsf(o.ch[c].mx), fabsf(o.ch[c].mn)), fs = FS_VOLT[div20_[c]][dg_[c]];
        if ((o.ch[c].clip || m > fs * .95f) && dg_[c] > 0) { dg_[c] = 0; chg = true; }
        else if (dg_[c] < 3 && m < FS_VOLT[div20_[c]][dg_[c] + 1] * .85f) {
          while (dg_[c] < 3 && m < FS_VOLT[div20_[c]][dg_[c] + 1] * .85f) dg_[c]++;
          chg = true;
        }
      }
      if (chg) dirty();
      else if (!hold_ && run) {
        dm_ = o; dmOk_ = true;
        for (int c = 0; c < 2; c++) {
          const auto& r = o.ch[c];
          float v = s.dmode == 0 ? r.dc : s.dmode == 1 ? r.acrms : hypotf(r.dc, r.acrms);
          dMin_[c] = std::min(dMin_[c], v); dMax_[c] = std::max(dMax_[c], v);
          if (histN_ >= 240) memmove(hist_[c], hist_[c] + 1, 239 * 4);
          hist_[c][std::min(histN_, 239)] = v;
        }
        if (histN_ < 240) histN_++;
      }
    }
  }
  if (!s.dmm && !job_) {
    if (const Frame* f = acq_->takeFrame()) {
      f_ = f; newFrame_ = true; lastFrame_ = ms; frames_++;
      if (single_ && f->triggered && f->gen == acq_->gen()) { run = false; single_ = false; }
    }
  }
  if (acq_->stat.overrun != ovSeen_) {                // 間引き処理が間に合わないときは軽い方式へ
    if (ms - ovAt_ > 3000) { ovAt_ = ms; ovSeen_ = acq_->stat.overrun; }
    else if (acq_->stat.overrun - ovSeen_ > 20) {
      ovSeen_ = acq_->stat.overrun;
      if (s.acq != ACQ_SAMPLE && !s.dmm) { acqKeep_ = s.acq; s.acq = ACQ_SAMPLE; toast("処理が間に合わないため SAMPLE に切り替えました", 4000); dirty(); }
    }
  }
  if (s.dmm) { uint32_t t0 = hw_->micros(); drawDmm(); prof.dmm += hw_->micros() - t0; }
  else if (newFrame_ || redraw_ || lvlShow_ > ms - 100) {
    uint32_t t0 = hw_->micros();
    if (f_) frame(*f_);
    uint32_t t1 = hw_->micros();
    drawPlot();
    prof.calc += t1 - t0; prof.plot += hw_->micros() - t1; prof.draws++;
    newFrame_ = redraw_ = false;
  }
  uint32_t t2 = hw_->micros();
  drawStrip();
  drawChrome();
  prof.other += hw_->micros() - t2;
  const uint32_t t3 = hw_->micros();
  if (hw_->flush()) { prof.sync += hw_->micros() - t3; prof.syncs++; }
  if (needSave_ && ms - lastChange_ > 3000) {
    needSave_ = false;
    Settings t = s;
    if (acqKeep_ >= 0) t.acq = acqKeep_;             // 自動の切り替えは保存しない
    hw_->save(&t, sizeof t);
  }
}

const char* App::status(char* b, size_t n) {
  static const char* A[] = {"SAMPLE", "PEAK", "HI-RES"};
  char t[24];
  shortNum(t, tdiv(), "s");
  if (s.dmm) snprintf(b, n, "DMM");
  else snprintf(b, n, "%s/div %s %dch T:CH%d%+.2fV %s", t, A[s.acq], hwMask_ == 3 ? 2 : 1, s.trigCh + 1, s.level, !run ? "STOP" : roll_ ? "ROLL" : f_ && f_->triggered ? "TRIG" : "AUTO");
  return b;
}

// 波形から列ごとの値・測定値を作る
void App::frame(const Frame& f) {
  const float td = tdiv(), px = td / 100, h = f.roll ? 0 : s.hpos * td, left = h - 5 * td;
  const bool meas = redraw_ || now_ - lastMeas_ >= 120;  // 測定は毎秒8回で足りる
  if (meas) lastMeas_ = now_;
  for (int c = 0; c < 2; c++) {
    if (!(f.chMask >> c & 1)) { m_[c] = Meas(); continue; }
    bool dense = px / f.dt > .5f;
    curveColumns(f, c, left, px, s.sinc && !dense, lo_[c], hi_[c]);
    if (meas) m_[c] = measure(f, c, left, h + 5 * td);
  }
  if (s.avg && !f.roll && f.triggered) {             // トリガにそろえて列ごとに平均
    uint32_t key = f.gen;
    if (key != avKey_) { avN_ = 0; avKey_ = key; }
    if (newFrame_ || !avN_) {
      int n = std::min(++avN_, AVN[s.avg]);
      for (int c = 0; c < 2; c++) if (f.chMask >> c & 1) for (int x = 0; x < PLOT_W; x++) {
        float v = lo_[c][x] <= hi_[c][x] ? (lo_[c][x] + hi_[c][x]) / 2 : 0;
        av_[c][x] = n == 1 ? v : av_[c][x] + (v - av_[c][x]) / n;
      }
    }
    for (int c = 0; c < 2; c++) if (f.chMask >> c & 1) for (int x = 0; x < PLOT_W; x++) if (lo_[c][x] <= hi_[c][x]) {
      float a = av_[c][x], b = x + 1 < PLOT_W ? av_[c][x + 1] : a;
      lo_[c][x] = std::min(a, b); hi_[c][x] = std::max(a, b);
    }
  }
  if (s.view == V_FFT) for (int c = 0; c < 2; c++) fftN_[c] = (f.chMask >> c & 1) ? spectrum(f, c, db_[c], 4096, work_) : 0;
  if (s.view == V_XY && f.chMask == 3) {
    memset(xy_, 0, 512 * 512);
    int ox = 0, oy = 0; bool have = false;
    for (int i = 0; i < f.n; i++) {
      int x = 256 + (int)lroundf((ptVolt(f, 0, i) / vdiv(0) + s.pos[0]) * 64), y = 256 - (int)lroundf((ptVolt(f, 1, i) / vdiv(1) + s.pos[1]) * 64);
      x = clampT(x, 0, 511); y = clampT(y, 0, 511);
      if (have) {
        int st = std::max(1, std::max(abs(x - ox), abs(y - oy)));
        for (int k = 0; k <= st; k++) xy_[(ox + (x - ox) * k / st) * 512 + oy + (y - oy) * k / st] = 1;
      }
      ox = x; oy = y; have = true;
    }
  }
}
