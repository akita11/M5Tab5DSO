// 画面の描画とタッチ操作
#include "app.h"
#include <math.h>
#include <string.h>
#include <stdarg.h>
#include <algorithm>

static constexpr uint16_t C(uint8_t r, uint8_t g, uint8_t b) { return (r >> 3) << 11 | (g >> 2) << 5 | b >> 3; }
static const int PX = 36, PY = 60, PH = 512, DIV = 64, SW = 1066;   // 波形領域とその左側の幅
static const int MX = 1072, RW = 208, IY = 134, IH = 96, IP = 98;     // 右メニュー
static const uint16_t BG = C(16, 18, 24), PANEL = C(34, 38, 48), PANEL2 = C(52, 58, 72), TXT = C(230, 234, 240), DIM = C(140, 148, 160),
                      GRIDC = C(56, 60, 68), AXIS = C(96, 100, 110), TRG = C(255, 140, 40), CUR = C(120, 230, 140), CRED = C(230, 60, 60), CGRN = C(50, 180, 80), CBLU = C(60, 130, 240);
static const uint16_t CHC[2] = {C(255, 220, 40), C(60, 210, 255)}, CHD[2] = {C(96, 82, 14), C(20, 76, 94)};

static uint32_t fnv(const void* p, size_t n, uint32_t h = 2166136261u) { auto b = (const uint8_t*)p; while (n--) h = (h ^ *b++) * 16777619u; return h; }
static uint32_t hs(const char* t, uint32_t h) { return fnv(t, strlen(t), h); }

bool App::region(int slot, int x, int y, int w, int h, uint32_t hash, const std::function<void(M5Canvas&)>& fn, bool force) {
  hash |= 1;
  if (!force && hash_[slot] == hash) return false;
  // 内部RAMの小さな帯に分けて描く。帯の外は切り取るので、fnは全体の座標で描けばよい
  static uint16_t band[24000];
  // 帯の境目は画面の16行ごとにそろえる(blitSpriteが16画素単位で変化を調べるため)
  const int bh = sizeof band / 2 / w & ~15;
  for (int y0 = 0, n; y0 < h; y0 += n) {
    n = std::min(bh - (y + y0) % 16, h - y0);
    M5Canvas cv;
    cv.setBuffer(band - y0 * w, w, h, 16);
    cv.setClipRect(0, y0, w, n);
    cv.fillRect(0, y0, w, n, BG);
    fn(cv);
    const uint32_t t0 = hw_->micros();
    if (!hw_->blitSprite(x, y + y0, w, n, band)) d_->pushImage(x, y + y0, w, n, (const lgfx::swap565_t*)band);
    prof.blit += hw_->micros() - t0;
  }
  hash_[slot] = hash;
  return true;
}

// ---- 波形 ----
void App::drawPlot() {
  for (int c = 0; c < 2; c++) {
    bool on = f_ && (f_->chMask >> c & 1) && s.on[c];
    for (int x = 0; x < PLOT_W; x++) {
      cl_[c][x] = 1; ch_[c][x] = 0;
      if (!on || lo_[c][x] > hi_[c][x]) continue;
      float k = DIV / vdiv(c), z = PH / 2 - s.pos[c] * DIV;
      int a = (int)lroundf(z - hi_[c][x] * k), b = (int)lroundf(z - lo_[c][x] * k);
      if (b - a < 1 + s.thick) { a = (a + b) / 2 - s.thick; b = a + 1 + s.thick; }
      cl_[c][x] = std::max(-3000, std::min(PH - 2, a)); ch_[c][x] = std::max(1, std::min(3000, b));
    }
  }
  if (s.view == V_FFT && f_) {                       // 0..fs/2 を横幅いっぱいに、縦は10dB/div
    for (int c = 0; c < 2; c++) {
      int n = fftN_[c] / 2;
      int prev = PH;
      for (int x = 0; x < PLOT_W; x++) {
        cl_[c][x] = 1; ch_[c][x] = 0;
        if (!n || !s.on[c]) continue;
        int i0 = x * n / PLOT_W, i1 = std::max(i0 + 1, (x + 1) * n / PLOT_W);
        float v = -200;
        for (int i = i0; i < i1 && i < n; i++) v = std::max(v, db_[c][i]);
        int y = std::max(0, std::min(PH - 1, (int)lroundf((20 - v) / 10 * DIV)));
        if (!x) prev = y;
        cl_[c][x] = std::min(prev, y); ch_[c][x] = std::max(prev, y) + 1;
        prev = y;
      }
    }
  }
  // 目盛やカーソルが変わったら全体を、そうでなければ線の動いた範囲だけを書く
  const uint32_t key = overlay();
  const bool full = key != plotKey_, xy = s.view == V_XY;
  plotKey_ = key;
  static uint16_t b[PH];
  d_->startWrite();
  auto put = [&](int x, int y0, int y1) {
    if (!hw_->blitColumn(PX + x, PY + y0, y1 - y0 + 1, b + y0)) d_->pushImage(PX + x, PY + y0, 1, y1 - y0 + 1, (const lgfx::rgb565_t*)(b + y0));
  };
  for (int x = 0; x < PLOT_W; x++) {
    int r[4][2], n = 0;                              // 書き直す範囲 (前回と今回の線)
    for (int c = 0; c < 2; c++) {
      int a = std::max(0, (int)cl_[c][x]), e = std::min(PH - 1, (int)ch_[c][x]), pa = pl_[c][x], pe = ph_[c][x];
      if (cl_[c][x] > ch_[c][x]) { a = 1; e = 0; }
      pl_[c][x] = a; ph_[c][x] = e;
      if (a <= e) { r[n][0] = a; r[n++][1] = e; }
      if (pa <= pe) { r[n][0] = pa; r[n++][1] = pe; }
    }
    if (full || (xy && x >= 244 && x < 756)) { column(x, b); put(x, 0, PH - 1); continue; }
    if (xy || !n) continue;
    column(x, b);
    for (int i = 1; i < n; i++) for (int k = i; k > 0 && r[k][0] < r[k - 1][0]; k--) { std::swap(r[k][0], r[k - 1][0]); std::swap(r[k][1], r[k - 1][1]); }
    int a = r[0][0], e = r[0][1];
    for (int i = 1; i < n; i++) {
      if (r[i][0] <= e + 8) { e = std::max(e, r[i][1]); continue; }
      put(x, a, e);
      a = r[i][0]; e = r[i][1];
    }
    put(x, a, e);
  }
  d_->endWrite();
  hw_->blitDone(PX, PY, PLOT_W, PH);
}

// 線以外の表示の位置を決め、その組み合わせを表す値を返す
uint32_t App::overlay() {
  const bool yt = s.view == V_YT;
  ovY_ = -1; ovX_ = -99; ovC_[0] = ovC_[1] = -1;
  if (yt && now_ < lvlShow_) {
    int y = PH / 2 - (int)lroundf((s.level / vdiv(s.trigCh) + s.pos[s.trigCh]) * DIV);
    if (y >= 0 && y < PH) ovY_ = y;
  }
  if (yt && !(f_ && f_->roll)) ovX_ = 500 - (int)lroundf(s.hpos * 100);
  if (yt && s.cmode) for (int k = 0; k < 2; k++)
    ovC_[k] = s.cmode == 1 ? std::max(0, std::min(PLOT_W - 1, 500 + (int)lroundf(s.ct[k] * 100))) : std::max(0, std::min(PH - 1, PH / 2 - (int)lroundf(s.cv[k] * DIV)));
  int v[] = {ovY_, ovX_, ovC_[0], ovC_[1], s.view, s.grid, s.cmode, tab == T_CH2, f_ && f_->chMask == 3};
  return fnv(v, sizeof v) | 1;
}

static void gridColumn(int x, uint16_t* b) {
  if (x == 500) for (int y = 0; y < PH; y++) b[y] = AXIS;
  else if (x % 100 == 0) for (int y = 0; y < PH; y += 4) b[y] = GRIDC;
  if (x % 5 == 0) for (int y = DIV; y < PH; y += DIV) b[y] = GRIDC;
  b[PH / 2] = AXIS;
  if (x % 20 == 0) for (int y = PH / 2 - 4; y <= PH / 2 + 4; y++) b[y] = AXIS;
  if (x >= 496 && x <= 504) for (int y = 0; y < PH; y += 13) b[y] = AXIS;
}

void App::column(int x, uint16_t* b) {
  // 目盛は x に対して同じ形の繰り返しなので、使い回す
  static uint16_t tpl[6][PH];
  static bool ok = false;
  if (!ok) { static const int X[5] = {1, 5, 20, 100, 500}; memset(tpl, 0, sizeof tpl); for (int k = 0; k < 5; k++) { gridColumn(X[k], tpl[k]); tpl[k][0] = tpl[k][PH - 1] = AXIS; } tpl[5][0] = tpl[5][PH - 1] = AXIS; ok = true; }
  if (!x || x == PLOT_W - 1) { for (int y = 0; y < PH; y++) b[y] = AXIS; }
  else {
    memcpy(b, tpl[!s.grid ? 5 : x == 500 ? 4 : x % 100 == 0 ? 3 : x % 20 == 0 ? 2 : x % 5 == 0 ? 1 : 0], PH * 2);
    if (s.grid && x >= 496 && x <= 504) for (int y = 0; y < PH; y += 13) b[y] = AXIS;
  }
  if (s.view == V_XY) {
    if (x >= 244 && x < 756 && f_ && f_->chMask == 3) {
      const uint8_t* p = xy_ + (x - 244) * 512;
      for (int y = 0; y < PH; y++) if (p[y]) b[y] = CUR;
    }
    return;
  }
  const int sel = tab == T_CH2;
  for (int k = 0; k < 2; k++) {                      // 選択中のCHを手前に
    int c = k ? sel : !sel;
    for (int y = pl_[c][x]; y <= ph_[c][x]; y++) b[y] = CHC[c];
  }
  if (ovY_ >= 0 && x % 12 < 7) b[ovY_] = TRG;         // トリガレベル
  const int d = abs(x - ovX_);                       // トリガ位置の▼
  for (int y = 1; y < 14 - d * 3 / 2; y++) b[y] = TRG;
  for (int k = 0; k < 2; k++) if (ovC_[k] >= 0) {
    if (s.cmode == 1) { if (x == ovC_[k]) for (int y = 0; y < PH; y++) if (y % 12 < (k ? 5 : 9)) b[y] = CUR; }
    else if (x % 12 < (k ? 5 : 9)) b[ovC_[k]] = CUR;
  }
}

// ---- 波形の左右・上・下・メニュー ----
static void box(M5Canvas& c, int x, int y, int w, int h, uint16_t col) { c.fillRoundRect(x, y, w, h, 8, col); }

void App::drawChrome() {
  char b[32];
  uint32_t h;
  // 上段: 状態・時間軸・トリガ
  const char* st = !run ? "STOP" : job_ ? "BUSY" : single_ ? "WAIT" : s.dmm ? "RUN" : roll_ ? "ROLL"
                   : !f_ || now_ - lastFrame_ > std::max<uint32_t>(300, (uint32_t)(tdiv() * 30000)) ? (s.trigMode ? "WAIT" : "AUTO") : f_->triggered ? "TRIG'D" : "AUTO";
  uint16_t sc = !run ? CRED : !strcmp(st, "TRIG'D") || !strcmp(st, "RUN") || !strcmp(st, "ROLL") ? CGRN : TRG;
  float rate = hwMask_ == 3 ? FS_HZ / 2 : FS_HZ;
  char l1[40], l2[48], l3[48];
  if (s.dmm) { strcpy(l1, "DIGITAL MULTIMETER"); l2[0] = l3[0] = 0; }
  else {
    char v[24];
    float t = tdiv(); const char* u = "s";
    if (t < .9e-6f) { t *= 1e9f; u = "ns"; } else if (t < .9e-3f) { t *= 1e6f; u = "us"; } else if (t < .9f) { t *= 1e3f; u = "ms"; }
    snprintf(l1, sizeof l1, "%g%s/div", roundf(t), u);
    eng(v, s.hpos * tdiv(), "s", 3, true);
    snprintf(l2, sizeof l2, "H %s  %dMSa/s", roll_ ? "---" : v, (int)(rate / 1e6f));
    eng(v, s.level * scaleOf(s.trigCh), "V", 3, true);
    snprintf(l3, sizeof l3, "%s", v);
  }
  bool demo = hw_->demo();
  h = hs(st, hs(l1, hs(l2, hs(l3, s.slope * 8 + s.trigCh * 4 + s.trigMode * 2 + demo + s.dmm * 64 + s.acq * 128 + s.avg * 1024 + 7))));
  region(0, 0, 0, SW, 56, h, [&](M5Canvas& c) {
    box(c, 4, 6, 116, 44, sc);
    c.setTextDatum(middle_center); c.setFont(&fonts::DejaVu24); c.setTextColor(TFT_WHITE); c.drawString(st, 62, 29);
    c.setTextDatum(middle_left); c.setTextColor(TXT); c.drawString(l1, 138, 29);
    if (!s.dmm) {
      c.setFont(&fonts::DejaVu18); c.setTextColor(DIM); c.drawString(l2, 316, 29);
      box(c, 590, 6, 270, 44, PANEL);
      c.setTextColor(TRG); c.drawString("T", 604, 29);
      int x = 632;                                    // エッジの向き
      for (int k = 0; k < (s.slope == 2 ? 2 : 1); k++) {
        bool up = s.slope == 2 ? k == 0 : s.slope == 0;
        int y0 = up ? 38 : 18, y1 = up ? 18 : 38;
        for (int o = 0; o < 2; o++) { c.drawFastHLine(x, y0 + o, 8, TRG); c.drawFastVLine(x + 8 + o, 18, 21, TRG); c.drawFastHLine(x + 8, y1 + o, 9, TRG); }
        x += 22;
      }
      c.setTextColor(CHC[s.trigCh]); c.drawString(s.trigCh ? "CH2" : "CH1", 682, 29);
      c.setTextColor(TXT); c.drawString(l3, 730, 29);
      c.setTextColor(DIM); c.setTextDatum(middle_right); c.drawString(s.trigMode ? "N" : "A", 852, 29);
      if (s.acq || s.avg) { c.setTextDatum(middle_left); c.setTextColor(CUR); c.drawString(s.avg ? "AVG" : s.acq == 1 ? "PEAK" : "HI-RES", 874, 29); }
    }
    if (demo) { box(c, SW - 100, 6, 96, 44, CBLU); c.setFont(&fonts::DejaVu24); c.setTextDatum(middle_center); c.setTextColor(TFT_WHITE); c.drawString("DEMO", SW - 52, 29); }
  });

  if (!s.dmm) {
    // 左: 0Vの位置  右: トリガレベル
    int zy[2]; for (int c = 0; c < 2; c++) zy[c] = std::max(10, std::min(PH - 11, PH / 2 - (int)lroundf(s.pos[c] * DIV)));
    bool yt = s.view == V_YT;
    h = fnv(zy, sizeof zy) ^ (s.on[0] + s.on[1] * 2 + yt * 4 + (tab == T_CH2) * 8);
    region(1, 0, PY, PX, PH, h, [&](M5Canvas& c) {
      if (!yt) return;
      for (int k = 0; k < 2; k++) {
        int i = k ? (tab == T_CH2) : (tab != T_CH2);
        if (!s.on[i]) continue;
        c.fillRect(4, zy[i] - 10, 20, 21, CHC[i]); c.fillTriangle(24, zy[i] - 10, 24, zy[i] + 10, 34, zy[i], CHC[i]);
        c.setFont(&fonts::DejaVu18); c.setTextColor(TFT_BLACK); c.setTextDatum(middle_center); c.drawString(i ? "2" : "1", 14, zy[i]);
      }
    });
    int ty = std::max(10, std::min(PH - 11, PH / 2 - (int)lroundf((s.level / vdiv(s.trigCh) + s.pos[s.trigCh]) * DIV)));
    region(2, PX + PLOT_W, PY, SW - PX - PLOT_W, PH, ty * 8 + yt * 4 + roll_ * 2 + 100001, [&](M5Canvas& c) {
      if (!yt || roll_) return;
      c.fillTriangle(1, ty, 11, ty - 10, 11, ty + 10, TRG); c.fillRect(11, ty - 10, 17, 21, TRG);
      c.setFont(&fonts::DejaVu18); c.setTextColor(TFT_BLACK); c.setTextDatum(middle_center); c.drawString("T", 19, ty);
    });
  }

  // 下段: タブ
  static const char* TN_[] = {"CH1", "CH2", "HORIZ", "TRIGGER", "MEASURE", "CURSOR", "ACQ/DISP", "UTILITY"};
  char ln[8][2][28] = {};
  h = tab + 77;
  if (!s.dmm) {
    for (int c = 0; c < 2; c++) {
      eng(b, vdiv(c) * scaleOf(c), "V", 1);
      snprintf(ln[c][0], 28, "%s/", b);
      snprintf(ln[c][1], 28, "1:%d x%s%s", div20_[c] ? 20 : 2, gain_[c] == 0 ? "1" : gain_[c] == 1 ? "2.5" : gain_[c] == 2 ? "5" : "10", s.probe[c] ? " P10" : "");
    }
    snprintf(ln[2][0], 28, "%s", s.view == V_YT ? "Y-T" : s.view == V_XY ? "X-Y" : "FFT");
    snprintf(ln[3][0], 28, "%s", s.trigMode ? "NORMAL" : "AUTO");
    snprintf(ln[4][0], 28, "%s", s.meas ? "ON" : "OFF");
    snprintf(ln[5][0], 28, "%s", s.cmode == 0 ? "OFF" : s.cmode == 1 ? "TIME" : "VOLT");
    snprintf(ln[6][0], 28, "%s", s.avg ? "AVERAGE" : s.acq == 0 ? "SAMPLE" : s.acq == 1 ? "PEAK" : "HI-RES");
    h = fnv(ln, sizeof ln, h) ^ (s.on[0] * 256 + s.on[1] * 512 + m_[0].clip * 1024 + m_[1].clip * 2048);
  }
  region(3, 0, 628, SW, 92, h, [&](M5Canvas& c) {
    if (s.dmm) {
      c.setFont(&fonts::lgfxJapanGothicP_24); c.setTextColor(DIM); c.setTextDatum(middle_left);
      c.drawString("DIPスイッチで範囲を選択 (1:2 = ±2V / 1:20 = ±20V)。AC100Vには接続禁止", 14, 46);
      return;
    }
    for (int i = 0; i < 8; i++) {
      int x = i * 133 + 2;
      uint16_t col = i < 2 ? CHC[i] : i == 3 ? TRG : TXT;
      bool sel = tab == i, off = i < 2 && !s.on[i];
      box(c, x, 2, 129, 88, sel ? PANEL2 : PANEL);
      c.fillRoundRect(x, 2, 129, 6, 3, off ? DIM : i < 4 ? col : sel ? CBLU : PANEL2);
      c.setTextDatum(top_center); c.setFont(&fonts::DejaVu18); c.setTextColor(off ? DIM : col); c.drawString(TN_[i], x + 64, 14);
      c.setTextColor(off ? DIM : TXT);
      if (i < 2) {
        c.setFont(&fonts::DejaVu24); c.drawString(off ? "OFF" : ln[i][0], x + 64, 36);
        c.setFont(&fonts::DejaVu12);
        if (m_[i].clip && !off) { c.setTextColor(CRED); c.setFont(&fonts::DejaVu18); c.drawString("CLIP", x + 64, 66); }
        else c.drawString(ln[i][1], x + 64, 69);
      } else c.drawString(ln[i][0], x + 64, 48);
    }
  });

  // 右上: 大きなボタン
  h = run + single_ * 2 + s.dmm * 4 + job_ * 8 + 55;
  region(4, MX, 0, RW, 132, h, [&](M5Canvas& c) {
    c.setTextDatum(middle_center); c.setFont(&fonts::DejaVu18); c.setTextColor(TFT_WHITE);
    box(c, 0, 4, 101, 58, run ? CGRN : CRED); c.drawString("RUN/", 50, 24); c.drawString("STOP", 50, 44);
    box(c, 105, 4, 101, 58, single_ ? TRG : PANEL2); c.drawString("SINGLE", 155, 34);
    box(c, 0, 68, 101, 58, job_ == 1 ? TRG : CBLU); c.drawString("AUTO", 50, 88); c.drawString("SET", 50, 108);
    box(c, 105, 68, 101, 58, PANEL2);
    c.setTextColor(s.dmm ? DIM : CUR); c.drawString("DSO", 155, 88); c.setTextColor(s.dmm ? CUR : DIM); c.drawString("DMM", 155, 108);
  });

  // 右: メニュー
  Item it[8];
  int n = items(it);
  for (int i = 0; i < 6; i++) {
    h = 1000 + i;
    if (i < n) { h = hs(it[i].val, hs(it[i].name, h)); h = (h ^ (it[i].id * 8 + it[i].on * 4 + it[i].knob * 2 + (focus == it[i].id))) * 16777619u; }
    region(5 + i, MX, IY + i * IP, RW, IH, h, [&](M5Canvas& c) {
      if (i >= n) return;
      const Item& t = it[i];
      bool foc = t.knob && focus == t.id;
      box(c, 0, 0, RW - 2, IH - 2, t.on ? C(30, 70, 60) : PANEL);
      if (foc) { c.drawRoundRect(0, 0, RW - 2, IH - 2, 8, TRG); c.drawRoundRect(1, 1, RW - 4, IH - 4, 7, TRG); c.drawRoundRect(2, 2, RW - 6, IH - 6, 6, TRG); }
      c.setTextDatum(top_center); c.setFont(&fonts::DejaVu18); c.setTextColor(foc ? TRG : DIM);
      c.drawString(t.name, RW / 2 - 1, t.val[0] || t.knob ? 12 : 36);
      c.setTextColor(TXT);
      if (t.knob) {
        c.setFont(&fonts::DejaVu18); c.drawString(t.val, RW / 2 - 1, 36);
        box(c, 8, 58, 90, 30, PANEL2); box(c, RW - 100, 58, 90, 30, PANEL2);
        c.setTextDatum(middle_center);
        c.fillRect(44, 72, 18, 3, TXT); c.fillRect(RW - 64, 72, 18, 3, TXT); c.fillRect(RW - 57, 64, 3, 18, TXT);
      } else if (t.val[0]) { c.setFont(&fonts::DejaVu24); if (c.textWidth(t.val) > RW - 14) c.setFont(&fonts::DejaVu18); c.drawString(t.val, RW / 2 - 1, 46); }
    });
  }
}

// ---- 波形の下の1段: お知らせ・カーソル・測定値 ----
void App::drawStrip() {
  static uint32_t last = 0;
  char t[10][2][24] = {};
  uint16_t col[10];
  int n = 0;
  auto add = [&](uint16_t c, const char* name, const char* v) { if (n < 10) { snprintf(t[n][0], 24, "%s", name); snprintf(t[n][1], 24, "%s", v); col[n++] = c; } };
  char b[32];
  bool msg = now_ < toastEnd_;
  if (msg) {
    region(21, 0, 574, SW, 52, hs(toast_, 99), [&](M5Canvas& c) {
      box(c, PX, 2, PLOT_W, 48, CBLU);
      c.setFont(&fonts::lgfxJapanGothicP_24); c.setTextColor(TFT_WHITE); c.setTextDatum(middle_center); c.drawString(toast_, PX + PLOT_W / 2, 26);
    });
    last = 0;
    return;
  }
  if (now_ - last < 250 && last) return;             // 数値は毎秒4回まで
  last = now_;
  if (s.dmm) {}
  else if (s.view == V_FFT && f_) {
    float fs2 = .5f / f_->dt;
    add(TXT, "SPAN", eng(b, fs2, "Hz", 3)); add(TXT, "TOP", "+20dBV"); add(TXT, "SCALE", "10dB/div");
    for (int c = 0; c < 2; c++) if (fftN_[c] && s.on[c]) {
      int k = 2; for (int i = 2; i < fftN_[c] / 2; i++) if (db_[c][i] > db_[c][k]) k = i;
      add(CHC[c], "PEAK", eng(b, k / (fftN_[c] * f_->dt), "Hz", 4));
      snprintf(b, sizeof b, "%.1fdBV", db_[c][k]); add(CHC[c], "LEVEL", b);
    }
  } else if (s.cmode && s.view == V_YT) {
    if (s.cmode == 1) {
      float d = tdiv(), h = f_ && f_->roll ? 0 : s.hpos;
      add(CUR, "A", eng(b, (s.ct[0] + h) * d, "s", 4, true)); add(CUR, "B", eng(b, (s.ct[1] + h) * d, "s", 4, true));
      float dt = (s.ct[1] - s.ct[0]) * d;
      add(CUR, "B-A", eng(b, dt, "s", 4, true)); add(CUR, "1/|B-A|", eng(b, dt ? 1 / fabsf(dt) : NAN, "Hz"));
      int c = s.csrc;
      if (f_ && (f_->chMask >> c & 1)) for (int k = 0; k < 2; k++) {
        int x = std::max(0, std::min(PLOT_W - 1, 500 + (int)lroundf(s.ct[k] * 100)));
        float v = lo_[c][x] <= hi_[c][x] ? (lo_[c][x] + hi_[c][x]) / 2 * scaleOf(c) : NAN;
        add(CHC[c], k ? "V(B)" : "V(A)", eng(b, v, "V", 4, true));
      }
    } else {
      int c = s.csrc; float k = vdiv(c) * scaleOf(c), a = (s.cv[0] - s.pos[c]) * k, e = (s.cv[1] - s.pos[c]) * k;
      add(CHC[c], "A", eng(b, a, "V", 4, true)); add(CHC[c], "B", eng(b, e, "V", 4, true)); add(CHC[c], "B-A", eng(b, e - a, "V", 4, true));
    }
  } else if (s.meas) {
    for (int c = 0; c < 2; c++) {
      if (!s.on[c] || (s.mch && s.mch != c + 1)) continue;
      const Meas& m = m_[c]; float k = scaleOf(c);
      if (s.mch == 0 || !s.mpage) { add(CHC[c], "Vpp", eng(b, m.vpp * k, "V", 3)); if (s.mch) { add(CHC[c], "Max", eng(b, m.vmax * k, "V", 3, true)); add(CHC[c], "Min", eng(b, m.vmin * k, "V", 3, true)); } add(CHC[c], "Mean", eng(b, m.mean * k, "V", 3, true)); add(CHC[c], "RMS", eng(b, m.rms * k, "V", 3)); }
      if (s.mch == 0 || s.mpage) add(CHC[c], "Freq", eng(b, m.freq, "Hz"));
      if (s.mch && s.mpage) { add(CHC[c], "Period", eng(b, m.period, "s")); add(CHC[c], "+Width", eng(b, m.pwidth, "s")); add(CHC[c], "Rise", eng(b, m.rise, "s", 3)); add(CHC[c], "Fall", eng(b, m.fall, "s", 3)); }
      if (s.mch == 0 || s.mpage) { if (isfinite(m.duty)) snprintf(b, sizeof b, "%.1f%%", m.duty); else strcpy(b, "----"); add(CHC[c], "Duty", b); }
    }
  }
  uint32_t h = fnv(t, sizeof t, 31 + n) ^ (n ? col[0] : 0) ^ (n ? col[n - 1] * 3 : 0);
  region(21, 0, 574, SW, 52, h, [&](M5Canvas& c) {
    if (!n) return;
    int w = PLOT_W / std::max(n, 5);
    for (int i = 0; i < n; i++) {
      int x = PX + i * w;
      c.fillRect(x, 4, 3, 44, col[i]);
      c.setTextDatum(top_left); c.setFont(&fonts::DejaVu12); c.setTextColor(DIM); c.drawString(t[i][0], x + 9, 5);
      c.setTextColor(TXT); c.setFont(&fonts::DejaVu18);
      if (c.textWidth(t[i][1]) > w - 10) c.setFont(&fonts::DejaVu12);
      c.drawString(t[i][1], x + 9, 25);
    }
  });
}

// ---- DMM ----
void App::drawDmm() {
  static uint32_t seen = 0;
  uint32_t key = dm_.seq * 64 + dmOk_ * 32 + hold_ * 16 + rel_ * 8 + s.dmode + histN_ * 7 + !run * 0x40000000u;
  if (key != seen || !hash_[11]) { seen = key; dmmMore_ = true; }
  if (!dmmMore_) return;
  // 横に5段 x 2CH の区画に分け、内容の変わった区画を1周に1つだけ描く(操作を待たせないため)
  static const int BY[6] = {0, 64, 184, 244, 360, 512};
  for (int q = 0; q < 10; q++, dmmPos_ = (dmmPos_ + 1) % 10) {
    const int c = dmmPos_ % 2, p = dmmPos_ / 2;
    const auto& r0 = dm_.ch[c];
    const float x0 = s.dmode == 0 ? r0.dc : s.dmode == 1 ? r0.acrms : hypotf(r0.dc, r0.acrms), v0 = (x0 - (rel_ ? relV_[c] : 0)) * scaleOf(c);
    uint32_t k0 = 500 + p + dmOk_ * 8 + s.dmode * 16 + div20_[c] * 64 + gain_[c] * 128 + s.probe[c] * 512;
    if (p == 0) k0 += hold_ * 1024 + rel_ * 2048;    // 見出し
    else if (p == 1) { char b[24]; snprintf(b, sizeof b, "%d/%d", (int)lroundf(v0 * (fabsf(v0) < .9995f ? 1e4f : 1e3f)), r0.clip + 2 * (fabsf(v0) < .9995f)); k0 = hs(b, k0); }
    else if (p == 2) k0 = k0 * 31 + (int)(x0 / FS_VOLT[div20_[c]][gain_[c]] * 486);
    else k0 = k0 * 31 + dm_.seq / (p == 3 ? 3 : 5) + (histN_ < 3) * 7777777u + (hold_ || !run) * dm_.seq * 5;
    const bool drew = region(11 + c * 5 + p, 4 + c * 532, 60 + BY[p], 526, BY[p + 1] - BY[p], k0, [&](M5Canvas& v) {
    const int o = BY[p];
    const auto& r = dm_.ch[c];
    char b[32];
    const float k = scaleOf(c);
    box(v, 0, -o, 526, 510, PANEL);
    if (p == 0) {
    v.fillRoundRect(0, 0, 526, 8, 4, CHC[c]);
    v.setTextDatum(top_left); v.setFont(&fonts::DejaVu24); v.setTextColor(CHC[c]); v.drawString(c ? "CH2" : "CH1", 18, 22);
    v.setTextColor(DIM);
    snprintf(b, sizeof b, "%s  1:%d%s%s", s.dmode == 0 ? "DC" : s.dmode == 1 ? "AC" : "AC+DC", div20_[c] ? 20 : 2, rel_ ? "  REL" : "", hold_ ? "  HOLD" : "");
    v.drawString(b, 90, 22);
    }
    if (!dmOk_ || !p) return;
    float x = s.dmode == 0 ? r.dc : s.dmode == 1 ? r.acrms : hypotf(r.dc, r.acrms);
    float val = (x - (rel_ ? relV_[c] : 0)) * k;
    if (p != 1) {}
    else if (r.clip) { v.setFont(&fonts::DejaVu40); v.setTextSize(1.7f); v.setTextColor(CRED); v.setTextDatum(middle_center); v.drawString("OVER", 263, 120 - o); v.setTextSize(1); }
    else {
      bool mv = fabsf(val) < .9995f && FS_VOLT[div20_[c]][gain_[c]] * k < 1;
      float a = mv ? val * 1000 : val;
      snprintf(b, sizeof b, mv ? "%+.1f" : fabsf(a) < 10 ? "%+.3f" : "%+.2f", a);
      v.setFont(&fonts::DejaVu72); v.setTextSize(1.25f); v.setTextColor(TXT); v.setTextDatum(middle_right); v.drawString(b, 424, 122 - o); v.setTextSize(1);
      v.setFont(&fonts::DejaVu40); v.setTextColor(DIM); v.setTextDatum(middle_left); v.drawString(mv ? "mV" : "V", 434, 136 - o);
    }
    float fs = FS_VOLT[div20_[c]][gain_[c]];            // 棒グラフ
    if (p == 2) {
    v.drawRect(18, 196 - o, 490, 20, DIM);
    int z = s.dmode == 0 ? 263 : 20, w = (int)(std::max(-1.f, std::min(1.f, x / fs)) * (s.dmode == 0 ? 243 : 486));
    v.fillRect(std::min(z, z + w), 198 - o, abs(w) + 1, 16, CHC[c]);
    if (s.dmode == 0) v.drawFastVLine(263, 190 - o, 32, TXT);
    v.setFont(&fonts::DejaVu12); v.setTextColor(DIM); v.setTextDatum(top_right); eng(b, fs * k, "V", 3); v.drawString(b, 508, 222 - o);
    v.setTextDatum(top_left); if (s.dmode == 0) { snprintf(b, sizeof b, "-"); eng(b + 1, fs * k, "V", 3); } else strcpy(b, "0"); v.drawString(b, 18, 222 - o);
    }
    if (p == 3) {
    const char* nm[6] = {"MAX", "MIN", s.dmode == 0 ? "AC rms" : "DC", "Vpp", "FREQ", "PEAK"};
    float vv[6] = {dMax_[c] * k, dMin_[c] * k, (s.dmode == 0 ? r.acrms : r.dc) * k, (r.mx - r.mn) * k, r.freq > 0 ? r.freq : NAN, (fabsf(r.mx) > fabsf(r.mn) ? r.mx : r.mn) * k};
    for (int i = 0; i < 6; i++) {
      int px = 18 + (i % 3) * 166, py = 248 - o + (i / 3) * 54;
      v.setFont(&fonts::DejaVu12); v.setTextColor(DIM); v.drawString(nm[i], px, py);
      v.setFont(&fonts::DejaVu24); v.setTextColor(TXT); if (fabsf(vv[i]) > 1e8f) vv[i] = NAN;
      eng(b, vv[i], i == 4 ? "Hz" : "V", 4, i != 4 && i != 3); v.drawString(b, px, py + 17);
    }
    }
    if (p < 4) return;
    const int gy = 366 - o, gh = 132;                       // 推移 (最近の約24秒)
    v.fillRect(18, gy, 490, gh, TFT_BLACK); v.drawRect(18, gy, 490, gh, GRIDC);
    int n = histN_;
    if (n > 1) {
      float lo = 1e9f, hi = -1e9f;
      for (int i = 0; i < n; i++) { lo = std::min(lo, hist_[c][i]); hi = std::max(hi, hist_[c][i]); }
      float mid = (lo + hi) / 2, sp = std::max(hi - lo, fs / 200) * 1.2f;
      for (int i = 1; i < n; i++) {
        auto y = [&](float q) { return gy + gh / 2 - (int)((q - mid) / sp * gh); };
        v.drawLine(22 + (i - 1) * 2, y(hist_[c][i - 1]), 22 + i * 2, y(hist_[c][i]), CHC[c]);
      }
      v.setFont(&fonts::DejaVu12); v.setTextColor(DIM);
      eng(b, (mid + sp / 2) * k, "V", 4, true); v.drawString(b, 24, gy + 4);
      eng(b, (mid - sp / 2) * k, "V", 4, true); v.drawString(b, 24, gy + gh - 18);
    }
    });
    if (drew) { prof.dmms++; dmmPos_ = (dmmPos_ + 1) % 10; return; }
  }
  dmmMore_ = false;
}

// ---- タッチ ----
Id App::hit(int x, int y, int& dir) {
  dir = 0;
  if (x >= MX) {
    if (y < 65) return x < MX + 103 ? I_RUN : I_SINGLE;
    if (y < 130) return x < MX + 103 ? I_AUTOSET : I_DSODMM;
    Item it[8];
    int n = items(it), i = (y - IY) / IP;
    if (i < 0 || i >= n) return I_NONE;
    if (it[i].knob && y - IY - i * IP > 48) dir = x < MX + RW / 2 ? -1 : 1;
    return it[i].id;
  }
  return I_NONE;
}

void App::touch(const Touch& t) {
  // grab_: 1=ボタン 2=未定(波形上) 3=水平位置 4=垂直位置 5=トリガレベル 6=カーソルA 7=カーソルB 8=2本指 9=無視
  if (t.n >= 2 && !s.dmm && (!down_ || grab_ == 2 || grab_ == 3 || grab_ == 4 || grab_ == 8)) {
    float dx = abs(t.x[0] - t.x[1]) + 1, dy = abs(t.y[0] - t.y[1]) + 1;
    if (grab_ != 8) { grab_ = 8; down_ = true; pinX_ = dx; pinY_ = dy; return; }
    bool hz = std::max(dx, pinX_) > std::max(dy, pinY_);   // 横に広げる=時間軸、縦=電圧軸
    int c = tab == T_CH2;
    if (hz) { if (dx > pinX_ * 1.5f) { adjust(I_TDIV, -1); pinX_ = dx; } else if (dx < pinX_ / 1.5f) { adjust(I_TDIV, 1); pinX_ = dx; } pinY_ = dy; }
    else { if (dy > pinY_ * 1.5f) { adjust(c ? I_V2 : I_V1, -1); pinY_ = dy; } else if (dy < pinY_ / 1.5f) { adjust(c ? I_V2 : I_V1, 1); pinY_ = dy; } pinX_ = dx; }
    return;
  }
  if (!t.n) { down_ = false; grab_ = 0; repId_ = I_NONE; return; }
  if (grab_ == 8) return;
  int x = t.x[0], y = t.y[0];
  if (!down_) {
    down_ = true; px_ = x; py_ = y; gx_ = gy_ = 0;
    int dir; Id id = hit(x, y, dir);
    if (id != I_NONE) {
      grab_ = 1;
      if (dir) { focus = id; adjust(id, dir); repId_ = id; repDir_ = dir; repAt_ = now_ + 450; }
      else press(id);
      return;
    }
    grab_ = 9;
    if (s.dmm) return;
    if (y >= 626 && x < SW) {                        // タブ: もう一度押すと、つまみの対象を切り替える
      Tab n = (Tab)std::min(7, x / 133);
      static const Id F0[] = {I_V1, I_V2, I_TDIV, I_TLEV, I_NONE, I_CA, I_AVG, I_NONE}, F1[] = {I_P1, I_P2, I_HPOS, I_THOLD, I_NONE, I_CB, I_BRIGHT, I_NONE};
      if (tab == n) { if (F0[n] != I_NONE) focus = focus == F0[n] ? F1[n] : F0[n]; }
      else { tab = n; if (F0[n] != I_NONE && !(n == T_CURS && !s.cmode)) focus = F0[n]; }
      if (n < 2 && !s.on[n]) { s.on[n] = 1; dirty(); }
      redraw_ = true;
      return;
    }
    if (x < SW && y >= PY && y < PY + PH && s.view == V_YT) {
      int ty = PY + PH / 2 - (int)((s.level / vdiv(s.trigCh) + s.pos[s.trigCh]) * DIV);
      grab_ = 2;
      if (x > PX + PLOT_W - 40 && abs(y - ty) < 60) { grab_ = 5; focus = I_TLEV; tab = T_TRIG; lvlShow_ = now_ + 1500; }
      else if (x < PX + 40) {
        for (int c = 0; c < 2; c++) if (s.on[c] && abs(y - (PY + PH / 2 - (int)(s.pos[c] * DIV))) < 40) { grab_ = 4; tab = (Tab)c; focus = c ? I_P2 : I_P1; redraw_ = true; }
      } else if (s.cmode) for (int k = 0; k < 2; k++) {
        float d = s.cmode == 1 ? fabsf(x - (PX + 500 + s.ct[k] * 100)) : fabsf(y - (PY + PH / 2 - s.cv[k] * DIV));
        if (d < 36) { grab_ = 6 + k; focus = k ? I_CB : I_CA; }
      }
    }
    return;
  }
  if (grab_ == 1) {                                  // 押し続けで連続変化
    if (repId_ != I_NONE && now_ >= repAt_) { adjust(repId_, repDir_); repAt_ = now_ + (repId_ == I_TDIV || repId_ == I_V1 || repId_ == I_V2 ? 260 : 60); }
    return;
  }
  int dx = x - px_, dy = y - py_;
  if (grab_ == 2) {
    if (abs(dx) < 14 && abs(dy) < 14) return;
    if (abs(dx) > abs(dy)) { grab_ = 3; focus = I_HPOS; tab = T_TIME; }
    else { grab_ = 4; int c = tab == T_CH2 || (tab != T_CH1 && !s.on[0]); tab = (Tab)c; focus = c ? I_P2 : I_P1; }
  }
  px_ = x; py_ = y;
  if (!dx && !dy) return;
  int c = tab == T_CH2;
  switch (grab_) {
    case 3: s.hpos = std::max(-5.f, std::min(5.f, s.hpos - dx / 100.f)); break;
    case 4: s.pos[c] = std::max(-4.f, std::min(4.f, s.pos[c] - dy / (float)DIV)); if (c == s.trigCh) { setLevel(s.level); } break;
    case 5: setLevel(s.level - dy / (float)DIV * vdiv(s.trigCh)); break;
    case 6: case 7: { int k = grab_ - 6; if (s.cmode == 1) s.ct[k] = std::max(-5.f, std::min(5.f, s.ct[k] + dx / 100.f)); else s.cv[k] = std::max(-4.f, std::min(4.f, s.cv[k] - dy / (float)DIV)); redraw_ = true; needSave_ = true; lastChange_ = now_; return; }
    default: return;
  }
  redraw_ = true;
  dirty();
}
