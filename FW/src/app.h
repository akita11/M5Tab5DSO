// 画面・操作・設定 (描画先とハードウエアは差し替え可能)
#pragma once
#include <M5GFX.h>
#include <functional>
#include "scope_math.h"

// ---- ハードウエアの窓口 ----
struct HwIf {
  virtual ~HwIf() {}
  virtual void setAnalog(int g1, int g2, uint8_t chMask) = 0;   // 利得(0..3)と取り込みCH
  virtual bool div20(int ch) = 0;                               // DIPスイッチ true=1:20
  virtual int encoder() = 0;                                    // 前回からのクリック数
  virtual void setCal(bool on) = 0;
  virtual void setEdge(bool neg) = 0;                           // ADCデータを読むクロックのエッジ
  virtual void setBright(int pct) = 0;
  virtual bool load(void* p, size_t n) = 0;
  virtual void save(const void* p, size_t n) = 0;
  virtual bool demo() { return false; }
  virtual void acqChanged(const AcqCfg&) {}
  // 画面の縦1列(x, y..y+n-1)を直接書く。使えないときはfalse
  virtual bool blitColumn(int, int, int, const uint16_t*) { return false; }
  virtual bool blitSprite(int, int, int, int, const uint16_t*) { return false; }
  virtual void blitInvalidate() {}                                // blitSprite以外で画面を書いたあとに呼ぶ
  virtual void blitDone(int, int, int, int) {}
  virtual bool flush() { return false; }                        // 直接書いた分を画面に反映する。何かしたらtrue
  virtual uint32_t micros() { return 0; }
};

struct Touch { int n = 0; int x[2] = {0, 0}, y[2] = {0, 0}; };

enum Tab : uint8_t { T_CH1, T_CH2, T_TIME, T_TRIG, T_MEAS, T_CURS, T_DISP, T_UTIL, T_DMM, T_NUM };
enum Id : uint8_t {
  I_NONE, I_V1, I_P1, I_ON1, I_PR1, I_V2, I_P2, I_ON2, I_PR2, I_CENTER1, I_CENTER2,
  I_TDIV, I_HPOS, I_HZERO, I_VIEW, I_ROLL,
  I_TSRC, I_TSLOPE, I_TMODE, I_TLEV, I_T50, I_THOLD,
  I_MEAS, I_MSRC, I_MPAGE,
  I_CMODE, I_CSRC, I_CA, I_CB, I_CAB,
  I_ACQ, I_AVG, I_INTERP, I_GRID, I_BRIGHT, I_LINE,
  I_ZERO, I_GAIN1, I_GAIN2, I_HWCHK, I_CALOUT, I_DEFAULT,
  I_DMODE, I_DHOLD, I_DREL, I_DMM, I_DRANGE, I_DZERO,
  I_RUN, I_SINGLE, I_AUTOSET, I_DSODMM
};
enum View : uint8_t { V_YT, V_XY, V_FFT };

struct Settings {
  uint32_t magic = 0x4D354F37;       // 構造を変えたら値を変える
  uint8_t on[2] = {1, 1}, probe[2] = {0, 0};
  int8_t vi[2] = {5, 5};             // V/divの番号
  float pos[2] = {1.5f, -1.5f};      // 0Vの位置[div]
  int8_t ti = 10;                    // T/divの番号
  float hpos = 0;                    // [div]
  uint8_t view = V_YT, rollAuto = 1;
  uint8_t trigCh = 0, slope = 0, trigMode = TRIG_AUTO;
  float level = 0;                   // [V] (入力端での電圧)
  uint8_t hold = 0;                  // ホールドオフの番号
  uint8_t meas = 1, mpage = 0, mch = 0;
  uint8_t cmode = 0, csrc = 0;       // カーソル 0=なし 1=時間 2=電圧
  float ct[2] = {-2, 2}, cv[2] = {1, -1};  // [div]
  uint8_t acq = ACQ_PEAK, avg = 0, sinc = 1, grid = 1, thick = 1;
  uint8_t bright = 70, calOut = 1;
  uint8_t dmm = 0, dmode = 0, drange = 0;
  // 校正
  uint8_t swapCh = 0, edgeNeg = 0;
  float zero[2][2][4];               // [CH][減衰][利得] 0Vのコード
  float gain[2][2];                  // [CH][減衰] 倍率の補正
  Settings() {
    for (auto& a : zero) for (auto& b : a) for (float& z : b) z = 511.5f;
    for (auto& a : gain) for (float& g : a) g = 1;
  }
};

class App {
 public:
  void begin(lgfx::LovyanGFX* lcd, Acq* acq, HwIf* hw, void* (*alloc)(size_t));
  void tick(uint32_t ms, const Touch& t);
  Settings s;
  Id focus = I_TDIV;
  Tab tab = T_CH1;
  bool run = true;
  struct Prof { uint32_t calc = 0, plot = 0, other = 0, draws = 0, dmm = 0, dmms = 0, sync = 0, syncs = 0, blit = 0; } prof;  // 処理時間[us]の合計
  const char* status(char* b, size_t n);             // ログ用: 今の設定と状態
  void redrawChrome() { for (auto& h : hash_) h = 0; redraw_ = true; }
  void redrawAll() { plotKey_ = 0; redraw_ = true; }
  void press(Id id);
  void adjust(Id id, int d);

 private:
  struct Item { Id id; const char* name; char val[24]; bool knob, on; };
  int items(Item* it);
  void apply(bool analog);
  int gainFor(int ch);
  float vdiv(int ch) const;
  float tdiv() const;
  void clampV(int ch);
  float scaleOf(int ch) const { return s.probe[ch] ? 10.f : 1.f; }
  void setLevel(float v);
  void toast(const char* t, uint32_t ms = 2500);
  void touch(const Touch& t);
  Id hit(int x, int y, int& dir);
  void frame(const Frame& f);
  void drawPlot();
  void column(int x, uint16_t* b);
  uint32_t overlay();
  void drawChrome();
  void drawStrip();
  void drawDmm();
  int dmmPos_ = 0; bool dmmMore_ = true;             // DMM画面を1周に1区画ずつ描くための位置
  bool region(int slot, int x, int y, int w, int h, uint32_t hash, const std::function<void(M5Canvas&)>& fn, bool force = false);
  void job(const DmmOut& o);
  void startJob(int j);
  void jobCfg(int g1, int g2, uint8_t mask, bool rawCode, bool swap);
  void dirty(bool analog = false) { needApply_ = true; needAnalog_ |= analog; lastChange_ = now_; needSave_ = true; }

  lgfx::LovyanGFX* d_ = nullptr;
  Acq* acq_ = nullptr;
  HwIf* hw_ = nullptr;
  uint32_t now_ = 0, lastChange_ = 0, toastEnd_ = 0, lastFrame_ = 0, lvlShow_ = 0, frames_ = 0;
  char toast_[96] = "";
  bool needApply_ = true, needAnalog_ = true, needSave_ = false, single_ = false, roll_ = false;
  bool div20_[2] = {true, true};
  int gain_[2] = {0, 0}, hwG_[2] = {-1, -1};
  uint8_t hwMask_ = 0;
  const Frame* f_ = nullptr;
  bool newFrame_ = false, redraw_ = true;
  float *lo_[2], *hi_[2], *av_[2], *db_[2], *work_;
  int avN_ = 0, fftN_[2] = {0, 0};
  uint32_t avKey_ = 0;
  uint8_t* xy_ = nullptr;
  uint32_t plotKey_ = 0, lastMeas_ = 0;
  int16_t pl_[2][PLOT_W], ph_[2][PLOT_W];          // 前回描いた線の範囲
  int ovY_ = -1, ovX_ = -99, ovC_[2] = {-1, -1};     // レベル線・トリガ位置・カーソルの画素位置
  uint32_t hash_[24] = {0};
  Meas m_[2];
  int16_t cl_[2][PLOT_W], ch_[2][PLOT_W];
  // タッチ
  bool down_ = false; int px_ = 0, py_ = 0, grab_ = 0, repDir_ = 0; Id repId_ = I_NONE; uint32_t repAt_ = 0;
  float gx_ = 0, gy_ = 0, pinX_ = 0, pinY_ = 0;
  int acqKeep_ = -1;                                 // 自動でSAMPLEにしたときの元の方式(保存用)
  uint32_t ovSeen_ = 0, ovAt_ = 0, lastEnc_ = 0, defAt_ = 0;
  // DMMと自動処理
  int job_ = 0, step_ = 0, jcnt_ = 0;
  float jv_[8] = {0}, jz_[2][4];
  DmmOut dm_; bool dmOk_ = false, hold_ = false, rel_ = false;
  float relV_[2] = {0, 0}, dMin_[2], dMax_[2];
  int dg_[2] = {0, 0};
  float hist_[2][240]; int histN_ = 0;
};

const char* eng(char* b, float v, const char* unit, int digits = 4, bool sign = false);
