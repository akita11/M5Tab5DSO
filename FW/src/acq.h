// 取り込みエンジン: DMAリングを読み、間引き・トリガ検出・DMM集計を行う(ハードウエア非依存)
#pragma once
#include <stddef.h>
#include <atomic>
#include <mutex>
#include "config.h"

enum AcqMode : uint8_t { ACQ_SAMPLE, ACQ_PEAK, ACQ_HIRES };
enum TrigSlope : uint8_t { SLOPE_RISE, SLOPE_FALL, SLOPE_BOTH };
enum TrigMode : uint8_t { TRIG_AUTO, TRIG_NORMAL };

struct Scale { float lsb = 1, zero = 511.5f; };  // V = (code - zero) * lsb

struct AcqCfg {
  bool run = true, single = false, dmm = false, roll = false;
  uint8_t chMask = 3;           // 取り込むCH
  bool swapCh = false;          // CHIDの極性
  float tdiv = 1e-3f;           // [s/div]
  float hpos = 0;               // 画面中央の時刻(トリガ基準)[s]
  AcqMode mode = ACQ_SAMPLE;
  uint8_t trigCh = 0;
  TrigSlope slope = SLOPE_RISE;
  TrigMode trigMode = TRIG_AUTO;
  float level = 0, hyst = 0;    // [V]
  float holdoff = 0;            // [s]
  Scale sc[2];
  uint32_t settleWords = 0;     // 切替直後に捨てる語数
  uint32_t dmmWords = FS_HZ / 10;
};

struct Pt { int16_t mn, mx; };            // コードx16。電圧が高いほど大きい
static const int MAX_PTS = 20200;
static const uint32_t RAW_LIMIT = 20000;  // 画面全体がこの語数以下なら間引かない(100us/divまで)
static const int DEC_TARGET = 2500;       // 間引き時の1画面の点数の目安

struct Frame {
  Pt* p[2] = {nullptr, nullptr};
  int n = 0;
  uint8_t chMask = 0;
  float dt = 0;                 // 点の間隔[s]
  float t0[2] = {0, 0};         // 先頭点の時刻(トリガ基準)[s]
  Scale sc[2];
  bool triggered = false, roll = false, ovr = false;
  uint32_t seq = 0, gen = 0;
  float tdiv = 0;
};

struct DmmOut {
  uint32_t seq = 0, gen = 0;
  struct Ch { float dc = 0, acrms = 0, mn = 0, mx = 0, freq = 0; bool clip = false, valid = false; } ch[2];
};

struct AcqStat { uint32_t overrun = 0, frames = 0; float load = 0; bool armed = false; };

class Acq {
 public:
  // ring: RING_WORDS語, alloc: 大きな作業領域の確保関数
  // allocFast: 書き込みの多い履歴用(内部RAM)。確保できなければallocを使う
  void begin(const uint16_t* ring, void* (*alloc)(size_t), void* (*allocFast)(size_t) = nullptr);
  void setCfg(const AcqCfg& c);
  uint32_t gen() const { return genReq_.load(); }
  void process(uint64_t wp);                       // wp: これまでに書かれた語数
  void resync(uint64_t wp) { gen_ = 0; genReq_.fetch_add(genReq_.load() == 0); process(wp); }  // DMAを再始動したとき
  const Frame* takeFrame();                        // 新しい波形があれば返す(次のtakeFrameまで有効)
  bool takeDmm(DmmOut& out);
  AcqStat stat;

 private:
  static const uint32_t HN = 16384;                // 間引き点の履歴(2の冪)
  void restart(uint64_t wp);
  void procRaw(uint64_t wp);
  void procDec(uint64_t wp);
  void procDmm(uint64_t wp);
  template <int ST> void decim(int ch, const uint16_t* p, uint32_t n);
  void decimate(int ch, const uint16_t* p, uint32_t n);
  void emit(uint64_t trig, float frac, bool triggered);
  void publish(int idx);
  int freeFrame();
  bool pending() { return ready_.load() >= 0; }

  const uint16_t* ring_ = nullptr;
  std::mutex mtx_;
  AcqCfg req_, c_;
  std::atomic<uint32_t> genReq_{0};
  uint32_t gen_ = 0;
  Frame fr_[3];
  std::atomic<int> ready_{-1};
  int held_ = -1;
  uint32_t seq_ = 0;
  // 共通の状態
  uint64_t rp_ = 0, base_ = 0, sp_ = 0, trig_ = 0, waitFrom_ = 0;
  bool haveTrig_ = false, trigReal_ = false, armR_ = false, armF_ = false, done_ = false, ovr_ = false;
  float frac_ = 0;
  int nch_ = 1, par_ = 0;
  bool raw_ = false;
  uint32_t dec_ = 1, pre_ = 0, post_ = 0, total_ = 0, autoN_ = 0, hold_ = 0, rollN_ = 0;
  int lv_ = 0, hy_ = 0;                            // トリガ(コードx16)
  // 間引き
  Pt* h_[2] = {nullptr, nullptr};
  uint64_t hc_[2] = {0, 0};
  struct Dec { uint32_t cnt; uint64_t sum; uint32_t mn, mx; } d_[2];
  // DMM
  struct DAcc { uint64_t n, sq, sum; int mn, mx; bool hi; uint32_t cross; uint64_t first, last; } a_[2];
  int mid_[2] = {512, 512}, dhy_[2] = {8, 8};
  uint64_t dStart_ = 0;
  DmmOut dm_;
  bool dmNew_ = false;
};
