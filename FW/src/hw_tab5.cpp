#include "hw_tab5.h"
#include <M5Unified.h>
#include <Preferences.h>
#include <lgfx/v1/panel/Panel_FrameBufferBase.hpp>
#include <driver/parlio_rx.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <esp_cache.h>
#include <atomic>
#include <algorithm>
#include "sim.h"

static const char* TAG = "M5Tab5DSO";
static const uint32_t BLOCK_BYTES = BLOCK_WORDS * 2, RING_BYTES = RING_WORDS * 2;

// ---- 取り込み: PARLIO RX -> 内部RAMのリング (止めずに書き続ける) ----
static parlio_rx_unit_handle_t s_rx;
static parlio_rx_delimiter_handle_t s_deli[2];       // 0:立上り 1:立下り
static TaskHandle_t s_acqTask, s_ioTask;
static SemaphoreHandle_t s_dmaMtx;
static DRAM_ATTR volatile uint32_t s_blocks;         // 始動してからのブロック数
static DRAM_ATTR uint8_t* s_ring;
static std::atomic<bool> s_running{false};
static std::atomic<uint32_t> s_epoch{0};             // DMAを再始動するたびに増える
static uint64_t s_base;                              // 始動時点の語数 (リングの倍数)
static int64_t s_t0;

static bool IRAM_ATTR onPartial(parlio_rx_unit_handle_t, const parlio_rx_event_data_t*, void*) {
  s_blocks = s_blocks + 1;
  BaseType_t w = pdFALSE;
  vTaskNotifyGiveFromISR(s_acqTask, &w);
  return w == pdTRUE;
}

bool Tab5Hw::startDma() {                            // s_dmaMtxを取って呼ぶ
  if (!s_rx) {
    parlio_rx_unit_config_t c = {};
    c.trans_queue_depth = 4;
    c.max_recv_size = RING_BYTES;
    c.data_width = 16;
    c.clk_src = PARLIO_CLK_SRC_DEFAULT;
    c.exp_clk_freq_hz = FS_HZ;
    c.clk_in_gpio_num = GPIO_NUM_NC;
    c.clk_out_gpio_num = (gpio_num_t)PIN_CLK;
    c.valid_gpio_num = GPIO_NUM_NC;
    for (auto& g : c.data_gpio_nums) g = GPIO_NUM_NC;
    for (int i = 0; i < 10; i++) c.data_gpio_nums[DATA_SHIFT + i] = (gpio_num_t)PIN_D[i];
    c.data_gpio_nums[1] = (gpio_num_t)PIN_CHID;
    c.data_gpio_nums[0] = (gpio_num_t)PIN_OVR;
    esp_err_t e = parlio_new_rx_unit(&c, &s_rx);
    if (e != ESP_OK) { ESP_LOGE(TAG, "parlio_new_rx_unit: %s", esp_err_to_name(e)); s_rx = nullptr; return false; }
    for (int k = 0; k < 2; k++) {
      parlio_rx_soft_delimiter_config_t d = {};
      d.sample_edge = k ? PARLIO_SAMPLE_EDGE_NEG : PARLIO_SAMPLE_EDGE_POS;
      d.bit_pack_order = PARLIO_BIT_PACK_ORDER_LSB;
      d.eof_data_len = BLOCK_BYTES;                  // ブロック境界と一致させる
      ESP_ERROR_CHECK(parlio_new_rx_soft_delimiter(&d, &s_deli[k]));
    }
    parlio_rx_event_callbacks_t cb = {};
    cb.on_partial_receive = onPartial;
    ESP_ERROR_CHECK(parlio_rx_unit_register_event_callbacks(s_rx, &cb, nullptr));
  }
  // CPU側のキャッシュに残った書きかけを片付けてからDMAに渡す
  esp_cache_msync(s_ring, RING_BYTES, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE);
  s_blocks = 0;
  esp_err_t e = parlio_rx_unit_enable(s_rx, true);
  parlio_receive_config_t r = {};
  r.delimiter = s_deli[neg_];
  r.flags.partial_rx_en = true;
  if (e == ESP_OK) e = parlio_rx_unit_receive(s_rx, s_ring, RING_BYTES, &r);
  if (e == ESP_OK) e = parlio_rx_soft_delimiter_start_stop(s_rx, s_deli[neg_], true);
  if (e != ESP_OK) { ESP_LOGE(TAG, "取り込みを開始できません: %s", esp_err_to_name(e)); return false; }
  s_t0 = esp_timer_get_time();
  s_running = true;
  s_epoch++;
  return true;
}

void Tab5Hw::stopDma() {
  if (!s_running) return;
  s_running = false;
  parlio_rx_soft_delimiter_start_stop(s_rx, s_deli[neg_], false);
  parlio_rx_unit_disable(s_rx);
}

void Tab5Hw::acqTask(void* arg) {
  auto h = (Tab5Hw*)arg;
  uint32_t ep = 0, last = 0;
  uint64_t wp = 0;
  int64_t simWords = 0, busy = 0, rep = esp_timer_get_time(), simT = rep;
  while (true) {
    if (h->demo_) {                                  // 模擬信号: 時間の経過だけを進める
      vTaskDelay(1);
      int64_t t = esp_timer_get_time();
      const int64_t step = std::min<int64_t>((t - simT) * (FS_HZ / 1000000), 40000) & ~1ll;
      wp += step; simWords += step;
      simT = t;
      h->acq_->process(wp);                          // 処理量は実際の取り込みと同じ
      int64_t e = esp_timer_get_time();
      busy += e - t;
      if (e - rep > 1000000) {                       // 進めた語数の取り込みにかかる時間との比。100%を超えたら実機では間に合わない
        h->acq_->stat.load = (float)busy * (FS_HZ / 1000000) / std::max<int64_t>(1, simWords);
        busy = simWords = 0; rep = e;
      }
      continue;
    }
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
    if (xSemaphoreTake(s_dmaMtx, 0) != pdTRUE) continue;
    int64_t t = esp_timer_get_time();
    if (s_running) {
      if (s_epoch != ep) {
        ep = s_epoch; last = 0;
        wp = (wp + RING_WORDS - 1) / RING_WORDS * RING_WORDS;
        s_base = wp;
        h->acq_->resync(wp);
      }
      uint32_t b = s_blocks;
      wp += (uint64_t)(b - last) * BLOCK_WORDS;
      last = b;
      h->acq_->process(wp);
      // 割り込みを取りこぼすと位置がずれるので、経過時間と照らし合わせる
      int64_t expect = (t - s_t0) * (FS_HZ / 1000000) / BLOCK_WORDS;
      if (expect - (int64_t)b > 6) {
        ESP_LOGW(TAG, "DMAの位置がずれたため再始動 (%lld / %lu)", expect, (unsigned long)b);
        h->stopDma();
        h->startDma();
      }
    }
    xSemaphoreGive(s_dmaMtx);
    int64_t e = esp_timer_get_time();
    busy += e - t;
    if (e - rep > 1000000) { h->acq_->stat.load = (float)busy / (e - rep); busy = 0; rep = e; }
  }
}

// ---- PCA9555とエンコーダ (内部I2C。M5GFX側の排他で画面タッチと共用) ----
static std::atomic<int> s_click{0};
static std::atomic<uint8_t> s_in0{0xBF};
static bool pcaW(uint8_t reg, uint8_t v) { return M5.In_I2C.writeRegister8(PCA_ADDR, reg, v, 400000); }

static void IRAM_ATTR onInt() {
  BaseType_t w = pdFALSE;
  if (s_ioTask) vTaskNotifyGiveFromISR(s_ioTask, &w);
  portYIELD_FROM_ISR(w);
}

void Tab5Hw::readInputs() {
  static int prev = -1, acc = 0;
  uint8_t v;
  if (!M5.In_I2C.readRegister(PCA_ADDR, 0x00, &v, 1, 400000)) return;
  s_in0 = v;
  int ab = v & 3;
  static const int8_t Q[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};
  if (prev >= 0) acc += Q[prev << 2 | ab];
  prev = ab;
  if (ab == 0 || ab == 3) {                          // クリックの位置 (24クリック/12パルス)
    if (abs(acc) >= 2) s_click += (acc > 0 ? 1 : -1) * ENC_DIR;
    acc = 0;
  }
}

void Tab5Hw::ioTask(void* arg) {
  auto h = (Tab5Hw*)arg;
  while (true) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
    int n = 0;
    do h->readInputs(); while (digitalRead(PIN_INT) == LOW && ++n < 20);
  }
}

void Tab5Hw::setAnalog(int g1, int g2, uint8_t mask) {
  if (demo_) return;
  uint8_t v = 0x40;                                  // ANA_EN=1
  if (mask != 1) v |= 0x01;                          // CH1_LOCK_N: CH1だけのとき0
  if (mask != 2) v |= 0x02;
  v |= (g1 & 3) << 2 | (g2 & 3) << 4;
  if (!pcaW(0x03, v)) ESP_LOGW(TAG, "PCA9555に書けません");
}

bool Tab5Hw::div20(int ch) {
  if (demo_) return ch == 1;
  return !(s_in0 >> (6 + ch) & 1);
}
int Tab5Hw::encoder() { return s_click.exchange(0); }

void Tab5Hw::setCal(bool on) {
  if (demo_) return;
  static bool att = false;
  if (!att) att = ledcAttach(PIN_CAL, 1000, 10);
  ledcWrite(PIN_CAL, on ? 512 : 0);
}

void Tab5Hw::setEdge(bool neg) {
  if (demo_) return;
  xSemaphoreTake(s_dmaMtx, portMAX_DELAY);
  if (!s_running || neg != neg_) { stopDma(); neg_ = neg; startDma(); }
  xSemaphoreGive(s_dmaMtx);
}

// ---- 波形の描画: 画面メモリへ直接書く ----
void Tab5Hw::initBlit() {
  auto p = static_cast<lgfx::Panel_FrameBufferBase*>(M5.Display.getPanel());
  auto buf = (uint16_t*)p->getBuffer();
  if (!buf || (M5.Display.getColorDepth() & lgfx::color_depth_t::bit_mask) != 16) { ESP_LOGW(TAG, "画面メモリを直接使えません"); return; }
  const int N = M5.Display.width() * M5.Display.height();
  static const uint16_t K = 0xA5C3;                  // 目印の色
  auto find = [&](int x, int y) {                    // 目印を1点描いて、メモリ上の位置を探す
    M5.Display.fillScreen(0u);
    M5.Display.drawPixel(x, y, K);
    int at = -1, n = 0;
    for (int i = 0; i < N; i++) if (buf[i] == K || buf[i] == __builtin_bswap16(K)) { at = i; n++; swap_ = buf[i] != K; }
    return n == 1 ? at : -1;
  };
  int o = find(0, 0), a = find(1, 0), b = find(0, 1);
  M5.Display.fillScreen(0u);
  if (o < 0 || a < 0 || b < 0) { ESP_LOGW(TAG, "画面メモリの並びが不明です"); return; }
  fb_ = buf + o; dx_ = a - o; dy_ = b - o;
}

bool Tab5Hw::blitColumn(int x, int y, int n, const uint16_t* b) {
  if (!fb_) return false;
  uint16_t* d = fb_ + x * dx_ + y * dy_;
  if (swap_) for (const int s = dy_; n > 0; n--, d += s) *d = __builtin_bswap16(*b++);
  else if (dy_ == 1) memcpy(d, b, n * 2);
  else for (const int s = dy_; n > 0; n--, d += s) *d = *b++;
  return true;
}
// 16bitのスプライト(上位バイトが先)を縦横を入れ替えながら写す。
// 画面メモリ(PSRAM)への書き込みは遅いので、縦16画素ごとに前回との違いを調べ、同じなら書かない
bool Tab5Hw::blitSprite(int x, int y, int w, int h, const uint16_t* src) {
  if (!fb_) return false;
  const int W = M5.Display.width();
  if (!seg_) {
    seg_ = (uint32_t*)heap_caps_calloc(W * (M5.Display.height() / 16 + 1), 4, MALLOC_CAP_SPIRAM);
    if (!seg_) return false;
  }
  int x0 = 9999, x1 = -1;
  for (int y0 = 0, n; y0 < h; y0 += n) {
    const int ya = y + y0;
    n = std::min(16 - ya % 16, h - y0);
    const bool whole = n == 16;
    uint32_t* sg = seg_ + (ya / 16) * W + x;
    const uint16_t* row = src + y0 * w;
    for (int i = 0; i < w; i++) {
      uint16_t c[16];
      uint32_t hv = 2166136261u;
      const uint16_t* s = row + i;
      for (int k = 0; k < n; k++, s += w) { c[k] = *s; hv = (hv ^ *s) * 16777619u; }
      hv |= 1;
      if (whole && sg[i] == hv) continue;
      sg[i] = whole ? hv : 0;                        // 一部だけのときは比べられないので毎回書く
      uint16_t* d = fb_ + (x + i) * dx_ + ya * dy_;
      if (swap_) for (int k = 0; k < n; k++, d += dy_) *d = c[k];
      else for (int k = 0; k < n; k++, d += dy_) *d = __builtin_bswap16(c[k]);
      if (i < x0) x0 = i;
      if (i > x1) x1 = i;
    }
  }
  if (x1 >= 0) blitDone(x + x0, y, x1 - x0 + 1, h);
  return true;
}
void Tab5Hw::blitInvalidate() { if (seg_) memset(seg_, 0, M5.Display.width() * (M5.Display.height() / 16 + 1) * 4); }

// キャッシュから画面メモリへの書き戻しは範囲が広く時間がかかるので、1周に1回にまとめる
void Tab5Hw::blitDone(int x, int, int w, int) { fx0_ = std::min(fx0_, x); fx1_ = std::max(fx1_, x + w - 1); }
bool Tab5Hw::flush() {
  if (!fb_ || fx1_ < fx0_) return false;
  M5.Display.display(fx0_, 0, fx1_ - fx0_ + 1, M5.Display.height());
  fx0_ = 9999; fx1_ = -1;
  return true;
}
uint32_t Tab5Hw::micros() { return (uint32_t)esp_timer_get_time(); }

void Tab5Hw::setBright(int pct) { M5.Display.setBrightness(pct * 255 / 100); }

bool Tab5Hw::load(void* p, size_t n) {
  Preferences pr;
  if (!pr.begin("dso", true)) return false;
  bool ok = pr.getBytesLength("set") == n && pr.getBytes("set", p, n) == n;
  pr.end();
  return ok;
}

void Tab5Hw::save(const void* p, size_t n) {         // フラッシュ書き込み中は割り込みが止まるので、取り込みも止める
  bool dma = !demo_;
  if (dma) { xSemaphoreTake(s_dmaMtx, portMAX_DELAY); stopDma(); }
  Preferences pr;
  if (pr.begin("dso", false)) { pr.putBytes("set", p, n); pr.end(); }
  if (dma) { startDma(); xSemaphoreGive(s_dmaMtx); }
}

void Tab5Hw::acqChanged(const AcqCfg& c) {
  if (!demo_) return;
  static AcqCfg o; static bool first = true;
  if (!first && o.chMask == c.chMask && !memcmp(o.sc, c.sc, sizeof c.sc)) return;
  first = false; o = c;
  simFill(ring, c);
}

bool Tab5Hw::begin(Acq* acq) {
  acq_ = acq;
  s_dmaMtx = xSemaphoreCreateMutex();
  ring = (uint16_t*)heap_caps_aligned_calloc(128, 1, RING_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
  s_ring = (uint8_t*)ring;
  if (!ring) { ESP_LOGE(TAG, "内部RAMが足りません"); return false; }
  M5.Power.setExtOutput(true, m5::ext_PA);           // M5-Busの+5V
  delay(100);
  demo_ = !M5.In_I2C.scanID(PCA_ADDR);
  if (!demo_) {
    pcaW(0x03, 0x43);                                // 先に出力値、次に向き
    pcaW(0x06, 0xFF);
    pcaW(0x07, 0x80);
    delay(50);                                       // アナログ電源の立ち上がり
    pinMode(PIN_INT, INPUT_PULLUP);
    readInputs();
    xTaskCreatePinnedToCore(ioTask, "io", 4096, this, 6, &s_ioTask, 1);
    attachInterrupt(PIN_INT, onInt, FALLING);
  }
  acq_->begin(ring, [](size_t n) -> void* { return heap_caps_calloc(1, n, MALLOC_CAP_SPIRAM); },
              [](size_t n) -> void* { return heap_caps_calloc(1, n, MALLOC_CAP_INTERNAL); });
  xTaskCreatePinnedToCore(acqTask, "acq", 8192, this, 10, &s_acqTask, 0);
  return !demo_;
}
