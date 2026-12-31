// M5Tab5DSO: M5Stack Tab5 + 拡張ボード(rev 0.6) による2ch簡易DSO/DMM
#include <M5Unified.h>
#include <esp_heap_caps.h>
#include "hw_tab5.h"

static Acq acq;
static App app;
static Tab5Hw hw;

void setup() {
  auto cfg = M5.config();
  cfg.serial_baudrate = 115200;
  cfg.internal_mic = false;
  cfg.internal_spk = false;
  cfg.internal_imu = false;
  cfg.output_power = false;               // +5Vは初期化の順に合わせて hw.begin() で入れる
  M5.begin(cfg);
  M5.Display.setRotation(SCREEN_ROTATION);
  hw.initBlit();
  M5.Display.fillScreen(M5.Display.color565(16, 18, 24));
  bool board = hw.begin(&acq);
  Serial.printf("M5Tab5DSO: %s  CPU %luMHz  chip rev %d\n", board ? "拡張ボードを検出" : "拡張ボードなし (デモ動作)", (unsigned long)getCpuFrequencyMhz(), (int)ESP.getChipRevision());
  app.begin(&M5.Display, &acq, &hw, [](size_t n) -> void* { return heap_caps_calloc(1, n, n <= 8192 ? MALLOC_CAP_INTERNAL : MALLOC_CAP_SPIRAM); });
}

void loop() {
  static uint32_t rep = 0, loops = 0;
  M5.update();
  Touch t;
  int n = M5.Touch.getCount();
  for (int i = 0; i < n && t.n < 2; i++) {
    auto d = M5.Touch.getDetail(i);
    if (d.isPressed()) { t.x[t.n] = d.x; t.y[t.n] = d.y; t.n++; }
  }
  app.tick(millis(), t);
  loops++;
  if (millis() - rep > 5000) {            // 動作状況 (USBシリアル)
    auto& p = app.prof;
    float n = p.draws ? p.draws : 1;
    char st[64];
    Serial.printf("[%s] loop %.1f/s  draw %.1f/s (calc %.1f plot %.1f ms)  other %.1f ms  dmm %.1f/s %.1f ms  blit %.1f ms/s  sync %.1f ms  frames %lu  overrun %lu  acq load %.0f%%  heap %u%s\n",
                  app.status(st, sizeof st), loops * 1000.f / (millis() - rep), p.draws * 1000.f / (millis() - rep), p.calc / n / 1000, p.plot / n / 1000, p.other / 1000.f / loops,
                  p.dmms * 1000.f / (millis() - rep), p.dmm / 1000.f / (p.dmms ? p.dmms : 1), p.blit / 1.f / (millis() - rep), p.sync / 1000.f / (p.syncs ? p.syncs : 1),
                  (unsigned long)acq.stat.frames, (unsigned long)acq.stat.overrun, acq.stat.load * 100, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                  hw.fast() ? "" : "  (slow blit)");
    p = {};
    rep = millis();
    loops = 0;
  }
  delay(1);
}
