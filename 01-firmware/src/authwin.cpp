#include "authwin.h"
#include "hid_phone.h"
#include "logbuf.h"
#include <Arduino.h>

/* ── 硬件假设（改板子只动这几行）──────────────────────────────────
   DevKitC-1 的板载 WS2812 在 GPIO48（v1.1）或 GPIO38（v1.0），两个脚同时
   输出同一帧：有灯的那块亮，没灯的脚只是空转，不影响蓝牙和任何外设。
   如果你的板子是「两颗普通 LED」（一红一绿各一个脚），
   把 AUTH_LED_KIND 改成 1，再把下面两个脚号填对。
   两种都不会影响蓝牙，写错脚最多是灯不亮。 */
/* ★ 3.53-c3e：C3 SuperMini 板上的灯是「单颗普通 LED，接 GPIO8，低电平点亮」
   （3V3 → 电阻 → LED → GPIO8，灌电流），不是 WS2812。以前用 neopixelWrite
   往 GPIO8 打 WS2812 的单总线脉冲，普通 LED 只会偶尔闪一下、颜色语义全乱。
   这里单列一个 C3 分支：只用 digitalWrite，把 S3 三色灯的语义映射成单色灯：
     成功(绿常亮) = 亮 220ms     拒了(红闪) = 90ms 快闪
     配网窗(红绿交替) = 260ms 闪（最后 5 秒 120ms 快闪）     关灯 = 灭
   低电平点亮；如果你的板子是高电平点亮，把 AUTH_LED_C3_ON_LEVEL 改成 HIGH。 */
#define AUTH_LED_C3_GPIO     8
#define AUTH_LED_C3_ON_LEVEL LOW

#define AUTH_LED_KIND 0        // 0 = 单颗 WS2812(RGB)   1 = 红/绿两颗普通 LED
#define AUTH_LED_R_PIN 4
#define AUTH_LED_G_PIN 5
static const uint8_t kWsPins[] = {
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  8,
#else
  48, 38,
#endif
};

#if defined(CONFIG_IDF_TARGET_ESP32C3)
#define BOOT_PIN 9             // C3（含 SuperMini）：BOOT 是 GPIO9，不是 GPIO0
#else
#define BOOT_PIN 0             // 开发板丝印 BOOT，按下接地
#endif
#define AUTH_WIN_MS 60000UL    // 按一下 = 认证窗口 60 秒

static uint8_t s_r = 255, s_g = 255, s_b = 255;   // 故意不等于初始态，逼第一次刷
#if AUTH_LED_KIND != 0
static bool s_rr = false, s_gg = false;            // 两灯板才用（单颗 WS2812 用不到）
#endif
static bool s_off = true;

#if defined(CONFIG_IDF_TARGET_ESP32C3)
static int8_t s_c3On = -1;      // C3 单色灯当前状态（-1 = 还没写过，逼第一拍落电平）
#endif

static void ledWrite(uint8_t r, uint8_t g, uint8_t b) {
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  /* C3：单颗普通 LED，不管红/绿，只要亮度非零就点亮 */
  bool on = (r | g | b) != 0;
  if (s_c3On == (int8_t)on) return;
  s_c3On = (int8_t)on;
  digitalWrite(AUTH_LED_C3_GPIO, on ? AUTH_LED_C3_ON_LEVEL : (AUTH_LED_C3_ON_LEVEL == LOW ? HIGH : LOW));
  return;
#elif AUTH_LED_KIND == 0
  if (s_off == (r == 0 && g == 0 && b == 0) && r == s_r && g == s_g && b == s_b) return;
  for (uint8_t i = 0; i < sizeof(kWsPins); i++) neopixelWrite(kWsPins[i], r, g, b);
  s_off = (r == 0 && g == 0 && b == 0);
#else
  bool rr = r > 0, gg = g > 0;
  if (rr == s_rr && gg == s_gg && !s_off) return;
  digitalWrite(AUTH_LED_R_PIN, rr ? HIGH : LOW);
  digitalWrite(AUTH_LED_G_PIN, gg ? HIGH : LOW);
  s_rr = rr;
  s_gg = gg;
  s_off = false;
#endif
  s_r = r;
  s_g = g;
  s_b = b;
}

void authWinBegin() {
  pinMode(BOOT_PIN, INPUT_PULLUP);
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  pinMode(AUTH_LED_C3_GPIO, OUTPUT);
  digitalWrite(AUTH_LED_C3_GPIO, AUTH_LED_C3_ON_LEVEL == LOW ? HIGH : LOW);   // 先灭
  s_c3On = 0;
#endif
#if AUTH_LED_KIND == 1
  pinMode(AUTH_LED_R_PIN, OUTPUT);
  pinMode(AUTH_LED_G_PIN, OUTPUT);
#endif
  ledWrite(0, 0, 0);
}

bool authWinOpen() { return hidPairWindowActive(); }
uint32_t authWinLeftMs() { return hidPairWindowLeftMs(); }

/* 一闪即过的反馈：绿 = 认了，红 = 拒了。用截止时刻表示，不排队。 */
static uint32_t s_denyUntil = 0;
static uint32_t s_okUntil = 0;
void authLedOkay() { s_okUntil = millis() + 220; }
void authLedDeny() { s_denyUntil = millis() + 700; }

/* BOOT 键：40ms 消抖，只在「按下的那一刻」动一次。
   开机前 2 秒不采 —— 上电瞬间手还搭在键上，别一上电就把窗口开出来。 */
static void bootTick() {
  static uint32_t t = 0;
  static bool raw = false, stable = false;
  static uint32_t chgMs = 0;
  uint32_t now = millis();
  if (now - t < 10) return;
  t = now;

  bool r = (digitalRead(BOOT_PIN) == LOW);
  if (r != raw) {
    raw = r;
    chgMs = now;
  }
  if (raw != stable && now - chgMs >= 40) {
    stable = raw;
    if (stable && now > 2000) {
      if (authWinOpen()) {
        hidClosePairWindow();
        logAdd("auth win off (key)");
        ledWrite(0, 0, 0);
      } else {
        hidOpenPairWindow(AUTH_WIN_MS);
        logf("auth win %lus (key)", (unsigned long)(AUTH_WIN_MS / 1000));
      }
    }
  }
}

void authWinTick() {
  bootTick();

  static uint32_t t = 0;
  uint32_t now = millis();
  if (now - t < 40) return;
  t = now;

  /* 亮度和闪速都压得很低：这东西在车里，晚上不能晃眼。 */
  const uint8_t R = 48, G = 40;

  if ((int32_t)(now - s_denyUntil) < 0) {
    ledWrite(((now / 90) & 1) ? 0 : R, 0, 0);
    return;
  }
  if ((int32_t)(now - s_okUntil) < 0) {
    ledWrite(0, G, 0);
    return;
  }

  if (authWinOpen()) {
    uint32_t left = authWinLeftMs();
    uint32_t per = left < 5000 ? 120 : 260;     // 最后 5 秒加速，提醒要关窗了
    ledWrite(((now / per) & 1) ? 0 : R, ((now / per) & 1) ? G : 0, 0);
    return;
  }
  ledWrite(0, 0, 0);
}
