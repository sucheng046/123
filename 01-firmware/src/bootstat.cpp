/* ★★★ v2.90：开机统计（见 bootstat.h 的设计说明） */
#include "bootstat.h"
#include <Preferences.h>
#include <esp_system.h>
#include <esp_attr.h>

#include "logbuf.h"

/* NVS 命名空间刻意与 cfg 的 "carkey" 分开：
   ① 配置区被「一键配置」整份重写时不连坐；
   ② 将来改配置键名/清配置，不会顺手把这台设备的运行履历抹掉。 */
static const char* BS_NS = "ckstat";

/* RTC 慢内存：panic / WDT / 软复位不清，只掉电才丢。 */
RTC_NOINIT_ATTR static uint32_t g_bsUpSec;     // 上一次开机活了多少秒
RTC_NOINIT_ATTR static uint32_t g_bsUpMagic;   // 与下面常量配对，防止上电随机值
#define BS_UP_MAGIC 0x434B5550u                // 'CKUP'

/* 本次开机的累计值（从 NVS 读出来 + 本次 +1） */
static uint32_t g_total = 0, g_pwr = 0, g_brown = 0;
static uint32_t g_pan = 0, g_wdt = 0, g_sw = 0, g_oth = 0;
static uint8_t  g_reason = 0xFF;   // esp_reset_reason_t 原值
static uint32_t g_lastUp = 0;      // 上一次运行秒数（0 = 未知/掉电）

static uint32_t g_tickMs = 0;

static uint32_t rd(Preferences& p, const char* k) { return p.getUInt(k, 0); }

void bootStatBegin() {
  esp_reset_reason_t r = esp_reset_reason();
  g_reason = (uint8_t)r;

  Preferences p;
  if (!p.begin(BS_NS, false)) {
    logAdd("BOOT stat: NVS open fail");
    return;
  }
  g_total = rd(p, "t");
  g_pwr   = rd(p, "pwr");
  g_brown = rd(p, "brn");
  g_pan   = rd(p, "pan");
  g_wdt   = rd(p, "wdt");
  g_sw    = rd(p, "sw");
  g_oth   = rd(p, "oth");

  /* 上一次运行时长：RTC 有效就用它（panic/WDT/软复位都保得住），
     掉电后 magic 丢了就是 0，界面显示「未知」。 */
  if (g_bsUpMagic == BS_UP_MAGIC) g_lastUp = g_bsUpSec;
  g_bsUpMagic = BS_UP_MAGIC;
  g_bsUpSec = 0;

  g_total++;
  switch (r) {
    case ESP_RST_POWERON:
    case ESP_RST_BROWNOUT:  /* 掉电/欠压：分开计，但都算「断电」 */
      if (r == ESP_RST_POWERON) g_pwr++; else g_brown++;
      break;
    case ESP_RST_PANIC:     g_pan++; break;
    case ESP_RST_TASK_WDT:
    case ESP_RST_INT_WDT:
    case ESP_RST_WDT:       g_wdt++; break;
    case ESP_RST_SW:
    case ESP_RST_DEEPSLEEP:
    case ESP_RST_EXT:
    case ESP_RST_SDIO:      g_sw++;  break;
    default:                g_oth++; break;
  }

  p.putUInt("t",   g_total);
  p.putUInt("pwr", g_pwr);
  p.putUInt("brn", g_brown);
  p.putUInt("pan", g_pan);
  p.putUInt("wdt", g_wdt);
  p.putUInt("sw",  g_sw);
  p.putUInt("oth", g_oth);
  p.putUInt("lu",  g_lastUp);
  p.end();
}

/* 每 10 秒把「已运行秒数」写进 RTC（不碰 flash，无磨损、无阻塞）。
   真崩/看门狗复位后，下次开机就能报出「上一轮活了多少秒」—— 排查
   「刚开机就崩」和「跑半小时才崩」是完全两回事。 */
void bootStatTick() {
  if (millis() - g_tickMs < 10000) return;
  g_tickMs = millis();
  g_bsUpMagic = BS_UP_MAGIC;
  g_bsUpSec = millis() / 1000;
}

static const char* reasonName(uint8_t r) {
  switch ((esp_reset_reason_t)r) {
    case ESP_RST_POWERON:  return "poweron";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_PANIC:    return "panic";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_INT_WDT:  return "int_wdt";
    case ESP_RST_WDT:      return "wdt";
    case ESP_RST_SW:       return "sw";
    case ESP_RST_DEEPSLEEP:return "deepsleep";
    case ESP_RST_EXT:      return "ext";
    default:               return "other";
  }
}

String bootStatJson() {
  String j = "{";
  j += "\"r\":\"" + String(reasonName(g_reason)) + "\",";
  j += "\"n\":" + String((unsigned long)g_total) + ",";
  j += "\"pwr\":" + String((unsigned long)g_pwr) + ",";
  j += "\"brn\":" + String((unsigned long)g_brown) + ",";
  j += "\"pan\":" + String((unsigned long)g_pan) + ",";
  j += "\"wdt\":" + String((unsigned long)g_wdt) + ",";
  j += "\"sw\":" + String((unsigned long)g_sw) + ",";
  j += "\"oth\":" + String((unsigned long)g_oth) + ",";
  j += "\"lu\":" + String((unsigned long)g_lastUp);
  j += "}";
  return j;
}

void bootStatLog() {
  logf("BOOT r=%s n=%lu pwr=%lu brn=%lu pan=%lu wdt=%lu sw=%lu oth=%lu lu=%lus",
       reasonName(g_reason),
       (unsigned long)g_total, (unsigned long)g_pwr, (unsigned long)g_brown,
       (unsigned long)g_pan, (unsigned long)g_wdt, (unsigned long)g_sw,
       (unsigned long)g_oth, (unsigned long)g_lastUp);
}

/* ★★★ v3.04：清零整份统计（App「清除」按钮 → 固件 C:stat）。
   NVS 各键写 0，RTC 的 lastUp 也清掉。本次开机重新算第 1 次 ——
   g_total 置 1 而不是 0：「开机 0 次」会被当成读失败，且本次这次开机是事实。
   g_reason 保留：本次启动的复位原因没变，界面上那行仍然是对的。 */
void bootStatClear() {
  g_total = 1;
  g_pwr = 0; g_brown = 0;
  g_pan = 0; g_wdt = 0; g_sw = 0; g_oth = 0;
  g_lastUp = 0;
  g_bsUpSec = 0;
  g_bsUpMagic = BS_UP_MAGIC;

  Preferences p;
  if (!p.begin(BS_NS, false)) {
    logAdd("BOOT stat: clear NVS fail");
    return;
  }
  p.putUInt("t",   g_total);
  p.putUInt("pwr", 0);
  p.putUInt("brn", 0);
  p.putUInt("pan", 0);
  p.putUInt("wdt", 0);
  p.putUInt("sw",  0);
  p.putUInt("oth", 0);
  p.putUInt("lu",  0);
  p.end();
  logAdd("BOOT stat: cleared");
}
