#include <Arduino.h>
#include "logmac.h"
#include <stdarg.h>
#include "version.h"
#include "cfg.h"
#include "prox.h"
#include "ble_key.h"
#include "hid_phone.h"
#include "panicsave.h"
#include "rpa.h"
#include "blectl.h"
#include "byd_frame.h"
#include "authwin.h"
#include "logbuf.h"
#include "usbcdc.h"
#include "plan.h"
#include "away.h"
#include "rssi.h"
#include "rssitrace.h"
#include "bootstat.h"
#include "tmstage.h"
#include <esp_system.h>

static uint32_t g_lastBeat = 0;

// ══════════════════════════════════════════════════════════════════════
// 决策踪迹（v1.19）
//
// 为什么单独记一份：开关锁已经搬到这台设备上，出了「没解锁」时 App 侧一条
// 证据都没有（App 只显示，不判定）。日志环里混着扫描/连接/心跳，
// 一个 48 行的环，翻起来费劲。这里只留判定相关的十来行，App 一读蓝牙特征
// 就能拿到上次为什么动 / 为什么没动。
// ══════════════════════════════════════════════════════════════════════
/* ★ v1.24（2026-12-01 用户：「这个指令动作完全可以在示波器上显示的呀 … 并且在操作
   记录里面显示」）：每条踪迹必须能换算成**真实发生时刻**，光有文本不够。
   设备没有 RTC，唯一可信的本地时钟是 millis()。所以每条带上
     · seq  —— 单调自增序号（App 用它去重，不靠文本比对）
     · sec  —— 该事件发生时的开机秒（App 用第一行的 up= 反推出手机本地时刻）
   App 每 5 秒读一次特征，靠这两个数就能把「解锁发生在 08:31:12.4」还原到 ±几十毫秒，
   波形上的竖线才会落在真正的那一刻，而不是"读到它的那一刻"。 */
#define TRACE_LINES 10
static char g_trace[TRACE_LINES][72];
static uint32_t g_traceSeq[TRACE_LINES];
static uint32_t g_traceMs[TRACE_LINES];
static uint32_t g_traceNext = 1;     // 下一条事件的序号（从 1 开始）
static uint8_t g_traceN = 0;
static uint8_t g_traceHead = 0;

static void traceAdd(const char* fmt, ...) {
  char b[60];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  uint8_t i = g_traceHead;
  g_traceSeq[i] = g_traceNext++;
  g_traceMs[i] = millis();
  snprintf(g_trace[i], sizeof(g_trace[0]), "%.56s", b);
  g_traceHead = (g_traceHead + 1) % TRACE_LINES;
  if (g_traceN < TRACE_LINES) g_traceN++;
}

// ══════════════════════════════════════════════════════════════════════
// 耗时统计（v2.90）
//
// 用户要求（2026-12-11）：「从手机连上到指令发出」和「从超出阈值到锁车」
// 这两段时间要能记录、能读出来。两者是两把独立的尺子，不能互相套用：
//   ① conn：手机链路建立（GATTS CONNECT，hid_phone.cpp 的 e->connMs）
//           → 帧提交。测「手机回来以后多久把车开了/锁了」，
//           含 SMP 认证、上锁闩/冷静期、计划排队、车机连接。
//   ② thr ：最后一条手机链路跌破上锁阈值 → LOCK 帧提交。
//           测「人走远到车落锁」的端到端延迟，含 leaveSec 判离窗 + 排队 + 认证。
// 只有 millis()：设备没有 RTC（main.cpp 顶部写明），重启归零。
// 所以记录的是「上一次」，跨重启失效；要日历时间得由手机下发时间基准。
// ══════════════════════════════════════════════════════════════════════
#define TM_NONE 0xFFFFFFFFUL
struct TmHit {
  bool     valid;     // 本次开机是否记录过
  uint8_t  cmd;       // 触发它的那帧（0x05 解锁 / 0x07 锁车）
  uint8_t  tag;       // g_planTag：1=走近 2=离开 0=手动
  uint32_t connMs;    // 连上 → 提交（TM_NONE = 没有可信链路）
  uint32_t thrMs;     // 阈值 → 提交（TM_NONE = 不是阈值判离触发的）
  uint32_t awayMs;    // 判离 → 提交（TM_NONE = 本轮没有判离时刻）
  /* ★ 3.36：两个「用户真正在数」的锚点。
     linkMs  = 手机链路这一次连上 → 提交（解锁口径）
     lostMs  = 最后一次听到手机 / 判离线 → 提交（上锁口径，含 leaveSec）
     arriveMs 只做兜底：所有闸门都过了才打点，不能拿来当起点。 */
  uint32_t linkMs;
  uint32_t arriveMs;
  uint32_t lostMs;
  uint32_t atMs;      // 提交时刻（本次开机的 millis）
  /* ★ 3.05：分步时刻表（tmstage.h）。0 = 本次开机没发生过。
     记录的是绝对 millis，差值由 App 算 —— 固件不预设「哪两步该相减」。 */
  uint32_t st[TMS_N];
  /* ★ 3.28：提交时帧还没写出去，TX/ACK 只能在真正写出/收到回执时补。
     只记本次动作的第一次（重发不刷新）；0 = 没发生。 */
  uint32_t txMs;
  uint32_t ackMs;
};
static TmHit g_tmUl;   // 上一次解锁
static TmHit g_tmLk;   // 上一次锁车
/* ★ 3.28：最近一条落账的记录。TX/ACK 发生时把时刻补到它身上。 */
static TmHit* g_tmCur = nullptr;

static inline long tmShow(uint32_t v) { return (v == TM_NONE) ? -1L : (long)v; }

static void tmNote(uint8_t c, uint8_t tag, uint32_t conn, uint32_t thr, uint32_t away) {
  TmHit& h = (c == BYD_CMD_LOCK) ? g_tmLk : g_tmUl;
  h.valid = true; h.cmd = c; h.tag = tag;
  h.connMs = conn; h.thrMs = thr; h.awayMs = away; h.atMs = millis();
  /* ★ 3.36：提交这一刻把两个真锚点一起抓下来（之后链一动就查不到了）。 */
  h.linkMs = proxLinkUpAgoMs();
  h.arriveMs = proxArriveAgoMs();
  h.lostMs = proxLostAgoMs();
  h.txMs = 0; h.ackMs = 0;
  for (int i = 0; i < TMS_N; i++) h.st[i] = tmsAt((uint8_t)i);
  g_tmCur = &h;
  if (c == BYD_CMD_LOCK)
    logf("TM lock tag=%u lost=%ldms thr=%ldms away=%ldms",
         (unsigned)tag, tmShow(h.lostMs), tmShow(thr), tmShow(away));
  else
    logf("TM unlock tag=%u link=%ldms arrive=%ldms",
         (unsigned)tag, tmShow(h.linkMs), tmShow(h.arriveMs));
  /* 决策踪迹里也留一行（App 的操作记录读 4259C002 就能看到）。 */
  traceAdd("TM %c c=%ld t=%ld", (c == BYD_CMD_LOCK) ? 'L' : 'U',
           tmShow(conn), tmShow(thr));
}

/* ★ 3.28：帧真正写出 / 回执到达时补记到上一条记录。
   重发只认第一次；没有记录（比如手动发帧但没走 plan）就忽略。 */
void tmMarkTx() {
  if (!g_tmCur || g_tmCur->txMs) return;
  uint32_t t = tmsAt(TMS_TX);
  if (t) g_tmCur->txMs = t;
}
void tmMarkAck() {
  if (!g_tmCur || g_tmCur->ackMs) return;
  uint32_t t = tmsAt(TMS_ACK);
  if (t) g_tmCur->ackMs = t;
}

/* ★★★ v3.04：本次动作的起点 —— 「判定 → 提交」。
   走近链（tag=1）用 ARRIVE 判定时刻：用户关心的是「我走近了多久车才开」。
   以前一律用 hidLinkUpMs()，那是**最老**那条可信链路的在线时长 ——
   手机开机就连在旁边时，它把「一直连着」的十几秒/几十分钟全算进解锁耗时，
   界面上出现过「连上→开锁 15.5 秒」而实际判定只花了 11 秒、链路建立占了大头。
   手动（tag=0）/ 离开（tag=2）没有 ARRIVE，退回链路时长。 */
static uint32_t tmStartMs(uint8_t tag) {
  if (tag == 1) {
    uint32_t a = proxArriveAgoMs();
    if (a != 0xFFFFFFFFUL) return a;
  }
  return hidLinkUpMs();
}

/* ★★★ v3.04：清零耗时统计（App「清除」按钮 → 固件 C:stat）。
   只清「上一次解锁/锁车」这两条，不动判定、不动链路、不碰配置。 */
void tmClearAll() {
  g_tmUl = TmHit();
  g_tmLk = TmHit();
  g_tmCur = nullptr;
  tmsClear();
  logf("TM cleared by app");
}

/* ★★★ 3.28：一条记录的完整口径。
   start = 「检测到满足条件」：自动锁车链用「跌破上锁阈值」，其余用链路起点；
   end   = 「发出指令」：TX 时刻（没记到才退回提交时刻）。
   给 App 的是绝对毫秒 + 总时长，App 只需要相减/排序，不用猜口径。
   分步只取 [start, 提交] 内的阶段（提交时抓的快照），再把 TX/ACK 补在后面 ——
   这样不会把上一次动作残留的 CAR_CONN/ACK 混进来。 */
static String tmOne(const TmHit& h) {
  if (!h.valid) return String("{\"ok\":false}");
  /* ★ 3.31：起点只认「本次动作的触发证据」，并且有上限：
     - 解锁：ARRIVE 判定 → 提交；
     - 自动锁车：跌破阈值（没有就退到判离成立）→ 提交；
     - 手动：按下 → 提交（0 秒级）。
     超过 TM_SPAN_MAX 的锚点一律视为过期证据（手机在边上连了一小时 /
     阈值几个小时前就破了），直接退回「提交时刻」，不许再出几百秒的数字。
     以前 tag=1 找不到 ARRIVE 会退回 hidLinkUpMs()，那是链路在线时长，
     正好就是「几百秒」的来源。 */
  const uint32_t TM_SPAN_MAX = 120000UL;
  uint32_t start = h.atMs;
  /* ★ 3.36：sk = 这次起点到底用的是哪把尺子，App 照它写标题，不靠猜。
     0=提交时刻 1=手机连上 2=手机断开 3=判定到达 4=跌破阈值 5=判离成立 */
  int sk = 0;
  if (h.cmd == BYD_CMD_LOCK) {
    /* ★ 3.36：锁车起点 = 「最后一次听到手机 / 判离线」。
       旧口径用 RSSI 的 weakSince，可手机一走远整条链路就消失，rssiTick
       会 allClear() 把 weakSince 和判离时刻一起清成 0 → 起点取不到，
       total 退化成「提交后的 0.08 秒」，和用户数的 5 秒完全对不上。 */
    if (h.tag == 2) {
      if (h.lostMs != TM_NONE && h.lostMs <= TM_SPAN_MAX) { start = h.atMs - h.lostMs; sk = 2; }
      else if (h.thrMs != TM_NONE && h.thrMs <= TM_SPAN_MAX) { start = h.atMs - h.thrMs; sk = 4; }
      else if (h.awayMs != TM_NONE && h.awayMs <= TM_SPAN_MAX) { start = h.atMs - h.awayMs; sk = 5; }
    }
  } else {
    /* ★ 3.36：解锁起点 = 这一次「手机连上」。
       ARRIVE 是稳定窗 + 上穿闸门 + 预热全过完之后才打点的，拿它当起点只剩
       0.1~0.5 秒；用户数的是从手机回到身边那一刻起的整段等待。 */
    if (h.tag == 1) {
      if (h.linkMs != TM_NONE && h.linkMs > 0 && h.linkMs <= TM_SPAN_MAX) { start = h.atMs - h.linkMs; sk = 1; }
      else if (h.arriveMs != TM_NONE && h.arriveMs <= TM_SPAN_MAX) { start = h.atMs - h.arriveMs; sk = 3; }
    }
  }
  if (!start || start > h.atMs) { start = h.atMs; sk = 0; }
  uint32_t end = h.txMs ? h.txMs : h.atMs;

  String s = "{\"ok\":true";
  s += ",\"cmd\":" + String((int)h.cmd);
  s += ",\"tag\":" + String((int)h.tag);
  s += ",\"conn\":" + String(tmShow(h.connMs));
  s += ",\"thr\":" + String(tmShow(h.thrMs));
  s += ",\"away\":" + String(tmShow(h.awayMs));
  s += ",\"start\":" + String((unsigned long)start);
  s += ",\"end\":" + String((unsigned long)end);
  s += ",\"total\":" + String((long)(end >= start ? (end - start) : 0));
  /* ★ 3.36：起点是用哪把尺子量的，App 据此写标题，不靠猜。 */
  s += ",\"link\":" + String(tmShow(h.linkMs));
  s += ",\"arrive\":" + String(tmShow(h.arriveMs));
  s += ",\"lost\":" + String(tmShow(h.lostMs));
  s += ",\"sk\":" + String(sk);
  s += ",\"ago\":" + String((unsigned long)((millis() - h.atMs) / 1000));
  s += ",\"at\":" + String((unsigned long)h.atMs);
  /* 数组项 [阶段号, 绝对 millis]，App 自己排序、自己算差值。 */
  s += ",\"steps\":[";
  {
    bool first = true;
    for (int i = 0; i < TMS_N; i++) {
      if (i == TMS_TX || i == TMS_ACK) continue;   // 这两个在提交之后，单独补
      uint32_t t = h.st[i];
      if (!t || t > h.atMs) continue;
      /* ★ 3.36：起点用的是「手机连上」，而 PH_CONN 打点可能比它早几毫秒
         （连接事件 → prox 看到链路）。留 600ms 容差，别把第一步吃掉。 */
      if ((int32_t)(t - start) < -600) continue;
      if ((int32_t)(t - start) < 0) t = start;
      if (!first) s += ",";
      first = false;
      s += "[" + String(i) + "," + String((unsigned long)t) + "]";
    }
    if (h.txMs && h.txMs >= start) {
      if (!first) s += ",";
      first = false;
      s += "[" + String((int)TMS_TX) + "," + String((unsigned long)h.txMs) + "]";
    }
    if (h.ackMs && h.ackMs >= start) {
      if (!first) s += ",";
      first = false;
      s += "[" + String((int)TMS_ACK) + "," + String((unsigned long)h.ackMs) + "]";
    }
    s += "]";
  }
  s += "}";
  return s;
}

/** ★ v2.90：耗时统计（给 App 状态 JSON 用）。单位毫秒，-1 = 该口径不适用。 */
String tmStatusJson() {
  return String("{\"ul\":") + tmOne(g_tmUl) + ",\"lk\":" + tmOne(g_tmLk) + "}";
}

#define LOCK_HOLD_MS  15000   // 上锁后的冷静期，期内不回解锁
/* ★ 3.45：锁后「离开时长」门槛单独一个数，不再借用 15 秒。
   人走到十米外抽半根烟（8~12 秒）再回来，离开已经成立，却因为
   离开不足 15 秒被压到冷静期结束才补解锁 —— 这就是体感上的「罚站」。
   现在只有「离开不满 5 秒就回来」（真正的抖动/误判）才压；
   超过 5 秒回来，判定层一放行就立刻开。 */
#define ARRIVE_HOLD_MS 5000
static uint32_t g_holdUntil = 0;
static bool g_holdPend = false;
/* ★ v2.29：手机链路这次是「刚才掉线多久」。冷静期只对「刚掉就回」的抖动生效；
   真走开再回来（掉线 >= 5 秒）必须立刻解锁，否则人站在车边白等 15 秒。
   不能用 prox 里的计时器：锁车链跑完会 judge resume 把计时器重置到那一刻，
   掉线时长会被截成 4 秒。这里独立记 1→0 的时刻。 */
/* ★ v2.51：g_phoneGoneMs / HOLD_GONE_MIN_MS 已删 —— 冷静期改为按「离开持续了
   多久」判断（proxSinceLeaveMs）。按链路掉线时长判断在 RSSI 判离路径上永远不成立。 */

/* ★ v1.61：本次开机第一条手机链路是第几毫秒连上的（0=还没连）。
   判规则③用：软复位后 5 秒内连上 ⇒ 手机本来就在旁边，本次开局不发指令。 */
static uint32_t g_linkUpAtBoot = 0;

/* ★ v1.99：车机链路「用完就丢」的调度与判定保护窗。
   g_relAt     : 到这一刻去断（0 = 没排）
   g_relDropMs : 这次断开的时刻（只在保护窗内有意义）
   g_guardEnd  : 保护窗截止（非 0 = 正在保护，proxSetHold 保持 true）
   g_phoneBack : 手机链路重新连上的起点（稳定 1.5 秒才结束保护） */
static uint32_t g_relAt = 0;
static uint32_t g_relDropMs = 0;
static uint32_t g_guardEnd = 0;
static uint32_t g_phoneBack = 0;

// ══════════════════════════════════════════════════════════════════════
// 动作计划（2026-11-30）
//
// 以前这里只有一个 `g_pending`，一次一个指令，锁车就是锁车。现在手机 App
// 里的「锁车动作 / 执行顺序 / 步骤间隔 / 锁车复核 / 解锁上电」全部搬到本机，
// 所以需要一个小计划队列：一条链 = 若干步，每步一条控车帧。
//
// 为什么不把队列塞进 ble_key：那一层的职责是「连上 → 认证 → 发一帧 → 留连接」。
// 它天然一次只发一帧，会话会跨任务复用（20 秒内再操作就是纯发帧）。
// 序列编排放在这里，既不用动那条已经跑通的链路，也能让间隔精确落在毫秒上。
// ══════════════════════════════════════════════════════════════════════

#define PLAN_MAX 6

struct PlanStep {
  uint8_t cmd;
  uint16_t gapAfter;   // 这一步执行完后，等多久发下一步（ms）
};

static PlanStep g_plan[PLAN_MAX];
static uint8_t g_planN = 0;        // 计划总步数
static uint8_t g_planIdx = 0;      // 下一个要发的下标
static uint32_t g_planNextAt = 0;  // 下一步最早发送时刻
static uint8_t g_planTag = 0;      // 0=空闲 1=走近 2=离开

static bool g_inflight = false;        // 已入队，还没跑完
static uint32_t g_inflightJob = 0;     // 本次任务的 jobId（判断「这一笔」跑完没）
static uint32_t g_inflightAt = 0;      // 提交时刻，做超时兜底

static uint32_t g_recheckAt = 0;       // 锁车回执不来时的补发时刻（0=不补）
/* ★★★ v1.41（2026-12-02「取消订阅通道 不做车况判定」）：
   锁车链跑完之后不再等车机的 0x23 状态帧（那条订阅通道已停用），
   只看锁车帧自己的 0x24 回执：回过 res==1 ⇒ 收工；没回 ⇒ 3 秒后补发一次。 */
static uint32_t g_lockSubmitMs = 0;    // 本次链里锁车帧的提交时刻（判回执新鲜度用）
static uint32_t g_stepSubmitMs = 0;    // 当前这一步的提交时刻（判回执属于哪一步）
static uint8_t  g_arriveTry = 0;       // 走近解锁失败重试次数（v1.19）
/* ★ v1.42：每一步的失败重试计数（每步最多补一次）。以前只有「解锁」会重试，
   锁车链里的熄火/关窗丢一帧就永远丢了，用户看不出来。 */
static uint8_t g_stepRetry = 0;

/* ══════════════════════════════════════════════════════════════════════
   ★★★ v1.61：计划快照（RTC 保留内存，跨 panic / 看门狗 / 软复位不丢）
   ──────────────────────────────────────────────────────────────────────
   用户口径：重启前有指令没发出去 ⇒ 重启后接着发；一条都没剩 ⇒ 不发。
   以前 g_plan/g_planIdx 全在 RAM，一崩就整条链丢掉（锁车发出了、关窗没发，
   重启后也不会补）。这里把「还剩哪几步」写进 RTC 慢内存，开机原样接上。

   同时记一个「复位前那一刻手机连没连」，给开机抑制用。
   ══════════════════════════════════════════════════════════════════════ */
#define PLAN_MAGIC 0x504C4E31UL        // 'PLN1'
RTC_NOINIT_ATTR static uint32_t g_pMagic;
RTC_NOINIT_ATTR static uint32_t g_pTag;
RTC_NOINIT_ATTR static uint32_t g_pIdx;
RTC_NOINIT_ATTR static uint32_t g_pN;
RTC_NOINIT_ATTR static uint32_t g_pCmd[PLAN_MAX];
RTC_NOINIT_ATTR static uint32_t g_pGap[PLAN_MAX];
RTC_NOINIT_ATTR static uint32_t g_pLink;   // 复位前手机连着=1

// ★ 只有「软件复位 / 崩溃 / 看门狗」才抑制开场解锁。
//   真正断电上电（车给电那一下）保持原行为 —— 那就是一次正常的走近解锁；
//   而 OTA 重启、崩了重启这种，不能顺手把车开开。
static bool bootIsSoftReset() {
  esp_reset_reason_t r = esp_reset_reason();
  return r != ESP_RST_POWERON && r != ESP_RST_EXT && r != ESP_RST_UNKNOWN;
}

/* ── v1.61：开机抑制 ───────────────────────────────────────────────
   软复位 / 崩溃重启后，只要没有未完成计划，并且
     ① 复位前手机就是连着的，或
     ② 开机 5 秒内手机连上了
   那么本次开机的开局 60 秒内不发任何自动**解锁**（ARRIVE 一律丢弃）。
   锁车（LEAVE）不抑制 —— 漏锁比误解锁危险，见下面选 LEAVE 的注释。
   5 秒之后才连上 ⇒ 当作真的刚走过来，正常解锁；真断电上电也完全不受影响。 */
#define BOOT_SUPPRESS_MS 60000
static bool     g_bootSoft = false;
static bool     g_bootHadPlan = false;
static uint32_t g_bootSuppressUntil = 0;

static void planSave() {
  g_pMagic = PLAN_MAGIC;
  g_pTag = g_planTag;
  g_pIdx = g_planIdx;
  g_pN = g_planN;
  for (uint8_t i = 0; i < g_planN && i < PLAN_MAX; i++) {
    g_pCmd[i] = g_plan[i].cmd;
    g_pGap[i] = g_plan[i].gapAfter;
  }
}

/* 计划跑空：只清步数，保留 magic（g_pLink 还要用）。 */
static void planSaveClear() {
  g_pN = 0;
  g_pIdx = 0;
}

/* 开机调用：有没跑完的步骤就原样装回 g_plan，返回 true。 */
static bool planRestore() {
  if (g_pMagic != PLAN_MAGIC || g_pN == 0 || g_pN > PLAN_MAX || g_pIdx >= g_pN) {
    planSaveClear();
    return false;
  }
  for (uint8_t i = 0; i < g_pN; i++) {
    if (g_pCmd[i] == 0 || g_pCmd[i] > 0x7F) { planSaveClear(); return false; }
  }
  g_planN = (uint8_t)g_pN;
  g_planIdx = (uint8_t)g_pIdx;
  g_planTag = (uint8_t)g_pTag;
  for (uint8_t i = 0; i < g_planN; i++) {
    g_plan[i].cmd = (uint8_t)g_pCmd[i];
    g_plan[i].gapAfter = (uint16_t)g_pGap[i];
  }
  g_inflight = false;
  g_planNextAt = millis() + 1500;   // 先让蓝牙链路稳住，别一开机就抢射频
  logf("PLAN restore tag=%u step=%u/%u", (unsigned)g_planTag,
       (unsigned)g_planIdx, (unsigned)g_planN);
  traceAdd("PLAN restore %u/%u", (unsigned)g_planIdx, (unsigned)g_planN);
  return true;
}

static void planClear() {
  g_planN = 0;
  g_planIdx = 0;
  g_planNextAt = 0;
  g_planTag = 0;
  g_recheckAt = 0;
  g_lockSubmitMs = 0;
  g_stepSubmitMs = 0;
  g_arriveTry = 0;
  g_stepRetry = 0;
  planSaveClear();
}

static bool planPush(uint8_t cmd, uint16_t gapAfter) {
  if (g_planN >= PLAN_MAX) return false;
  g_plan[g_planN].cmd = cmd;
  g_plan[g_planN].gapAfter = gapAfter;
  g_planN++;
  planSave();
  return true;
}

static bool planIdle() {
  return !g_inflight && g_planIdx >= g_planN && g_recheckAt == 0;
}

/** 走近：解锁；勾了「解锁上电」就再接一条上电帧。 */
static void planArrive() {
  planClear();
  bool up = cfgUnlockStart();
  uint8_t pwr = cfgStartCmd();
  /* ★ 2026-11-30：老钥匙（keyFamily=legacy）车机不认 0x02。
     App 侧一直是「老钥匙的上电直接跳蓝牙、改走云端」（CarActionRunner.kt），
     固件这边以前不知道车型，恒发 0x02 —— 在老钥匙车上等于空放一帧还占着写通道。
     现在按同一个口径跳过；「开空调 0x03」不受影响，照发。 */
  /* ★ 老钥匙（keyFamily=legacy）车机不认 0x02 上电，但它认 0x03 开空调 ——
     在老钥匙车上「启动」这一步就是开空调（空调起来整车低压上电）。
     所以这里不是跳过，而是换成 0x03。旧写法直接跳过，等于用户勾了「解锁上电」没反应。 */
  if (cfgLegacy() && pwr == BYD_START_ENGINE) {
    pwr = BYD_AC_ON;
    logAdd("ARRIVE legacy: start -> 0x03 AC");
  }
  /* ★ v1.21：可选的「先闪灯再解锁」。
     闪灯（0x16）单独一帧，间隔 200ms 就发解锁 —— 用户要的是「立马」，
     但也不能同一毫秒连发两帧：车机会把第二帧当成上一帧的重发。
     200ms 在体感上就是「闪一下同时开门」，同时留够一帧的写通道间隙。 */
  bool fl = cfgUnlockFlash();
  if (fl) planPush(BYD_FLASH_LIGHT, 200);
  planPush(BYD_CMD_UNLOCK, up ? cfgUnlockStartMs() : 0);
  if (up) planPush(pwr, 0);
  g_planNextAt = millis();
  g_planTag = 1;
  /* ★★★ v2.71：自动解锁也走一遍「解锁已发出」—— 起 15 秒保护期，
     并把解锁前攒下的弱证据清掉，否则刚开完门 1 秒就能锁上（2207 日志）。 */
  proxNoteUnlockSent();
  logf("PLAN arrive steps=%u start=%d flash=%d legacy=%d", (unsigned)g_planN, up ? 1 : 0,
       fl ? 1 : 0, cfgLegacy() ? 1 : 0);
}

/**
 * 离开：按用户勾的动作和顺序，拼出锁车链。
 *
 * 顺序只有两种，关车窗永远是最后一步（云端关窗要求车已熄火，蓝牙这边同理：
 * 窗没关就锁车，部分车型会直接拒绝锁车帧）：
 *   order=0 → 锁车 → 熄火（发关空调 0x08） → 关窗
 *   order=1 → 熄火（发关空调 0x08） → 锁车 → 关窗
 */
static void planLeaveMode(bool skipStall);

/** 离开：按用户勾的动作和顺序，拼出锁车链。 */
static void planLeave() { planLeaveMode(false); }

/** skipStall=true：临时下车「可以锁车但不熄火」用的变体。 */
static void planLeaveMode(bool skipStall) {
  planClear();

  uint8_t acts = cfgLockActs();
  uint16_t gap = cfgStepGapMs();

  // 熄火只有一个动作：0x08 关空调。
  // ★ 2026-12-13 用户定案：所有车辆都能用关空调熄火，0x09 反而有车型不动
  //   （老钥匙车机不认 0x09，App 侧原本就只对 legacy 换 0x08）。现在不分钥匙类型，
  //   一律 0x08；位图里的 4（旧「只关空调」）按同一动作处理，兼容老配置。
  uint8_t second = 0;
  if (!skipStall && (acts & 0x06)) second = BYD_AC_OFF;

  bool win = (acts & 0x08) != 0;
  bool lockFirst = (cfgLockOrder() == 0);

  // 收集到临时数组再按顺序入 plan，避免出现「关窗在中间」
  uint8_t seq[3];
  uint8_t n = 0;
  if (lockFirst) {
    seq[n++] = BYD_CMD_LOCK;
    if (second) seq[n++] = second;
  } else {
    if (second) seq[n++] = second;
    seq[n++] = BYD_CMD_LOCK;
  }

  for (uint8_t i = 0; i < n; i++) planPush(seq[i], gap);
  if (win) planPush(BYD_WIN_CLOSE, 0);
  else if (g_planN) g_plan[g_planN - 1].gapAfter = 0;

  g_planNextAt = millis();
  g_planTag = 2;
  logf("PLAN leave acts=0x%02X order=%u steps=%u gap=%u recheck=%u skipStall=%u",
       acts, (unsigned)cfgLockOrder(), (unsigned)g_planN,
       (unsigned)gap, (unsigned)cfgLockRecheckSec(), skipStall ? 1u : 0u);
}

/* ★★★ v2.67：App 的手动锁 / 解锁统一走这里（A:lock / A:unlock）。
   ────────────────────────────────────────────────────────────────────
   以前 blectl 直接 bleSubmit，三个坑：
     · 打断不了正在跑的链：锁链里插进一帧解锁，剩下的锁车步骤照发 ⇒ 最后车是开的；
       解锁链里插进一帧锁车，剩下的解锁步骤照发 ⇒ 最后车是锁的。
     · 手动解锁从不碰判定层 ⇒ present 一直是 false，这一趟走人不会自动锁车。
     · 手动锁不设冷静期 ⇒ 锁完手机抖一下回连就自动开。
   已经写出去的那一帧收不回来，但剩下的步骤一律作废；判定层按真实动作维护。 */
bool carKeyManual(bool unlock, uint32_t* jobId) {
  if (jobId) *jobId = 0;
  planClear();
  g_holdPend = false;
  uint32_t id = 0;
  if (!bleSubmit(unlock ? BYD_CMD_UNLOCK : BYD_CMD_LOCK, &id)) return false;
  if (jobId) *jobId = id;
  if (unlock) {
    g_holdUntil = 0;
    proxNoteUnlockSent();
    logf("MANUAL unlock job=%u", (unsigned)id);
  } else {
    g_holdUntil = millis() + LOCK_HOLD_MS;
    g_lockSubmitMs = millis();
    proxNoteLockSent();
    logf("MANUAL lock job=%u", (unsigned)id);
  }
  return true;
}

/** 推进一步 / 收一次完成回执 / 处理复核。每轮 loop 都调。 */
static void planTick() {
  // ① 上一条跑完了吗
  //   ★ 判据用 jobId 而不是时间戳：两笔任务落在同一毫秒时 bleLastMs() 不变，
  //     光看时间戳会漏判（然后就卡到 30 秒兜底）。jobId 单调递增，不会撞。
  //   ★ 也不能只看 !bleBusy()：Web 页面上的「测试解锁」按钮会插队，
  //     它的任务跑完时 busy 一样是 false，会把我们的步骤误判成已完成。
  if (g_inflight) {
    bool done = (!bleBusy() && bleLastJobId() == g_inflightJob);
    if (done) {
      uint8_t doneCmd = (g_planIdx > 0 && g_planIdx <= g_planN) ? g_plan[g_planIdx - 1].cmd : 0;
      uint8_t res = bleLastResult();
      g_inflight = false;

      /* ★★★ v1.19：解锁失败要自己再试，不能静默。
         2026-11-30 现场：人走到车边（手机侧 -40 dBm），车没解。
         设备这边一次 bleSubmit 失败（扫不到车机 / 建连超时 / 认证失败）
         以前整条链就直接结束 —— 用户看到的只有「没反应」，日志里也没有下一步。

         ★★★ v1.26 / v1.27（2026-12-01「为什么会反复的解锁？连上第一次」）：
         现场 v1.25 的踪迹是「S 05 job=1 → UNLOCK fail r=1 retry 1 → S 05 job=2
         → UNLOCK fail r=1 retry 2」，固件日志里 ack 行是 `ack cmd=0x05 res=5`。
         r=1 是 BLE 任务结果 BLE_JOB_OK（帧已经写出去了）；判失败的是回执结果码。
         而那个 res=5 **不是结果码，是 0x24 帧里的指令回显**：
             a5 5a | 24 e5 | 05 | 01 | ...   → payload[2]=回显 0x05，payload[3]=结果 1
         固件以前把 payload[2] 当结果 ⇒ 解锁读成 5、上电 0x02 读成 2，永远 !=1
         ⇒ **每次解锁都判失败、每次都重发**（闪灯开着就跟着重闪）。v1.27 已按
         真机布局改成 payload[2]=回显、payload[3]=结果。

         另外两条也一并改了：
         ① 回执归属必须回显对得上（回显 0 = 老车机不填，退回旧判法），
            不再把晚到的闪灯 0x16 回执算到 0x05 头上。
         ② 重试只回到「解锁」这一步，不重跑闪灯，间隔 3 秒。

         帧写出去了但车机一个回执都不回的情况仍然不重试（那多半已经执行了）。 */
      bool failed = (res != BLE_JOB_OK);
      int ackSeen = -1;
      if (!failed && doneCmd == BYD_CMD_UNLOCK) {
        uint32_t ackMs = bleLastAckMs();
        uint8_t echo = bleLastAckEcho();
        bool mine = (echo == 0 || echo == doneCmd);
        if (mine && bleLastAckCmd() == doneCmd && ackMs >= g_stepSubmitMs) {
          ackSeen = (int)bleLastAckRes();
          if (ackSeen != 1) failed = true;
        }
      }
      if (failed && g_planTag == 1 && doneCmd == BYD_CMD_UNLOCK && g_arriveTry < 2) {
        g_arriveTry++;
        uint8_t retryFrom = 0;                 // 只回到「解锁」这一步，不重跑闪灯
        for (uint8_t i = 0; i < g_planN; i++) {
          if (g_plan[i].cmd == BYD_CMD_UNLOCK) { retryFrom = i; break; }
        }
        g_planIdx = retryFrom;
        g_planNextAt = millis() + 3000;
        planSave();
        logf("PLAN unlock fail job=%u ack=%d -> retry %u step=%u",
             (unsigned)res, ackSeen, (unsigned)g_arriveTry, (unsigned)(retryFrom + 1));
        traceAdd("UNLOCK fail r=%u ack=%d retry %u",
                 (unsigned)res, ackSeen, (unsigned)g_arriveTry);
        return;
      }
      /* ★ v1.42：任何一步失败都补发一次（不只是解锁）。
         v1.42 起 ble_key 会把「3 次发送都没回执」和「车机回了 res!=1」都报成失败，
         所以这一步是真正有信息的重试，不是盲发。
         间隔 1.5 秒：实测锁车后 40ms 发熄火必被车端拒（0x41），1.5 秒是下限。 */
      if (failed && doneCmd && !(g_planTag == 1 && doneCmd == BYD_CMD_UNLOCK)
          && g_stepRetry < 1 && g_planIdx > 0) {
        g_stepRetry++;
        g_planIdx = (uint8_t)(g_planIdx - 1);      // 退回这一步
        g_planNextAt = millis() + 1500;
        planSave();
        logf("PLAN step 0x%02X fail r=%u -> retry once", doneCmd, (unsigned)res);
        traceAdd("R %02X fail r=%u retry", doneCmd, (unsigned)res);
        return;
      }
      if (!failed) g_stepRetry = 0;

      if (res == BLE_JOB_OK) {
        traceAdd("R %02X ok", doneCmd);
      } else {
        /* 失败原因必须带上：auth=96 / no-rand / t1/0 这些是区分「车机不在」
           和「钥匙认证不过」的唯一线索，App 侧看不到。 */
        traceAdd("R %02X fail %s", doneCmd, bleLastDetail().c_str());
      }
      // 上一步的间隔从「本步完成」开始算，而不是从提交开始。
      // 车机受理 0x07 到真正锁上还有几十毫秒，从提交算会把间隔吃掉。
      if (g_planIdx > 0 && g_planIdx <= g_planN) {
        g_planNextAt = millis() + g_plan[g_planIdx - 1].gapAfter;
      }
    } else if (millis() - g_inflightAt > 30000) {
      // 兜底：连接卡死时不能把整条链永久挂住
      g_inflight = false;
      logAdd("PLAN inflight timeout");
      g_planNextAt = millis();
    }
  }

  // ② 链跑完了 → 锁车链只看 0x24 回执（v1.41：车况帧通道已停用）
  if (!g_inflight && g_planN > 0 && g_planIdx >= g_planN) {
    if (g_planTag == 2) {
      uint32_t ackMs = bleLockAckMs();
      /* ★ v2.42：只看「锁车帧 + res=1」的锁存时刻，不再看最后一条回执
         （0x09/0x0C 会把 0x07 冲掉，链跑完时判成没回执 → 白等 3 秒 + 重复锁车）。 */
      bool ackOk = g_lockSubmitMs && ackMs && ackMs >= g_lockSubmitMs;
      if (ackOk) {
        logAdd("PLAN chain done, lock ack ok");
      } else {
        /* 锁车那步确实没回过 res==1。立刻复核一次（不再等 3 秒），补发也只做一次。 */
        g_recheckAt = millis() + 1;
        logAdd("PLAN chain done, no lock ack -> recheck");
      }
    } else {
      logAdd("PLAN chain done");
    }
    // 保留 tag 供日志追溯，但步数清零，避免下一轮又进来
    g_planN = 0;
    g_planIdx = 0;
    planSaveClear();   // v1.61：计划跑完 ⇒ 清掉快照，重启后不再补发
  }

  // ③ 到点复核：**先看回执，再决定要不要补发**
  //
  //   车机对每条控车帧都回一个 0x24，payload[3] 就是结果（1 = 执行成功），
  //   这条回执在 ble_key 里已经抓下来了。
  //
  //   判据：
  //     · 锁车帧提交之后收到过 res==1 的回执 → 车机确认执行，**不补发**
  //     · 没回执 / 回执 res!=1 / 回执早于本次提交 → 补发一次
  //   比原来的盲发少一次射频，也不会出现"明明锁上了又锁一次"。
  //   v1.41：不再等车机状态帧（订阅通道已停用），只认回执。
  if (g_recheckAt && millis() >= g_recheckAt && !g_inflight && !bleBusy()) {
    g_recheckAt = 0;
    uint32_t ackMs = bleLockAckMs();
    bool confirmed = g_lockSubmitMs && ackMs && ackMs >= g_lockSubmitMs;
    if (confirmed) {
      logf("PLAN recheck: ack ok at=%ums -> no resend",
           (unsigned)(ackMs - g_lockSubmitMs));
      logAdd("PLAN recheck: ack ok");
    } else {
      uint32_t id = 0;
      if (bleSubmit(BYD_CMD_LOCK, &id)) {
        g_inflight = true;
        g_inflightJob = id;
        g_inflightAt = millis();
        // 复核也是一次锁车，冷静期同样要续上
        g_holdUntil = millis() + LOCK_HOLD_MS;
        /* ★ v2.67：复核补发不再重新上闩。
           原来这里再调一次 proxNoteLockSent()：如果补发的这 3 秒里人已经回到车边、
           链路也连上了，闩会重新挂在一个「已经恢复的链路」上，之后不再掉链就永远
           解不掉 —— 人站在车边开不了。首次锁车那一帧已经上过闩，这里只续冷静期。 */
        logf("PLAN recheck: no ack (ms=%u) -> resend job=%u",
             (unsigned)ackMs, (unsigned)id);
      }
    }
  }

  /* ★ v2.43（2026-12-08 09:02 日志：锁完 1 秒自己又解锁）：
     锁车链排上了，但第一帧还没写出去 —— 这中间要 2~3 秒建链 + 认证。
     手机在这段时间里自己连回来（刚才只是链路抖动，人没走）＝ 这次锁车是误判：
     一帧都不写，直接撤销，并把在场状态一起恢复（不恢复的话 2 秒后又会补一次解锁）。
     这里不看阈值，只看「手机链路真的回来了并且连着 1 秒以上」，
     闪一下就走的不算回来，锁照发。 */
  {
    /* 链跑着的时候判定是冻结的（proxSetHold），proxLinkUpSec() 恒 0，
       所以这里自己记「手机链路连续在线多久」。 */
    static uint32_t phoneUpSince = 0;
    /* ★ v2.45：RSSI 判离后手机链路可能还连着（我们没断它），
       这时「链路连着」不等于「人回来了」—— 否则每次按距离锁车都会被自己撤销。 */
    if (!hidPhoneConnected() || rssiAway()) phoneUpSince = 0;
    else if (!phoneUpSince) phoneUpSince = millis();
    uint32_t phoneUpMs = phoneUpSince ? (millis() - phoneUpSince) : 0;
    if (!g_inflight && g_planTag == 2 && g_planN > 0 && g_planIdx == 0 && !bleBusy()
        && phoneUpMs >= 800) {
      logf("PLAN leave cancel: phone back %ums before first frame",
           (unsigned)phoneUpMs);
      traceAdd("LEAVE canceled phone-back %ums", (unsigned)phoneUpMs);
      planClear();
      proxCancelLeave();
      return;
    }
  }

  // ④ 发下一步
  if (!g_inflight && g_planIdx < g_planN && !bleBusy() && millis() >= g_planNextAt) {
    uint8_t c = g_plan[g_planIdx].cmd;
    uint32_t id = 0;
    if (bleSubmit(c, &id)) {
      g_inflight = true;
      g_inflightJob = id;
      g_inflightAt = millis();
      g_stepSubmitMs = millis();
      traceAdd("S %02X job=%u", c, (unsigned)id);
      /* ★★★ v2.90：两种耗时口径，各记各的，不互相顶替。
         · 解锁（含手动）：只记「连上 → 本帧提交」。走近链第一步可能是闪灯
           0x16，那帧不算「指令」，等真正的 0x05 提交才落账。
         · 离开锁车：记「阈值 → 锁车」+「连上 → 锁车」。只有自动离开链
           （tag=2）才有阈值口径；手动锁/临时下车没有「走远」这回事，记 -1。
         时间基准是 millis()，重启归零，不是日历时间。 */
      if (c == BYD_CMD_LOCK) {
        uint32_t thr = (g_planTag == 2) ? rssiThrCrossAgoMs() : TM_NONE;
        tmNote(c, g_planTag, tmStartMs(g_planTag), thr, rssiAwayAgoMs());
      } else if (c == BYD_CMD_UNLOCK) {
        tmNote(c, g_planTag, tmStartMs(g_planTag), TM_NONE, TM_NONE);
      }
      // ★ 冷静期必须在**提交锁车帧**这一刻开始算：之后 15 秒内即使人还站着也不
      //   解开，否则「锁完 0.7 秒链路回连 → 立刻又开」会自己打自己。
      if (c == BYD_CMD_LOCK) {
        g_holdUntil = millis() + LOCK_HOLD_MS;
        g_lockSubmitMs = millis();   // 回执新鲜度的基准
        /* ★ v2.66：上锁封闩 —— 从现在到链路真正断开之间，判定层按「已断开」，
           不补解锁、不重复锁。只有下一次重连才恢复解锁资格。 */
        proxNoteLockSent();
      }
      CKP("[PLAN] submit cmd=0x%02X job=%u (%u/%u)\n",
                    c, (unsigned)id, (unsigned)(g_planIdx + 1), (unsigned)g_planN);
      logf("PLAN submit 0x%02X job=%u step=%u/%u",
           c, (unsigned)id, (unsigned)(g_planIdx + 1), (unsigned)g_planN);
      g_planIdx++;
      planSave();   // v1.61：这一步已经交给 ble_key，快照里记下新的下标
    }
  }
}

static void hangTask(void* arg);   // v1.33：定义在文件尾，setup 里要用

void setup() {
  /* ★ 2026-11-30：CPU 固定在 80MHz（原来默认 240）。
     这台设备的时间都花在「等蓝牙事件」上，240MHz 纯属空转：
     BLE 的时序由 40MHz 晶振决定，WiFi 的最低要求就是 80MHz，降到 80 不影响
     连接质量和控车时延，静态电流却实打实少一截。
     配网页 / OTA 走 80MHz 也就慢一点，1.5MB 固件二十来秒。 */
  setCpuFrequencyMhz(80);
  /* ★ 3.53-c3e：C3 板载 32.768kHz 晶振先开起来起振（S3 空实现） */
  hidClk32kStart();
  /* ★ 3.47：持久日志开机初始化（读 flash 账本，接上上次掉电前的序号）。
     必须在任何 logAdd 之前 —— usbcdcBegin() 第一行就会 logAdd。 */
  logPersistBegin();
  Serial.begin(115200);
  delay(400);
  CKP("\n");
  CKPL("=== CarKey v" CARKEY_FW_VERSION " ===");
  /* ★★★ 3.23：原生 USB（S3）当配置/日志通道。UART0 不动，两边都有输出。 */
  usbcdcBegin();
  /* ★ v1.29：开机先给「连续异常」计数 +1（跑满 60 秒才清零）。
     放在最前面 —— 它只写几个 RTC 变量，不碰任何外设。 */
  bcBootCount();
  CKP("chip=%s cores=%d flash=%uMB cpu=%uMHz heap=%u\n",
                ESP.getChipModel(), ESP.getChipCores(),
                ESP.getFlashChipSize() / (1024 * 1024),
                (unsigned)getCpuFrequencyMhz(), ESP.getFreeHeap());

  cfgBegin();
  /* ★★★ v2.90：开机统计（跨重启、跨掉电累计）。必须在任何射频启动前读 NVS。 */
  bootStatBegin();
  awayInit();          // v1.80：临时下车（纯标志位，不扫描）

  /* ★ v1.61：先接上「上次没发完的计划」，再决定要不要抑制本次开局。
       ① 有剩余步骤  ⇒ 接着发，不抑制
       ② 没有剩余步骤，且复位前手机就是连着的 ⇒ 抑制 60 秒（一发都不发）
       ③ 没有剩余步骤，但开机 5 秒内手机连上 ⇒ 同样抑制（在 loop 里判定）
     真断电上电（POWERON）完全不受影响，正常走近照常解锁。 */
  g_bootSoft = bootIsSoftReset();
  bool rtcValid = (g_pMagic == PLAN_MAGIC);
  bool preLinked = rtcValid && (g_pLink & 1);
  g_bootHadPlan = planRestore();
  if (!g_bootHadPlan && g_bootSoft && preLinked) {
    g_bootSuppressUntil = millis() + BOOT_SUPPRESS_MS;
    logAdd("boot: reset while linked -> suppress 60s");
    traceAdd("BOOT suppress (linked)");
  }
  if (g_pMagic != PLAN_MAGIC) {   // 首次上电：把快照区初始化成有效状态
    g_pMagic = PLAN_MAGIC;
    g_pLink = 0;
    g_pN = 0;
    g_pIdx = 0;
  }
  logf("BOOT soft=%d hadPlan=%d preLink=%d suppress=%us",
       g_bootSoft ? 1 : 0, g_bootHadPlan ? 1 : 0, preLinked ? 1 : 0,
       (unsigned)(g_bootSuppressUntil ? BOOT_SUPPRESS_MS / 1000 : 0));

  /* ★★★ v2.12：setup 每一步留痕（以前崩在 setup 里，面包屑 stage=0 全空）。 */
  bcMark(BC_SRC_MAIN, BCM_BOOT_START);
  bcMark(BC_SRC_MAIN, BCM_BOOT_CFG);

  /* ★★★ v2.12：真身表（IRK）必须在这里读 —— NVS 读 SPI flash，
     必须在任何射频（controller / BLEDevice::init）启动之前完成。
     v2.09 把它放在 hidBegin() 里，等于在蓝牙 controller 运行期关 cache 读 flash。 */
  rpaIrkLoad();

  proxBegin();
  rssiBegin();
  rtrBegin();      // v2.54：信号轨迹（示波器）缓冲；默认不开采，App 点了才开始
  bctlBegin();
  bcMark(BC_SRC_MAIN, BCM_BOOT_BT);
  hidBtPreInit();  // v1.63：controller init 时写入 modem sleep 配置，必须在 bleBegin 之前
  bleBegin();
  bcMark(BC_SRC_MAIN, BCM_BOOT_HID);
  hidBegin();      // 必须排在 bleBegin 之后：共用同一个 BLEDevice/BLE 协议栈
  authWinBegin();  // v1.51：BOOT 键 + 指示灯（认证窗口）
  bcMark(BC_SRC_MAIN, BCM_BOOT_READY);
  /* v1.33：卡死看门狗 —— 优先级 6，比主循环(1)和蓝牙任务(1)都高，
     它们哪怕堵死也不会影响这一条每秒醒一次。栈 3072 够它打一行日志。 */
  xTaskCreatePinnedToCore(hangTask, "hangwd", 4096, nullptr, 6, nullptr, 0);

  {
    /* ★ v2.48：把复位原因翻成人话再打一遍。
       以前只有 `boot reason=9` 这种数字，用户反馈「自己重启」时没人知道
       9 是欠压（供电不足）、4 是 panic（代码崩）、6/7 是看门狗。
       同一行里给两个写法，老的解析脚本不用改。 */
    int br = (int)esp_reset_reason();
    const char* bs = "unknown";
    switch (br) {
      case 1:  bs = "poweron";        break;   // 真断电上电
      case 3:  bs = "sw-restart";     break;   // 代码自己 ESP.restart
      case 4:  bs = "PANIC";          break;   // 崩溃，看下一行 PANIC pc=
      case 5:  bs = "int-wdt";        break;
      case 6:  bs = "task-wdt";       break;
      case 7:  bs = "wdt";            break;
      case 8:  bs = "deepsleep";      break;
      case 9:  bs = "BROWNOUT-供电";  break;   // 电压瞬间掉下去，最常见
      case 12: bs = "sdio";           break;
      case 14: bs = "ext-pin";        break;
      default: break;
    }
    logf("boot reason=%d(%s) heap=%u cpu=%u", br, bs, ESP.getFreeHeap(),
         (unsigned)getCpuFrequencyMhz());
  }
  /* ★ 3.21：先把版本打进日志。以前版本只在串口（CKPL）里，导出的日志认不出
     这一包到底是哪一版 —— 12-12 1921 那份 7.8 秒日志就是靠 `per=500ms`
     反推的，多绕了一层。发版只改 version.h，这里跟着变。 */
  logf("fw v%s", CARKEY_FW_VERSION);
  /* ★★★ v2.90：累计次数（跨掉电，存在 NVS）。用户排查时一眼看出这台机器
     是「一直正常断电」还是「反复崩/反复卡死」。lu = 上一轮活了多少秒。 */
  bootStatLog();
  /* ★★★ v1.29：上一轮死在哪一步。
     last= 阶段号（见 logbuf.h 的 BC_*），heap=那一刻剩多少堆，
     ms=那一刻开机多久，streak=连续几次没活过一分钟。
     只要这里是 last=13 heap=xxxx ms=5400 streak=2 这种，就能直接对上代码。 */
  logf("LAST stage=%u heap=%u ms=%u streak=%u",
       (unsigned)bcLastStage(), (unsigned)bcLastHeap(),
       (unsigned)bcLastMs(), (unsigned)bcCrashStreak());
  /* ★ v2.15：上一轮 panic 的现场（PC / 异常类型 / 任务名 / 原因原文）。
     pc 是出错指令地址，拿 firmware.elf 的 addr2line 直接落到函数行。 */
  panicSavePrint();
  badqPrint();          // ★ 3.02：非法队列句柄现场（比崩溃更早一步的证据）
  /* ★ v1.30：最后 16 个动作，跨任务混排。看到的是「复位前那一刻各任务在干什么」，
     而不是只有一个不知道谁写的 stage 号。 */
  bcRingPrint();
  /* ★ v1.31：崩溃现场补充信息
     SOF = 上次是「栈溢出」结束的，后面就是溢出那条任务的名字（空 = 不是溢出）
     GAP = 最后一次蓝牙 GAP 事件编号（能对上 esp_gap_ble_cb_event_t 的枚举）
     HWM = 各类回调自报的栈水位最小值（字节，越接近 0 越危险） */
  logf("SOF=%s GAP=%u", bcSofGet(), (unsigned)bcGapGet());
  {
    String h = bcHwmLine();
    logAdd(h.c_str());
  }
  bcSrcPrint();   // v1.32：四个任务各自的最后一笔（不会被主循环刷掉）
  /* ★ v1.33：上一轮如果是「卡死」而不是崩溃，这一行才有内容。
     a=主循环心跳 b=蓝牙任务心跳 c=卡死被记录时的秒数。 */
  {
    String hh = bcHangLine();
    logAdd(hh.c_str());
  }
  logf("chain acts=0x%02X order=%u gap=%u recheck=%u ustart=%d/%u/%02X legacy=%d",
       cfgLockActs(), (unsigned)cfgLockOrder(), (unsigned)cfgStepGapMs(),
       (unsigned)cfgLockRecheckSec(), cfgUnlockStart() ? 1 : 0,
       (unsigned)cfgUnlockStartMs(), cfgStartCmd(), cfgLegacy() ? 1 : 0);
  /* ★ v2.33：把「保持长连接」当前存储值打到开机日志里。
     以前只有 App 写入那一刻才打 cfg linkHold=x，开机根本看不到现值，
     用户问「我到底开没开」只能靠行为猜。 */
  logf("boot linkHold=%d holdSess=1", cfgLinkHold() ? 1 : 0);
  logAdd("READY");
  planStatusCacheRefresh();   // v1.30：先把缓存填上，手机连上来立刻能读到
  CKPL("=== READY ===");
}

/* ── 发射功率（v1.56：统一一个档，取消「在场/不在场」自动切换）────────
   这一档现在就是唯一的「距离旋钮」：连接、广播、扫描、车机链路全用它。
   不再按 present 自动升降 —— 用户要调多远就调多远，行为必须可预期。 */


/* ── v1.46：热点按键已删除 ──────────────────────────────────────────
   用户口径 2026-12-02：「WiFi 彻底删除」。
   以前 BOOT 长按 2 秒开关热点，现在整块 WiFi（AP、射频、HTTP 服务）都不存在了，
   按键没有任何可做的事，连 GPIO0 也不再采样（少一条读引脚的开销）。
   配置 / 日志 / 刷固件全部走 BLE 控制通道（blectl）。 */

/* ★ v1.81：LEAVE 之后正在等 500ms 接收窗结果 */
static bool g_leaveProbe = false;

void loop() {
  /* ★ v1.32：先清延迟日志。
     蓝牙回调里不再做格式化（那里只剩 320 字节栈），只塞记录；
     每 5ms 在这里统一打印，用户看到的日志内容和以前完全一样。 */
  logDrain();
  logPersistTick();        // 3.47：有脏才写；把新日志追加进 flash 账本（断电不丢）
  usbcdcLoop();           // 3.23：USB 日志镜像 + 串口命令（Q:/P:/H: 同一套）
  bcLiveTick(0);          // v1.33：主循环心跳（卡死检测用）

  /* ★★★ 3.21：静默心跳。日志里安静超过 12 秒就补一行「主循环还活着」的证据：
       beat 时间 st=阶段 h=堆 ph=手机链路 rs=RSSI 回包距今
     1921 那份日志读到 7.8 秒就断，分不清是「BLE 主机卡死」还是「只是没人说话」。
     有了这行：
       · beat 一直在 ⇒ 主循环活着，问题在蓝牙侧（rs 一直涨 = btc_task 不应答）
       · beat 停在某一秒 ⇒ 主循环卡在那个阶段（st 就是阶段号）
     只在安静时打，正常操作时一行都不多。 */
  {
    static uint32_t s_beatAt = 0;
    if (millis() - s_beatAt >= 5000) {
      s_beatAt = millis();
      if (logIdleMs() >= 12000) {
        uint32_t rs = hidRssiNewestAgoMs();
        char rsb[12];
        if (rs == 0xFFFFFFFFUL) strcpy(rsb, "-");
        else snprintf(rsb, sizeof(rsb), "%lu.%lu", (unsigned long)(rs / 1000),
                      (unsigned long)((rs % 1000) / 100));
        logf("beat %us st=%u h=%u ph=%d rs=%s",
             (unsigned)(millis() / 1000), (unsigned)bcLastStage(),
             (unsigned)ESP.getFreeHeap(), (int)hidPhoneConnected(), rsb);
      }
    }
  }

  bcMark(BC_SRC_MAIN, BCM_LOOP);
  bootStatTick();         // v2.90：每 10 秒把 uptime 写进 RTC（不写 flash）
  awayLoop();             // v1.80：只处理临时下车过期
  rssiTick();             // v2.45：RSSI 提前判离（不碰射频，只问控制器）
  rtrTick();              // v2.54：90ms 信号轨迹（只在示波器开启时写）
  proxLoop();
  bcMark(BC_SRC_MAIN, BCM_WIFI_LOOP);
  bctlLoop();             // v1.46：BLE 控制通道（配置/日志）
  authWinTick();          // v1.51：BOOT 键采样 + 红绿灯（认证窗口）
  bcMark(BC_SRC_MAIN, BCM_WEB_LOOP);
  bleLoop();
  bcMark(BC_SRC_MAIN, BCM_BLE_LOOP);
  hidLoop();
  bcMark(BC_SRC_MAIN, BCM_HID_LOOP);

  /* ★ v1.30：状态字串在主循环算好，蓝牙读回调只取缓存
     （读回调跑在 3KB 栈的协议栈任务里，算不动 planStatusText） */
  static uint32_t g_statusCacheMs = 0;
  if (millis() - g_statusCacheMs > 400) {
    g_statusCacheMs = millis();
    planStatusCacheRefresh();
  }

  int evt = proxTakeEvent();
  bcMark(BC_SRC_MAIN, BCM_EVT_TAKE);

  /* ★ v1.39：记下「本次开机的第一条可信手机链路」是第几秒连上的。
     ★ v1.61：这也是规则③的判据 —— 软复位后 5 秒内就连上，说明手机本来就在
       旁边，本次开局不开任何指令；5 秒之后才连上，当作真的刚走过来，正常解锁。 */
  if (!g_linkUpAtBoot && hidPhoneConnected()) {
    g_linkUpAtBoot = millis();
    logf("link up at boot %ums", (unsigned)g_linkUpAtBoot);
    if (g_bootSoft && !g_bootHadPlan && g_bootSuppressUntil == 0
        && g_linkUpAtBoot <= 5000) {
      g_bootSuppressUntil = millis() + BOOT_SUPPRESS_MS;
      logAdd("boot: link<=5s -> suppress 60s");
      traceAdd("BOOT suppress (5s)");
    }
  }
  /* 每 200ms 记一次「此刻手机在不在」。下次重启后靠它判规则②。 */
  {
    static uint32_t lastLinkMs = 0;
    if (millis() - lastLinkMs > 200) {
      lastLinkMs = millis();
      uint8_t nowLink = hidPhoneConnected() ? 1 : 0;
      g_pLink = nowLink;   // 只给「复位前手机是否连着」用（见 setup 的 preLinked）
    }
  }

  if (evt == PROX_EVT_ARRIVE) {
    CKPL("[SM] ARRIVE");
    awayClear("arrive");
    // 联动必须留痕：否则导出的日志里只有「leave win」，看不出到底触没触发
    logf("SM ARRIVE unlockEn=%d", (int)g_cfg.unlockEn);
    traceAdd("ARRIVE link=%us en=%d", (unsigned)proxLinkUpSec(),
             (int)g_cfg.unlockEn);
    if (!proxUnlockArmed()) {
      /* ★ v2.66：事件可能在「上锁封闩」之前就已入队，消费时再核一次 ——
         封闩期间任何到达都不许变成解锁。 */
      logAdd("ARRIVE dropped: lock sealed");
      traceAdd("ARRIVE -> sealed");
    } else if (g_bootSuppressUntil && millis() < g_bootSuppressUntil) {
      /* ★ v1.61：重启前手机就连着、或重启后 5 秒内连上 ⇒ 本次开局不发任何指令。
         窗口内只记日志，窗口一过恢复正常（不影响真正的走近解锁）。 */
      logf("ARRIVE suppress left=%us", (unsigned)((g_bootSuppressUntil - millis()) / 1000));
      traceAdd("ARRIVE -> boot-suppress");
    } else if (!g_cfg.unlockEn) {
      // 关着就不动作
      traceAdd("ARRIVE -> off");
    } else if (millis() < g_holdUntil &&
               (proxSinceLeaveMs() == 0xFFFFFFFFUL || proxSinceLeaveMs() < ARRIVE_HOLD_MS)) {
      // ★ 刚上完锁的冷静期：先记下来，等冷静期过了人还在再补解锁，
      //   防止「锁完 0.7 秒链路回连 → 立刻又开」这种自己打自己。
      //
      //   ★ v2.51：这里原来判「手机链路掉了多久」，而 RSSI 判离**故意不断链路**
      //   （见 prox.cpp 顶部：断链会把两条 HID 一起带走）。所以按距离锁车时，
      //   手机链路根本不会掉 → 这个例外条件永远为真 → 冷静期从来没生效过：
      //   1209-0624 日志 `LEAVE 144.7 → lock 146.1 → rssi BACK 146.7
      //   → ARRIVE 151.7 → unlock 151.8`，锁完 5.6 秒自己开。
      //   改判「这次离开持续了多久」：离开不满一个冷静期 = 抖动/误判，压住；
      //   真走开几十秒再回来，才让它立刻解锁（g_leaveDropMs 是很久以前）。
      g_holdPend = true;
      logAdd("ARRIVE hold");
      traceAdd("ARRIVE -> hold %us", (unsigned)((g_holdUntil - millis()) / 1000));
      logf("ARRIVE hold gone=%ums left=%us",
           (unsigned)(proxSinceLeaveMs() == 0xFFFFFFFFUL ? 0 : proxSinceLeaveMs()),
           (unsigned)((g_holdUntil - millis()) / 1000));
    } else if (!planIdle()) {
      // 上一条链还在跑（典型：刚离开锁完又回头）—— 别把锁车链打断，等它跑完再说
      g_holdPend = true;
      logAdd("ARRIVE busy");
      traceAdd("ARRIVE -> busy");
    } else {
      planArrive();
    }
  } else if (evt == PROX_EVT_LEAVE) {
    CKPL("[SM] LEAVE");
    /* ★ v1.61：LEAVE 不抑制 —— 抑制只针对「解锁」（误解锁才是危险动作）。
       漏锁会留下没锁的车，所以上锁照发；人真在车里时链路不会断满 15 秒，
       这条几乎不会被误触发。 */
    logf("SM LEAVE lockEn=%d sup=%d", (int)g_cfg.lockEn,
         (g_bootSuppressUntil && millis() < g_bootSuppressUntil) ? 1 : 0);
    traceAdd("LEAVE en=%d", (int)g_cfg.lockEn);
    if (g_cfg.lockEn) {
      g_holdPend = false;
      if (awayFlagActive()) {
        /* App 标志通道：不占射频，直接用 */
        if (awayMode() == AWAY_MODE_LOCK_OK) {
          logf("LEAVE -> away(flag): lock only left=%us", (unsigned)awayLeftSec());
          traceAdd("LEAVE -> away lock-only");
          planLeaveMode(true);
        } else {
          logf("LEAVE -> away(flag) skip left=%us", (unsigned)awayLeftSec());
          traceAdd("LEAVE -> away skip");
        }
      } else if (awayCapable()) {
        /* ★ v1.81：车机在广播吗？开 500ms 窗听一下，听完再决定。 */
        awayProbeBegin();
        g_leaveProbe = true;
        logAdd("LEAVE -> probe");
        traceAdd("LEAVE -> probe");
      } else {
        logAdd("LEAVE -> lock");
        traceAdd("LEAVE -> lock");
        planLeave();
      }
    }
  }

  /* ★ v1.41：拉门上电 / 踩刹车上电已整体删除（连同车机状态帧订阅）。
     这台设备只做两件事：靠近解锁（可带上电、闪灯）、远离锁车（联动链）。 */

  // 冷静期到点：人还站在车边就补这次解锁（覆盖「锁完马上回头」）
  bool suppressNow = (g_bootSuppressUntil && millis() < g_bootSuppressUntil);
  if (g_holdPend && millis() >= g_holdUntil && planIdle()) {
    /* 上锁闩/冷静期还在就不补解锁（上车路过不等于要开门）。 */
    if (proxHeld() || suppressNow) {
      g_holdUntil = millis() + 3000;
      if (suppressNow) { g_holdPend = false; logAdd("hold over -> boot-suppress"); }
    } else {
      g_holdPend = false;
      /* v1.56：判据只剩一条 —— 此刻链路还在。presence 本身就是「链路连续
         在线」，没有旧读数这回事，不需要再验「新鲜/够近」。
         ★ v2.66：再加一道上锁封闩 —— 上锁后没断过链，禁止走这条路补解锁。 */
      if (proxPresent() && proxUnlockArmed() && g_cfg.unlockEn) {
        planArrive();
        logf("hold over -> unlock link=%us", (unsigned)proxLinkUpSec());
      } else {
        logf("hold over -> drop present=%d", (int)proxPresent());
      }
    }
  }

  /* ★ v1.81：离开前的 500ms 接收窗。命中/超时才往下走，且此刻扫描已经停干净。 */
  if (g_leaveProbe) {
    int r = awayProbePoll();
    if (r != AWAY_PROBE_RUN) {
      g_leaveProbe = false;
      if (r == AWAY_PROBE_HIT) {
        if (awayMode() == AWAY_MODE_LOCK_OK) {
          logf("LEAVE -> away HIT: lock only left=%us", (unsigned)awayLeftSec());
          traceAdd("LEAVE -> away lock-only");
          planLeaveMode(true);
        } else {
          logf("LEAVE -> away HIT skip left=%us", (unsigned)awayLeftSec());
          traceAdd("LEAVE -> away skip");
        }
      } else if (r == AWAY_PROBE_ABORT) {
        /* ★ v2.35：手机 0.5 秒内又连回来 = 刚才那次「离开」是误判。
           以前只把锁车压下去，presence 还是 false，2 秒后 app 又发一次
           ARRIVE ⇒ 车自己解锁。这里必须把在场状态一起恢复。 */
        proxCancelLeave();
        logAdd("LEAVE -> probe abort (phone back)");
        traceAdd("LEAVE -> probe abort");
      } else {
        logAdd("LEAVE -> lock");
        traceAdd("LEAVE -> lock");
        planLeave();
      }
    }
  }

  planTick();

  /* ★ v1.56：车控链执行期间冻结判定。
     冻结的作用：连车机/认证要占射频，手机链路可能丢几个连接事件 —— 不冻结
     就会被判成「人走了」，操作完立刻锁车。释放时计时基准重置到当前。

     ★★★ v1.62（2026-12-03 21:14「反复解锁锁车」）：
     原来这里在链一结束就 bleReleaseLink()，主动断开车机链路。实测（1203 日志）
     这个动作会在 100ms 内把**手机那条 HID 连接一起带走**：

       215.6 PLAN chain done
       215.7 phone gone EE:F6  r=0x16   ← 车机
       215.7 phone gone 60:83  r=0x16   ← 手机（4 秒前刚连上）
       215.7 link down -> 5s 后 LEAVE -> 锁车 -> 重连 -> ARRIVE -> 解锁 -> 又断

     三次解锁/锁车循环全部卡在同一点；而 30~97 秒那段没有控车，链路稳定 86 秒。
     所以「省一条空闲车机链路」的电，换来的是整条在场判定被反复打断，不值。
     现在不再主动断，交给 keepIdleMs 超时回收（见 ble_key.cpp）。 */
  /* ════ v1.99：车机链路「用完就丢」+ 判定保护窗 ═════════════════════
     用户 2026-12-06：「一直占用的话，官方 App 遥控车辆就用不了了，
     我们不能保持占用，用完就丢」。

     时机：一条动作链（含锁车复核）跑完 → 等 400ms 收干净晚到的 0x24 回执
          → 主动断开车机那条 key 通道，把连接让出去。
     保护：断开那一刻手机链路还在，就冻结判定最多 12 秒，等手机回来。
          断开可能把手机一起带走（v1.62 现场就是这么死的）。手机回来并稳定
          1.5 秒 → 结束保护，判定继续，不补 LEAVE、不重复 ARRIVE。
     兜底：断开后 1.5 秒手机链路仍不在 → 判「断开连坐」→ 写 NVS 关掉本功能
          （本次装机永久生效，重启也不再试），立刻把车机链路拉回来，退回
          v1.62 的保持模式。宁可占着，也不能把 iOS 那种掉线不自动回连的
          手机彻底废掉。 */
  {
    static bool lastIdle = true;
    static uint32_t lastJob = 0;
    bool idleNow = planIdle();
    if (idleNow && !lastIdle) g_relAt = millis() + 400;   // 链刚跑完，排一次
    lastIdle = idleNow;
    /* 手动单发（App 点按钮 / 网页测试 / 临时下车指令）不走 plan，链不会变忙，
       只能靠「job 编号变了」来发现。否则这条路径连上车机后就一直挂着。 */
    uint32_t jid = bleLastJobId();
    if (jid && jid != lastJob) {
      lastJob = jid;
      if (idleNow) g_relAt = millis() + 400;
    }

    /* ★ v2.30：App 打开「保持长连接」→ 动作链跑完也不断车机链路。
       目的：解锁/锁车帧直接走热链路（约 70ms），省掉每次重连 + 认证的 1~3 秒。
       代价：占着车机的蓝牙名额，官方 App / 遥控泊车可能连不进来 —— 用户手动开关。 */
    if (g_relAt && (int32_t)(millis() - g_relAt) >= 0 && !cfgLinkHold()) {
      if (!idleNow || !bleLinked()) {
        g_relAt = 0;
      } else if (hidPhoneConnected()) {
        /* ★★★ 3.48/3.51（用户 12-15「断开只有两种情况：人走远、手机点临时遥控泊车」）：
           手机还在旁边就不断车机链路，保持热链；只有人走远（手机链没了）或
           PAUSE 让位（bleLinkPause→keepTick keepDrop）才断。 */
        g_relAt = 0;
        logAdd("rel keep (phone on)");
      } else {
        bool phoneWas = hidPhoneConnected();
        if (bleReleaseLink()) {
          g_relAt = 0;
          logf("rel drop car link phone=%d", (int)phoneWas);
          if (phoneWas) {
            g_relDropMs = millis();
            /* ★ 保护窗 12s → 1.5s：原来的 12 秒会在每次控车后把「断链计时」整段冻结，
               人走开后还要再等 12 + leaveSec 才锁车 —— 这是锁车变慢的直接原因。
               现在只兜住「断开车机把手机一起带走」那一下，1.5 秒内手机没回来
               就重新起算，人真走了最多多等 1.5 秒。 */
            g_guardEnd = g_relDropMs + 1500;
            g_phoneBack = 0;
          }
        } else {
          g_relAt = millis() + 300;      // 正忙（发帧/排队），下一拍再试
        }
      }
    }

    if (g_guardEnd) {
      if (hidPhoneConnected()) {
        if (!g_phoneBack) g_phoneBack = millis();
        else if (millis() - g_phoneBack >= 1500) {
          logf("rel phone back %lums", (unsigned long)(millis() - g_relDropMs));
          g_guardEnd = 0; g_phoneBack = 0; g_relDropMs = 0;
        }
      } else {
        g_phoneBack = 0;
        /* v2.06：删掉「断开把手机带走 → 写 NVS 关掉本功能 → 拉回车机链路」的自动降级。
           它一旦写死就永久回到长期保持（1731 日志 car=1 挂 8 分钟就是它造成的）。 */
      }
      if (g_guardEnd && (int32_t)(millis() - g_guardEnd) >= 0) {
        logAdd("rel guard timeout");
        g_guardEnd = 0; g_phoneBack = 0; g_relDropMs = 0;
      }
    }
  }

  {
    static bool lastHold = false;
    bool holdWant = !planIdle() || g_guardEnd != 0;
    if (holdWant != lastHold) {
      lastHold = holdWant;
      proxSetHold(holdWant);
    }
  }
  bcMark(BC_SRC_MAIN, BCM_PLAN_TICK);

  if (millis() - g_lastBeat > 30000) {
    g_lastBeat = millis();
    bcMark(BC_SRC_MAIN, BCM_HB);
    // 心跳带上决策状态：拔掉串口之后，网页「查看日志」也能看出它当时在想什么
    /* ★ v1.29：心跳带上空闲堆与最小堆。
       如果是「跑一会儿堆被吃光」导致的 panic，minh 那一列会先掉到很低。
       minh 只增不减（ESP.getMinFreeHeap），是整段开机过程的最低水位。 */
    logf("HB p=%d lv=%d lk=%u pl=%d/%d car=%d c=%d h=%u minh=%u adv=%d/%u cfg=%d",
         (int)proxPresent(), (int)proxLeaving(), (unsigned)proxLinkUpSec(),
         (int)g_planTag, (int)g_planIdx, (int)bleLinked(), hidPeerCount(),
         (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(),
         (int)hidAdvOn(), (unsigned)hidAdvFailCnt(), (int)hidCfgFast());
    CKP("[HB] heap=%u present=%d link=%us peers=%d\n",
                  ESP.getFreeHeap(), proxPresent(), (unsigned)proxLinkUpSec(), hidPeerCount());
    /* ★ v1.30：三条关键任务的栈水位（剩余字节，越接近 0 越危险）。
       panic 如果是栈溢出，这里会先掉到几百字节以内 —— 这是不用串口也能看出来的唯一证据。
       btc = 蓝牙协议栈回调任务（栈只有 3072，我们的读/写/扫描回调都跑在它上面）。 */
    {
      TaskHandle_t hb = xTaskGetHandle("blejob");
      TaskHandle_t ht = xTaskGetHandle("BTC_TASK");   // v1.55：IDF 4.4 里叫 BTC_TASK，之前写成小写一直是 0
      TaskHandle_t hl = xTaskGetHandle("loopTask");
      logf("HW loop=%u btc=%u ble=%u",
           (unsigned)(hl ? uxTaskGetStackHighWaterMark(hl) : 0),
           (unsigned)(ht ? uxTaskGetStackHighWaterMark(ht) : 0),
           (unsigned)(hb ? uxTaskGetStackHighWaterMark(hb) : 0));
      /* v1.31：这条才是真管用的 —— 每类回调自己量的栈水位（不依赖任务名） */
      bcHwmAuto(0);
      {
        String h = bcHwmLine();
        logAdd(h.c_str());
      }
    }
    /* 活过第一个心跳（30 秒）就算「站住了」，把连续崩溃计数清零。
       取 30 秒而不是 60：崩溃现场都在 5~6 秒，30 秒足够区分。 */
    if (bcCrashStreak() != 0) bcCleanBoot();
  }

  /* v1.31：标一下「主循环要睡 5ms 了」。如果崩溃现场最后一条是 M:sleep，
     说明崩的是别的任务（主循环当时什么都没在做）。 */
  bcMark(BC_SRC_MAIN, BCM_SLEEP);
  delay(5);
}

String planStatusText() {
  char l[200];
  uint32_t holdLeft = (int32_t)(g_holdUntil - millis()) > 0
                          ? (g_holdUntil - millis()) / 1000
                          : 0;
  /* ★ v1.24：末尾两个字段给 App 换算时间 ——
       up = 当前开机秒（App 读到这一刻的手机时间减去它 = 开机零点）
       e  = 环里最新一条事件的序号（App 用来判断"有没有新东西"，不必逐行比文本）
     ★ v1.56：br/ba/n/f 四个信号字段删除（不再获取任何信号值），
       换成 lk= 链路已在线秒数、st= 解锁稳定时间、lv= 离开窗。 */
  snprintf(l, sizeof(l),
           "v=1.56 p=%d lv=%d lk=%u st=%u win=%u hold=%u pl=%d/%d/%d car=%d c=%d b=%d k=%s up=%u e=%u",
           (int)proxPresent(), (int)proxLeaving(), (unsigned)proxLinkUpSec(),
           (unsigned)cfgUnlockStabSec(), (unsigned)cfgLeaveSec(), (unsigned)holdLeft,
           (int)g_planTag, (int)g_planIdx, (int)g_planN,
           (int)bleLinked(), hidPeerCount(), hidBonds(), hidKeysHex().c_str(),
           (unsigned)(millis() / 1000), (unsigned)g_traceNext - 1);
  String out(l);

  /* ★★ v1.25 关键修复（用户 2026-12-01「你可能做了，但是没有显示」）★
     ────────────────────────────────────────────────────────────────────
     旧写法是「超过 460 字节就从尾部截」(`substring(len-460)`)。头行 + 10 条
     踪迹实测约 470~520 字节，一超就把**头行**（含 up= e=）切掉了 ——
     App 拿不到 up= 就按「旧固件、宁可不标」整帧跳过，于是波形上一根动作线
     都不出现，看着就像功能没做。

     现在改成：头行无条件保留，只从**最旧的**踪迹往回裁，总长压在 460 以内
     （MTU 517 → 单次读 514 字节，留 50 字节余量）。宁可少两条旧踪迹，
     也不能丢头行。 */
  const int BUDGET = 460;
  String lines[TRACE_LINES];
  int cnt = 0;
  for (uint8_t k = 0; k < g_traceN && cnt < TRACE_LINES; k++) {
    uint8_t i = (g_traceHead + TRACE_LINES - g_traceN + k) % TRACE_LINES;
    char line[96];
    snprintf(line, sizeof(line), "#%u@%u %s",
             (unsigned)g_traceSeq[i], (unsigned)(g_traceMs[i] / 1000), g_trace[i]);
    lines[cnt++] = String(line);
  }
  int budget = BUDGET - (int)out.length();
  int from = cnt;                       // 从最新一条往回装
  while (from > 0) {
    int need = (int)lines[from - 1].length() + 1;
    if (need > budget) break;
    budget -= need;
    from--;
  }
  for (int k = from; k < cnt; k++) {
    out += '\n';
    out += lines[k];
  }
  return out;
}

/* ★★★ v1.30：配置特征读回调的缓存副本（详见 plan.h 的注释）
   主循环每 400ms 刷一次；蓝牙回调里只 memcpy，不再跑 planStatusText。 */
static char g_statusCache[480] = {0};

void planStatusCacheRefresh() {
  String s = planStatusText();
  size_t n = s.length();
  if (n > sizeof(g_statusCache) - 1) n = sizeof(g_statusCache) - 1;
  memcpy(g_statusCache, s.c_str(), n);
  g_statusCache[n] = 0;
}

const char* planStatusCached() { return g_statusCache; }

/* ══════════════════════════════════════════════════════════════════════
   ★★★ v1.33：卡死看门狗（只管「谁不动了」，不碰控车逻辑）
   ─────────────────────────────────────────────────────────────────────
   为什么需要它：21:22 那份日志的上一轮是 `boot reason=7`（看门狗复位），
   但 38 秒里一个面包屑都没有 —— 崩溃和卡死的区别就在这。
   卡死时主循环不转，App 那边就永远是「已连接但什么都不响应」，用户只能断电。
   这里每秒看一次两个心跳：主循环 10 秒不动、蓝牙任务 20 秒不动 ⇒ 记名，
   再等 20 秒还不恢复 ⇒ 主动重启（比等看门狗快，而且下次开机带原因）。
   阈值说明：蓝牙任务一次完整控车链（连接 2.5s + 认证 3s + 回执 3s，含重试）
   实测 5~8 秒，给到 20 秒不会误判。空闲时任务每 0.5 秒跳一次心跳。
   ══════════════════════════════════════════════════════════════════════ */
static void hangTask(void*) {
  uint32_t lastMain = 0, lastJob = 0;
  int stallMain = 0, stallJob = 0;
  bool notedMain = false, notedJob = false;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    uint32_t a = bcLiveGet(0), b = bcLiveGet(1);
    if (a == lastMain) { if (stallMain < 600) stallMain++; } else { lastMain = a; stallMain = 0; notedMain = false; }
    if (b == lastJob)  { if (stallJob  < 600) stallJob++;  } else { lastJob  = b; stallJob  = 0; notedJob  = false; }

    if (!notedMain && stallMain >= 10) {
      notedMain = true;
      logf("HANG main stalled %ds", stallMain);
      bcHangSet(0, a, b, (uint32_t)(millis() / 1000));
    }
    /* ★ v1.56：job 阈值放宽。一条完整的车控链（建链 1.5s + 认证 3s + 多帧
       3s + 重试）合法就能跑到 20 秒以上，按 20 秒判「卡死」会在一半的
       操作里重启设备 —— 用户看到的就是「隔一阵自己重启一次」。
       现在只有真堵死（90 秒一个心跳都没有）才重启，中间只记名不动作。 */
    if (!notedJob && stallJob >= 45) {
      notedJob = true;
      logf("HANG job stalled %ds", stallJob);
      bcHangSet(1, a, b, (uint32_t)(millis() / 1000));
    }
    /* 主循环 40 秒不动 = 真的死了（它每秒必跳一次），照旧重启。
       重启后日志第一段会有 HANG=main/job，能直接看出是卡在哪条任务。 */
    if (stallMain >= 40 || stallJob >= 90) {
      logAdd("HANG too long -> restart");
      delay(50);
      ESP.restart();
    }
  }
}

/* ══════════════════════════════════════════════════════════════════════
   ★ v1.31：接管 FreeRTOS 的栈溢出钩子（libfreertos.a 里它是 weak，我们覆盖）
   ─────────────────────────────────────────────────────────────────────
   栈溢出这一类 panic，ESP-IDF 只会往串口打一行「A stack overflow in task X」，
   用户不接串口就永远看不到。这里在复位之前先把任务名写进 RTC，
   下次开机日志第一段就会多出 `SOF=<任务名>`，一眼就知道是谁溢出的。
   ══════════════════════════════════════════════════════════════════════ */
extern "C" void vApplicationStackOverflowHook(TaskHandle_t xTask, char* pcTaskName) {
  (void)xTask;
  bcSofName(pcTaskName);
  abort();   // 交给 panic 处理器复位；RTC 里已经有任务名了
}
