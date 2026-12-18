#include "rssi.h"
#include "cfg.h"
#include "hid_phone.h"
#include "logbuf.h"
#include "rssitrace.h"
#include "tmstage.h"
#include "ble_key.h"

/* ══════════════════════════════════════════════════════════════════════
   采样与平滑参数（写死，不给界面 —— 旋钮只留「档位」一个）
   ══════════════════════════════════════════════════════════════════════ */
/* ★ v2.48：400 → 1000。
   读 RSSI 走的是 esp_ble_gap_read_rssi，每问一次都要在 btc_task（蓝牙协议栈
   任务）里排一条命令并回调。实测 btc_task 的栈水位最低只剩 684 字节
   （日志 HWM btc=684），历史上两次崩溃（v2.20/v2.21）都是这个任务栈溢出。
   2.5Hz × 多条链路 = 每秒十来次进那个任务，纯属自己加风险。
   判离窗口是秒级（leaveSec 通常 10~15 秒），1Hz 刚好 5 个样本满窗，
   再快没有任何判定收益。 */
#define RSSI_ASK_MS      1000     // 1Hz 问一次控制器；链路层动作，不产生应用层数据
/* ★★★ 3.40：临界区提速（照 2.57 的「只在需要的窗口提速」做法）。
   1Hz 在「人已经进到判定范围」时不够用：走上来的最后两米只值 6~10dB，
   1Hz 一秒才一个点，只能靠后面「稳满 ustab 秒」硬等。
   现在只在读数离两条线任一侧 10dB 以内时提到 4Hz（250ms），
   其余（贴着脸 -40、或在几十米外 -100）继续 1Hz —— 那时提速没有任何收益，
   只会白进 btc_task（那个任务栈历史上两次被踩穿）。
   有链路还在加密（SMP）时一律不许提速：3.08 那次就是把握手包饿死了。 */
#define RSSI_ASK_FAST_MS 250
#define RSSI_CRIT_DB     10       // 距判定线多少 dB 以内算「临界」
#define RSSI_WIN         4        // 每条链路自己的窗口（4 点 @1Hz = 4 秒，与常见判离窗口对齐）
#define RSSI_STALE_MS    4000     // 超过 4 秒没更新 = 陈旧值，不采信（slave latency 会给旧值）
#define RSSI_MIN_SAMP    3        // 每条链路至少 3 个**有效**样本才允许判定
#define RSSI_MAX_C       4        // 和 HID_MAX_PEER 同量级
/* ★ v2.53：固定回差（先 16dB 后 4dB）整个删掉。
   电平回差是个和用户填的值无关的魔数：阈值 -70 时解锁线自动变 -66，
   而手机塞兜里站在车边恰好读到 -67 —— 落在两条线中间，判不了离也解不了锁，
   现场表现就是「人站在车边不开门」。回差值和人体遮挡（10~20dB）、
   环境、功率都不挂钩，调它只能靠猜。
   防抖不需要电平回差：锁要求连续弱满 leaveSec 秒，开要求连续强满
   ustab 秒，时间本身就是滞回。信号在阈值上下抖时，「连续 N 秒」不可能成立。
   所以现在锁和解用同一个数：≤ thr 算弱，> thr 算近。 */
#define RSSI_HOLD_LOG_MS 30000    // 判离后还没满足解闩条件时，每 30 秒说一次进度

/* ★ v2.59：断信号恢复冷静期（用户 2026-12-09 定）
   ──────────────────────────────────────────────────────────────────────
   用户口径：
     · 10 秒无信号之后第一次有信号 → 接下来 15 秒不做「上锁」动作
     · 上锁动作后 15 秒内 → 不做「解锁」动作（这条早已存在：main.cpp LOCK_HOLD_MS）
   为什么只挡上锁、不挡解锁：恢复后的第一批样本恰恰是「刚建链、功率还没爬上来」
   的最差值，拿它累计 weakSince 会把「人还在旁边」判成走远。而解锁必须过
   rssiNear 的稳定闸门，本来就是宁可慢不可错，不需要再压。
   为什么是「恢复后 15 秒」而不是「不判」：15 秒里样本照记、中位数照算、
   解闩照走，只是 weakSince 归零 —— 人真走了，冷静期一过重新累计 15 秒照样锁，
   不会漏锁；人在旁边则因为一直弱不下去，永远不锁。
   代价（必须说清）：最坏情况下锁车会推迟 leaveSec + 15 秒。
   ────────────────────────────────────────────────────────────────────── */
#define RSSI_GAP_TRIG_MS 10000    // 距上一个有效样本 >= 10 秒 = 「无信号」
#define RSSI_CALM_MS     15000    // 恢复后 15 秒内不累计判离

/* ★ 监督修正（P3-1）：每条链路一个槽，各有自己的窗口和闩锁。
   上一版所有链路共用一个 5 样本窗口，两条链路两个信号簇时中位数在簇间跳 ——
   正是本文件开头写的 v1.56 老坑。 */
struct RSlot {
  uint16_t conn;
  bool     used;
  bool     away;        // 这条链路的闩锁：已判离
  int8_t   win[RSSI_WIN];
  uint8_t  n, idx;
  int      med;
  int      top;         // ★ 3.40：窗内上包络（75 分位），只给「走近解锁」用
  int      latchMed;    // 置闩锁那一刻的中位数（只进日志/status，不参与恢复判定）
  uint32_t weakSince;   // 连续弱的起点
  uint32_t okSince;     // 连续「够近」的起点（解闩锁用）
  uint32_t nearSince;   // ★ v2.52：连续「够近」的起点（走近解锁闸门用，和闩锁无关）
  uint32_t lastPushMs;  // 最近一次拿到**新**有效样本的时刻（陈旧判定用）
  uint32_t awayAt;      // 置闩锁的时刻（只用于诊断日志）
  uint32_t holdLogAt;   // 上一条 hold 日志的时刻
};

static RSlot    g_s[RSSI_MAX_C];
static bool     g_away = false;       // 全局：所有可信手机链路都 away
/* ★ v2.50：复位签名从「档位」换成「实际阈值 + 是否手动」。
   手动填值之后档位根本不再参与计算，继续用档位当签名会出现
   「换档了但阈值没变（手动锁死）」→ 清空证据、或反过来「没换档但阈值变了」不清。 */
static int      g_thr = 0x7FFFFFFF;   // 上次生效的上锁阈值（非法初值，保证第一拍就复位）
static int      g_uthr = 0x7FFFFFFF;  // ★ v2.56：上次生效的解锁阈值
static bool     g_man = false;        // 上次是否手动绝对值
static uint32_t g_askMs = 0;
/* ★ v2.59：断信号恢复冷静期
   g_goneAt   : 「所有手机链路都不在」的起点（0 = 现在有链路）
   g_calmUntil: 冷静期截止时刻（0 = 不在冷静期） */
static uint32_t g_goneAt = 0;
static uint32_t g_calmUntil = 0;
static uint32_t g_calmLogAt = 0;

/* ★★★ v2.90：一个计时锚点 —— 只给「耗时统计」用，一个字都不参与判定。
   g_awayAt : 最近一次「全部手机链路都判离」的时刻。
   锁车耗时 = 提交 LOCK 的时刻 − 阈值穿越时刻（见 rssiThrCrossAgoMs）
              含 判离窗(leaveSec) + 计划排队 + 认证/连接。
   「阈值穿越时刻」不另存变量：直接扫各链路的 weakSince（连续弱段起点），
   最后变弱的那条 = 全部变弱的起点。这比单存一个全局值可靠 ——
   某条链路中途被否决/恢复，它的 weakSince 归零，不会留下过期锚点。 */
static uint32_t g_awayAt = 0;
/* ★ v2.62：判离被原始值否决时的日志节流（否则 1Hz 刷屏） */
static uint32_t g_vetoLogAt = 0;

static void calmBegin(uint32_t now, const char* why, uint32_t gapMs) {
  g_calmUntil = now + RSSI_CALM_MS;
  if ((uint32_t)(now - g_calmLogAt) >= 5000) {
    g_calmLogAt = now;
    logf("rssi calm %us (%s gap=%lums)", (unsigned)(RSSI_CALM_MS / 1000), why,
         (unsigned long)gapMs);
  }
}

static bool calmActive(uint32_t now) {
  return g_calmUntil && (int32_t)(g_calmUntil - now) > 0;
}

static void slotClear(RSlot& s) {
  s.used = false; s.conn = 0xFFFF; s.away = false;
  s.n = 0; s.idx = 0; s.med = -127; s.top = -127; s.latchMed = -127;
  s.weakSince = 0; s.okSince = 0; s.nearSince = 0; s.lastPushMs = 0;
  s.awayAt = 0; s.holdLogAt = 0;
}

static void allClear() {
  for (int i = 0; i < RSSI_MAX_C; i++) slotClear(g_s[i]);
  g_away = false;
  g_awayAt = 0;
}

/* ★★★ v2.71：解锁发出 —— 判离证据从这里重新起算。
   2207 日志：141.4 解锁，142.2 就判离（weak=3s）。那 3 秒是解锁前
   「手机在兜里 -85」攒下的，跨过解锁继续算，等于刚开门就够格锁车。
   只清「连续弱 / 已判离」，不清样本窗本身（读数是真的，别假装没读）。 */
void rssiNoteUnlock() {
  for (int i = 0; i < RSSI_MAX_C; i++) {
    RSlot& s = g_s[i];
    if (!s.used) continue;
    s.away = false;
    s.latchMed = -127;
    s.weakSince = 0;
    s.okSince = 0;
    s.nearSince = 0;
    s.holdLogAt = 0;
  }
  g_away = false;
  /* ★ v2.90：解锁后「弱证据」重新起算，判离时刻也清掉 ——
     否则下一次锁车的「超出阈值→锁车」会从上一趟的锚点开始算。 */
  g_awayAt = 0;
}

static RSlot* slotOf(uint16_t conn) {
  for (int i = 0; i < RSSI_MAX_C; i++)
    if (g_s[i].used && g_s[i].conn == conn) return &g_s[i];
  for (int i = 0; i < RSSI_MAX_C; i++)
    if (!g_s[i].used) {
      slotClear(g_s[i]);
      g_s[i].used = true; g_s[i].conn = conn;
      return &g_s[i];
    }
  return nullptr;
}

static int slotMedian(const RSlot& s) {
  if (s.n <= 0) return -127;
  int a[RSSI_WIN];
  for (int i = 0; i < s.n; i++) a[i] = s.win[i];
  for (int i = 1; i < s.n; i++) {                 // 就 5 个，插入排序，别上 qsort
    int v = a[i], j = i - 1;
    while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
    a[j + 1] = v;
  }
  return a[s.n / 2];
}

/* ★★★ 3.40：窗内上包络（75 分位）。
   ── 为什么 ──────────────────────────────────────────────────────────────
   遮挡只会让读数变弱，是单边的：同一个人站在同一个位置，读数可以掉 10~20dB，
   但绝不会比真实距离更强。所以「离多近」这件事该看**上包络**，不是中位数。
   中位数在双峰（-45 / -75 两簇来回切）时会一直在两簇之间跳，
   上包络则始终留在「强的那一簇」上。
   ── 用在哪、不用在哪 ────────────────────────────────────────────────────
   只给 rssiNearOk()（走近解锁的闸门）用。判离/锁车那一侧仍然吃 med ——
   上包络会让「变弱」更难成立 = 锁车变慢，这是用户明确不要的方向。
   两侧各用各的估计量，互不影响。 */
static int slotUpper(const RSlot& s) {
  if (s.n <= 0) return -127;
  int a[RSSI_WIN];
  for (int i = 0; i < s.n; i++) a[i] = s.win[i];
  for (int i = 1; i < s.n; i++) {
    int v = a[i], j = i - 1;
    while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
    a[j + 1] = v;
  }
  /* n=4 → 下标 2（第二大，单个野值顶不掉）；n=3 → 下标 2（三个里最强）。
     4 点窗里要求「至少两个样本强」才算到，和 2.57 的「≥2 票」同口径。 */
  return a[(3 * (int)s.n - 1) / 4];
}

static void slotPush(RSlot& s, int v) {
  /* ★ 监督修正（P0）兜底：非法值在 hid_phone.cpp 的 RSSI 回调里已经挡掉
     （status 失败 / SDK 的 127 哨兵 / 越界），贴脸的正值在那边钳到 0。
     这里绝不能再做钳位 —— 上一版 `if (v > 20) v = 20` 把「读不到」变成
     +20dBm 强信号，等于「没数据 = 人贴着脸」：闩锁期间只要连续两次读失败，
     闩锁就被顶掉，prox 看到链路还在 → 满 stab 秒 → ARRIVE →
     人在几十米外把车解锁。宁可「这一拍没数据」，不可凭空造一个强信号。 */
  if (v > 0 || v < -127) return;
  s.win[s.idx] = (int8_t)v;
  s.idx = (uint8_t)((s.idx + 1) % RSSI_WIN);
  if (s.n < RSSI_WIN) s.n++;
}

void rssiBegin() {
  allClear();
  g_thr = 0x7FFFFFFF;
  g_uthr = 0x7FFFFFFF;
  g_man = false;
  g_askMs = 0;
  g_goneAt = 0;
  g_calmUntil = 0;
  g_calmLogAt = 0;
  logAdd("rssi: lock-dist enabled");
}

bool rssiAway() { return g_away; }

/* ★★★ v2.90：距「上锁阈值被穿越」过了多少毫秒（0xFFFFFFFF = 没有）。
   口径：各手机链路里**最后**一条进入连续弱段的时刻 —— 判离要求全弱，
   最后变弱的那条就是「人真的走远了」的起点。
   已判离但弱计时被清过（恢复冷静期 / 解锁重置）→ 退回判离时刻 g_awayAt。
   只用于统计，不参与任何判定。 */
uint32_t rssiThrCrossAgoMs() {
  uint32_t now = millis(); if (!now) now = 1;
  uint32_t at = 0;
  for (int i = 0; i < RSSI_MAX_C; i++) {
    RSlot& s = g_s[i];
    if (!s.used || !s.weakSince) continue;
    if ((int32_t)(s.weakSince - at) > 0) at = s.weakSince;   // 取最晚那条
  }
  if (!at) at = g_awayAt;
  if (!at) return 0xFFFFFFFFUL;
  return (uint32_t)(now - at);
}

/* ★★★ v2.90：距「判定为离开」过了多少毫秒（0xFFFFFFFF = 没有）。 */
uint32_t rssiAwayAgoMs() {
  if (!g_awayAt) return 0xFFFFFFFFUL;
  uint32_t now = millis(); if (!now) now = 1;
  return (uint32_t)(now - g_awayAt);
}

int rssiMed() {
  int m = -127;
  for (int i = 0; i < RSSI_MAX_C; i++) {
    if (!g_s[i].used || g_s[i].med == -127) continue;
    if (m == -127 || g_s[i].med < m) m = g_s[i].med;      // 报最弱那条
  }
  return m;
}

/* ★ v2.52：走近解锁的闸门。
   ── 为什么要它 ──────────────────────────────────────────────────────
   1209-0811 日志：2451 锁车成功 → 2454 手机侧主动断开 → 2475 另一条链路
   超时 → 2489.5 手机在**十几米外**重新连上 → 2492.1 `ARRIVE link=2039ms`
   → 2492.2 直接发 0x05 解锁 → 2494.2 才读出 `med=-86` → 又判离锁车。
   也就是说：车在十米外被开了，两秒后又锁回去 —— 用户说的「反复上锁解锁」。
   根因是 ARRIVE 只看「链路连续在线 2 秒」。BLE 在 -86dBm 也建得起来，
   「连着」根本不等于「人在旁边」；而判离要连续弱满 leaveSec，
   解锁永远跑在判离前面。

   ── 判据 ────────────────────────────────────────────────────────────
   某条**手机**链路（hidPhoneConnIds 已排除车机）：
     有效样本 >= RSSI_MIN_SAMP、4 秒内有新样本、中位数 >= 解锁阈值，
     并且这个状态已经连续保持 holdMs（= 用户设的「解锁稳定时间」）。
   没有样本 / 样本陈旧一律不算「近」—— 宁可让用户多站 1 秒，也不凭空白开。
   ★ v2.56：改用独立的解锁阈值（cfgRssiUnlockThr），和上锁阈值分开。
     没填过解锁阈值就自动跟随上锁阈值，行为与 v2.53 完全一致。
   ──────────────────────────────────────────────────────────────────── */

/* ★★★ v2.92：「到车边了没有」—— 解锁的上穿闸门（prox 的 ARRIVE 用）。
   开关关闭 ⇒ 恒 true（只看连接，回到 v2.65 口径）。
   开关打开 ⇒ 必须有**一条手机链路**满足全部条件，缺一个都不算：
     · 有效样本 >= RSSI_MIN_SAMP（没证据就不是「到了」）
     · 4 秒内有新样本（陈旧读数不采信）
     · 中位数 >= 解锁线 uthr（真的上穿了，不是刚好卡在线上）
     · 上穿之后连续满「解锁稳定时间」（时间滞回，挡住阈值附近来回抖）
   注意：这里不要求「已判离」—— 人一直在车里没走远时，这个闸门本来就该放行。 */
bool rssiNearOk() {
  int u = cfgRssiUnlockThr();
  if (u == 0) return true;
  uint32_t now = millis(); if (!now) now = 1;
  uint32_t need = (uint32_t)cfgUnlockStabSec() * 1000UL;
  for (int i = 0; i < RSSI_MAX_C; i++) {
    RSlot& s = g_s[i];
    if (!s.used || s.n < RSSI_MIN_SAMP || s.med == -127) continue;
    if (!s.lastPushMs || (uint32_t)(now - s.lastPushMs) > RSSI_STALE_MS) continue;
    /* ★ 3.46：回到**中位数**。3.40/3.45 的上包络（第 2 强）在实车日志里翻车：
       1209-2212 波形 90ms 原始读数呈 -8 / -38 / -70 / -104 四簇乱跳
       （相邻跳变 >20dB 占 23%，-7/-121 超出量程），强簇一段就占 30~80%。
       4 个槽样本里只要撞上 1 个强簇，top 就过解锁线 → 人还在十米外
       (中位 -87) 也被判「到了」。解锁/判离必须看**窗内多数**（中位）。 */
    if (s.med < u) continue;
    if (!s.nearSince || (uint32_t)(now - s.nearSince) < need) continue;
    return true;
  }
  return false;
}

uint32_t rssiWeakSec() {
  if (cfgRssiThr() == 0) return 0;   // 锁车阈值开关关闭 ⇒ 没有「连续弱」这个概念
  uint32_t now = millis(); if (!now) now = 1;
  uint32_t best = 0;
  for (int i = 0; i < RSSI_MAX_C; i++) {
    RSlot& s = g_s[i];
    if (!s.used || !s.weakSince || s.med == -127) continue;
    uint32_t d = (uint32_t)(now - s.weakSince) / 1000;
    if (d > best) best = d;
  }
  return best;
}

void rssiTick() {
  uint32_t now = millis(); if (!now) now = 1;

  /* ── 阈值变了：整套复位（换阈值 = 用户要重新观察，不能带旧证据） ── */
  int thr = cfgRssiThr();
  int uthr = cfgRssiUnlockThr();          // ★ v2.92：解锁线（默认 -80，独立开关）
  bool man = cfgRssiManual();
  if (thr != g_thr || uthr != g_uthr || man != g_man) {
    bool wasAway = g_away;
    g_thr = thr;
    g_uthr = uthr;
    g_man = man;
    allClear();
    g_goneAt = 0;
    g_calmUntil = 0;              // v2.59：换阈值 = 重新观察，冷静期一起清
    if (thr == 0 && wasAway) logAdd("rssi off -> latch clear");
    logf("rssi thr=%d(%d) unlock=%d(%d) manual=%d/%d",
         thr, (int)cfgRssiLockOn(), uthr, (int)cfgRssiUnlockOn(),
         (int)cfgRssiManual(), (int)cfgRssiUnlockManual());
  }
  /* ★ v2.92：两个开关各自独立 —— 只要有一个开着，采样就必须继续：
     锁车开关关掉时，解锁阈值还要看读数（上穿判据）；
     解锁开关关掉时，锁车阈值还要看读数（下穿判据）。只有两个都关才整体停。 */
  if (thr == 0 && uthr == 0) { g_away = false; return; }

  uint16_t cid[RSSI_MAX_C];
  int n = hidPhoneConnIds(cid, RSSI_MAX_C);
  if (n == 0) {
    /* ★ v2.59：所有手机链路都不在 = 「无信号」的起点。g_goneAt 不能在这里清，
       它是「恢复后要不要冷静」唯一的计时依据（allClear 只清槽，不动它）。 */
    if (!g_goneAt) g_goneAt = now;
    allClear();
    return;                                      // 没有手机链路，交给通断逻辑
  }
  /* ★ v2.59：链路回来了。断开满 10 秒 ⇒ 接下来 15 秒不累计判离。
     只看断链时长，不看 RSSI —— 恢复瞬间读到多少都不可信。 */
  if (g_goneAt) {
    uint32_t gap = (uint32_t)(now - g_goneAt);
    if (gap >= RSSI_GAP_TRIG_MS) calmBegin(now, "link back", gap);
    g_goneAt = 0;
  }

  /* ── 链路没了（断了 / 换了新链路）⇒ 这个槽整体作废。
      链路重建就是新会话，旧证据不能把新会话一直判离死。 ── */
  for (int i = 0; i < RSSI_MAX_C; i++) {
    if (!g_s[i].used) continue;
    bool alive = false;
    for (int j = 0; j < n; j++) if (g_s[i].conn == cid[j]) { alive = true; break; }
    if (alive) continue;
    bool was = g_s[i].away;
    slotClear(g_s[i]);
    if (was) logAdd("rssi latch cleared (link gone)");
  }

  /* ★ v2.56：采样目标链路（rssitrace 选的那条，就是判离最弱的那条）
     已经由 rssitrace 每 90ms 问一次控制器了，这里不再重复问 —— 少一次
     btc_task 往返（那个任务栈只剩 600 多字节，能少进就少进）。
     其它链路仍按 1Hz 问。 */
  uint16_t tgt = rtrTarget();

  /* ── 发读取请求 ── */
  /* ★ 3.40：临界提速。判据用「任一条手机的当前中位数落在两条判定线
     ±10dB 以内」。走出这个带（贴着脸 / 已经在几十米外）就退回 1Hz ——
     那种状态下多问几次不会让结论早一毫秒出来。 */
  bool crit = false;
  {
    int lt = cfgRssiThr(), ut = cfgRssiUnlockThr();
    for (int i = 0; i < RSSI_MAX_C && !crit; i++) {
      if (!g_s[i].used || g_s[i].med == -127) continue;
      int m = g_s[i].med;
      if (lt && m >= lt - RSSI_CRIT_DB && m <= lt + RSSI_CRIT_DB) crit = true;
      if (ut && m >= ut - RSSI_CRIT_DB && m <= ut + RSSI_CRIT_DB) crit = true;
      /* ★ 3.45：解锁侧看 top —— med 被遮挡压到线外、top 还在线内时，
         同样算「正在走进围栏」，必须跟着提速，否则解锁那一秒还是 1Hz。 */
      int tp = g_s[i].top;
      if (ut && tp != -127 && tp >= ut - RSSI_CRIT_DB && tp <= ut + RSSI_CRIT_DB) crit = true;
    }
  }
  uint32_t askMs = RSSI_ASK_MS;
  if (crit && !hidAnyUnenc()) askMs = RSSI_ASK_FAST_MS;

  if ((uint32_t)(now - g_askMs) >= askMs) {
    g_askMs = now;
    for (int i = 0; i < n; i++) {
      if (cid[i] == tgt) continue;
      hidAskRssi(cid[i]);
    }
  }

  uint32_t win = cfgLeaveSec();
  if (win > 20) win = 20;
  if (win == 0) win = 1;                        // 0 秒对 RSSI 没意义，按 1 秒算

  bool allAway = true;

  for (int i = 0; i < n; i++) {
    RSlot* ps = slotOf(cid[i]);
    if (!ps) { allAway = false; continue; }   // 槽位没拿到：不许凭空判离

    /* ★ v2.59：链路一直在，但判定层连续 10 秒没拿到新样本（读一直失败 /
       深度 slave latency / 采样目标切换）—— 恢复的第一拍同样算
       「10 秒无信号后第一次有信号」，开冷静期。 */
    if (ps->lastPushMs && (uint32_t)(now - ps->lastPushMs) >= RSSI_GAP_TRIG_MS)
      calmBegin(now, "sample back", (uint32_t)(now - ps->lastPushMs));

    /* ★ v2.56：目标链路喂「6 格去极值中位数」（0.54s 平滑），
       不是 90ms 的单点 —— 单点会带着 -100dBm 的深衰落进来。
       平滑值拿不到（样本不足 / 链路睡眠）时退回读原始值，保证不断供。 */
    /* ★★★ v2.69：判离不再吃 90ms 判定曲线。
       2031 日志（人没动手机 60 秒）：90ms 判定曲线被成簇深衰拖到最低 -72，
       离锁车线 -80 只剩 8dB；而同一段的「1 秒原始中位」最低 -71、59 个 1Hz
       样本里 0 个触到 -80。曲线只用来给示波器看，判离必须用原始值：
       1 秒原始中位 → 4 点（4 秒）中位，两级都是中位，深衰簇（最长 0.5 秒）
       进不到第二级。 */
    if (cid[i] == tgt) {
      int rm = rtrRecentRawMed(1000);
      if (rm != -127) {
        slotPush(*ps, rm);
        ps->lastPushMs = now;
      }
    } else {
      uint32_t ago = hidRssiAgoMs(cid[i]);
      int r = hidRssiOf(cid[i]);
      if (ago != 0xFFFFFFFFUL && ago <= RSSI_STALE_MS && r != -127) {
        slotPush(*ps, r);
        ps->lastPushMs = now;
      }
    }
    ps->med = slotMedian(*ps);
    ps->top = slotUpper(*ps);
    /* ★ 3.26：目标链路这一拍真正参与判离的值，直接记进波形缓冲。
       示波器上「判定值」从此和这边是同一个数（以前画的是 10 秒窗显示曲线）。 */
    if (cid[i] == tgt) rtrMarkJudge(ps->med);

    /* 有效样本不够 = 从来没有过证据 = 当人在（RSSI 完全不参与，交给通断逻辑）。
       ★ v2.52：解锁闸门这边相反 —— 没有证据就不许说「到了」。 */
    if (ps->n < RSSI_MIN_SAMP || ps->med == -127) { allAway = false; ps->nearSince = 0; continue; }

    /* ★ 证据断了（连续 RSSI_STALE_MS 没有新样本：读一直失败 / 链路进深度
       slave latency）⇒ 这一拍「冻结」这条链路：不新判离、也不解闩锁。
       拿旧中位数继续判是错的 —— 判离侧会变成「按几分钟前的位置锁车」，
       恢复侧会变成「按旧读数永远解不开闩锁」，两个方向都不能接受。 */
    if ((uint32_t)(now - ps->lastPushMs) > RSSI_STALE_MS) {
      /* ★★★ v2.48 修掉一个误锁车的洞：这里原来直接 continue，忘了把
         allAway 置 false。allAway 的初值是 true，所以「这条链路有过样本、
         但连续 4 秒没读到新值」时，它既没被判离、也没被算作「人在」，
         整轮结论默认落成「判离」⇒ 人坐在车里、RSSI 恰好读失败 4 秒，
         车就被锁了（还不留日志，因为没走判离分支）。
         证据断供只允许「维持这一拍之前的结论」，绝不允许凭空判离。 */
      if (!ps->away) allAway = false;
      ps->nearSince = 0;          // ★ 证据断供：不许拿旧读数当「到了」
      continue;
    }

    if (thr != 0 && ps->med <= thr) {
      /* 弱：累计时间。已经判离的只继续累计，不重复触发。
         ★ v2.59：恢复冷静期内只清 weakSince、不置位 —— 等于「从冷静期结束
         那一刻重新数 leaveSec」。已判离（away=true）的保持原状，
         weakSince 不能清，否则 rssiWeakSec 归零会让 prox 少回拨断链时刻。 */
      ps->okSince = 0;
      ps->nearSince = 0;
      /* ★★★ 3.46：深衰否决从「1 秒上包络(top)」改为「1 秒原始中位」。
         旧写法取最近 3 个 500ms 格的**最大值**，而 1209 日志里强簇占 30~80%，
         3 格里有 1 格强就否决本拍、weakSince 清零 → 5 秒永远攒不满 =
         用户说的「上锁不灵」。现在要求「1 秒原始读数**多数**还强于上锁线」
         才否决：真深衰（多数样本弱）照常累计；人在车边（多数强）仍不判离。 */
      int rt = (cid[i] == tgt) ? rtrRecentRawMed(1000) : -127;
      if (rt != -127 && rt > thr) {
        ps->weakSince = 0;
        if ((uint32_t)(now - g_vetoLogAt) >= 5000) {
          g_vetoLogAt = now;
          logf("rssi NOAWAY conn=%u med=%d raw1s=%d thr=%d (原始中位不弱)",
               (unsigned)cid[i], ps->med, rt, thr);
        }
        if (!ps->away) allAway = false;
        continue;
      }
      if (!ps->away) {
        if (calmActive(now)) {
          ps->weakSince = 0;
        } else {
          if (!ps->weakSince) {
            ps->weakSince = now;
            tmsMark(TMS_THR);
            /* ★★★ 3.41（12-14 现场 26.37s 上锁）：跌破上锁线就把车机链路备起来。
               以前是等「判离成立」（还要再过 leaveSec 秒）才由锁车计划去连车机，
               这 5~6 秒白白空着；人一走出 BLE 覆盖，车机链路也早被回收了，
               于是锁车要从头连 + 认证。这里趁手机还在，先把车机连上并认证好，
               判离一到直接发帧。已连（g_kCli 在）时 bleWarmNow 自己会拒。 */
            bleWarmNow();
          }
          if ((uint32_t)(now - ps->weakSince) >= win * 1000UL) {
            /* ★★★ v2.62：判离前的原始值交叉核对。
               1210 误锁（日志 1615）：手机搁在充电板上，原始读数整整 7 秒
               全是 -7/-8，判定值却被一个孤立的深衰落样本带成了 -83，
               判定层忠实地按 -83 判离 → 人在车里把车锁了。
               规则：判定值说弱，但最近 3 秒的**原始**中位数明显不弱
               （高于上锁线 6dB 以上）⇒ 判离不成立，重新计时。
               原始值也弱（人真走了）→ 照常判离，不影响正常锁车。 */
            int rm = (cid[i] == tgt) ? rtrRecentRawMed(3000) : -127;
            if (rm != -127 && rm > thr + 6) {
              ps->weakSince = now;
              if ((uint32_t)(now - g_vetoLogAt) >= 5000) {
                g_vetoLogAt = now;
                logf("rssi NOAWAY conn=%u med=%d raw3s=%d thr=%d (原始不弱)",
                     (unsigned)cid[i], ps->med, rm, thr);
              }
            } else {
              ps->away = true;
              ps->awayAt = now;
              ps->latchMed = ps->med;
              logf("rssi XDOWN conn=%u med=%d thr=%d weak=%lus raw3s=%d",
                   (unsigned)cid[i], ps->med, thr,
                   (unsigned long)((uint32_t)(now - ps->weakSince) / 1000), rm);
            }
          }
        }
      }
    } else {
      ps->weakSince = 0;
      /* ★★★ v2.92：解锁侧三种口径，各自独立。
         (a) 解锁阈值开关关闭 ⇒ 只看连接（回到 v2.65）：读数不参与开门判定，
             但**已判离的闩锁必须在这里放掉** —— 链路一直连着没断过时，
             闩锁不解除 = upNow() 恒 false = 人回到车边也永远不解锁。
             放闩本身不发任何指令，真正开门仍要 prox 的「断过又回来 + 稳满」。
         (b) 开关打开但读数还没上穿解锁线 ⇒ 两个计时清零（这段区间
             「不在车里，也还没到车边」，不许解闩、也不许算 near）。
         (c) 读数上穿解锁线 ⇒ 连续稳满 ustab 秒才解闩并放行 near。 */
      if (uthr == 0) {
        if (ps->away) {
          ps->away = false;
          ps->latchMed = -127;
          ps->holdLogAt = 0;
          logf("rssi XUP conn=%u med=%d thr=%d (解锁阈值关→只看连接)",
               (unsigned)cid[i], ps->med, thr);
        }
        ps->okSince = 0;
        ps->nearSince = 0;
      } else if (ps->med < uthr) {
        /* ★ 3.46：解锁侧也回到**中位**（和 rssiNearOk 同一口径）。
           上包络会被单个强簇带高；在 1209 日志的 -8/-38/-70/-104 四簇分布下
           等于「永远到车边」。中位 + 连续 ustab 秒才放行，时间滞回挡抖。 */
        ps->okSince = 0;
        ps->nearSince = 0;
      } else {
        uint32_t okMs = (uint32_t)cfgUnlockStabSec() * 1000UL;
        if (!ps->okSince) ps->okSince = now;
        if (!ps->nearSince) ps->nearSince = now;
        if (ps->away && (uint32_t)(now - ps->okSince) >= okMs) {
          ps->away = false;
          ps->latchMed = -127;
          ps->holdLogAt = 0;
          logf("rssi XUP conn=%u med=%d unlock=%d 稳%lums",
               (unsigned)cid[i], ps->med, uthr,
               (unsigned long)(uint32_t)(now - ps->okSince));
        }
        /* 够近了但稳定时间还没攒够：每 30 秒报一次进度。 */
        if (ps->away && (uint32_t)(now - ps->holdLogAt) >= RSSI_HOLD_LOG_MS) {
          ps->holdLogAt = now;
          logf("rssi HOLD conn=%u med=%d unlock=%d 稳%lu/%lus",
               (unsigned)cid[i], ps->med, uthr,
               (unsigned long)((uint32_t)(now - ps->okSince) / 1000),
               (unsigned long)(okMs / 1000));
        }
      }
    }
    if (!ps->away) allAway = false;             // ★ 任一条强 = 人在 = 不判离
  }

  /* ★ v2.56：电子围栏现在是两条线（上锁 thr / 解锁 uthr），
     穿越事件记的是「判定真的翻面的那一刻」—— 判离翻面记 out=1，
     解闩翻面记 out=0，不是 App 按读数猜的。只写轨迹，不改变判定。 */
  if (allAway != g_away) {
    if (allAway) g_awayAt = millis() ? millis() : 1;   // ★ v2.90：判离时刻
    /* ★ 3.30：波形竖线只画「真正发出指令」的那一拍（proxNoteLockSent/
       proxNoteUnlockSent 里打点），判定翻面本身不再重复记一条。 */
  }
  g_away = allAway;
}

String rssiStatusJson() {
  String j = "{";
  j += "\"lvl\":" + String((int)cfgRssiLevel()) + ",";
  j += "\"manual\":" + String(cfgRssiManual() ? "true" : "false") + ",";
  j += "\"thr\":" + String(cfgRssiThr()) + ",";
  j += "\"lockOn\":" + String(cfgRssiLockOn() ? "true" : "false") + ",";
  j += "\"unlock\":" + String(cfgRssiUnlockThr()) + ",";
  j += "\"unlockOn\":" + String(cfgRssiUnlockOn() ? "true" : "false") + ",";
  j += "\"unlockManual\":" + String(cfgRssiUnlockManual() ? "true" : "false") + ",";
  j += "\"near\":" + String(cfgRssiUnlockThr()) + ",";   // ★ v2.56：解锁线
  j += "\"nearOk\":" + String(rssiNearOk() ? "true" : "false") + ",";
  j += "\"sm\":" + String(rtrSmooth()) + ",";
  j += "\"stab\":" + String((unsigned)cfgUnlockStabSec()) + ",";
  j += "\"txp\":" + String((int)cfgTxPower()) + ",";
  j += "\"med\":" + String(rssiMed()) + ",";
  j += "\"away\":" + String(rssiAway() ? "true" : "false") + ",";
  j += "\"weakSec\":" + String((unsigned long)rssiWeakSec()) + ",";
  /* ★ v2.59：恢复冷静期剩余秒（0 = 不在冷静期）。示波器/诊断用。 */
  uint32_t nw = millis(); if (!nw) nw = 1;
  j += "\"calm\":" + String(calmActive(nw) ? (unsigned)((g_calmUntil - nw) / 1000 + 1) : 0) + ",";
  j += "\"c\":[";
  bool first = true;
  for (int i = 0; i < RSSI_MAX_C; i++) {
    if (!g_s[i].used) continue;
    if (!first) j += ",";
    first = false;
    j += "{\"id\":" + String((unsigned)g_s[i].conn) +
         ",\"med\":" + String(g_s[i].med) +
         ",\"top\":" + String(g_s[i].top) +
         ",\"n\":" + String((int)g_s[i].n) +
         ",\"latch\":" + String(g_s[i].latchMed) +
         ",\"aw\":" + String(g_s[i].away ? "true" : "false") + "}";
  }
  j += "]}";
  return j;
}

/* ★★★ v2.94：判定链实时诊断（只读）。
   背景（2026-12-11 用户）：手机链路弱的时候示波器一片碎断，可蓝牙其实没断；
   靠近回来又不显示。用户的原话是「这样我判断不了问题啊，他为什么不锁车
   不解锁，我根本判断不了」。
   —— 波形只能说明「读到了多少 dBm」，说明不了「差几秒该锁 / 闩锁在不在 /
   为什么 ARRIVE 被闸门挡住」。所以把判定吃的每一个中间量都吐出来：
   计时用**已累计毫秒**而不是布尔，App 一减就知道还差几秒。
   注意：这里只读 s->xxx，不写、不复位、不影响任何判定。 */
size_t rssiDiagInto(char* dst, size_t cap) {
  if (!dst || cap < 96) return 0;
  uint32_t now = millis(); if (!now) now = 1;
  int cas = calmActive(now) ? (int)((g_calmUntil - now) / 1000 + 1) : 0;
  int gon = g_goneAt ? (int)((uint32_t)(now - g_goneAt) / 1000) : 0;
  size_t n = 0;
  n += (size_t)snprintf(dst + n, cap - n,
        "{\"away\":%d,\"calm\":%d,\"gone\":%d,"
        "\"thr\":%d,\"lon\":%d,\"u\":%d,\"uon\":%d,"
        "\"nearOk\":%d,\"leave\":%u,\"ustab\":%u,\"c\":[",
        g_away ? 1 : 0, cas, gon,
        cfgRssiThr(), cfgRssiLockOn() ? 1 : 0,
        cfgRssiUnlockThr(), cfgRssiUnlockOn() ? 1 : 0,
        rssiNearOk() ? 1 : 0,
        (unsigned)cfgLeaveSec(), (unsigned)cfgUnlockStabSec());
  bool first = true;
  for (int i = 0; i < RSSI_MAX_C; i++) {
    RSlot& s = g_s[i];
    if (!s.used) continue;
    uint32_t ago  = s.lastPushMs ? (uint32_t)(now - s.lastPushMs) : 0xFFFFFFFFUL;
    uint32_t weak = s.weakSince ? (uint32_t)(now - s.weakSince) : 0;
    uint32_t ok   = s.okSince   ? (uint32_t)(now - s.okSince)   : 0;
    uint32_t near = s.nearSince ? (uint32_t)(now - s.nearSince) : 0;
    if (n + 160 >= cap) break;          // 保守：单条链路字段不超过 160B
    n += (size_t)snprintf(dst + n, cap - n,
          "%s{\"id\":%u,\"med\":%d,\"n\":%d,\"ago\":%lu,"
          "\"weak\":%lu,\"ok\":%lu,\"near\":%lu,\"aw\":%d,\"latch\":%d}",
          first ? "" : ",", (unsigned)s.conn, s.med, (int)s.n,
          (unsigned long)ago, (unsigned long)weak, (unsigned long)ok,
          (unsigned long)near, s.away ? 1 : 0, s.latchMed);
    first = false;
  }
  if (n + 4 < cap) { dst[n++] = ']'; dst[n++] = '}'; }
  if (n < cap) dst[n] = 0;
  return n;
}
