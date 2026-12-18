#include "rssitrace.h"
#include "cfg.h"
#include "hid_phone.h"
#include "logbuf.h"
#include "blectl.h"
#include "rssi.h"      // ★ v2.94：判定链诊断拼进波形头（一次 BLE 往返全拿走）
#include "ble_key.h"   // ★ v2.96：车机会话预热状态（warm）

#include <math.h>

/* 环形缓冲：每格 1 字节（int8 dBm，RTR_GAP=没有样本）。
   6667 格 ≈ 6.5KB 静态 RAM，只在「有手机链路」时写。 */
static int8_t  g_buf[RTR_N];
/* 每格的判定值（判定真正吃的那个值），和 g_buf 同索引。
   ★ v2.63：语义 = 1 秒窗中位 + One Euro 低通，每格跟随。 */
static int8_t  g_fbuf[RTR_N];
/* ★ 3.26：判定层真正吃的那个值（目标手机链路 4 秒中位，见 rssi.cpp），
   每格跟随。上一版示波器只有原始值和 10 秒中位显示曲线，和判离用的
   值不是同一条线 —— 用户问「示波器过滤出来的是不是 esp32 实际过滤的」，
   答案是「不是」。这一格序列就是为了让两件事变成同一条线。 */
static int8_t  g_jbuf[RTR_N];

/* ★ v2.63：1 秒窗（11 个「有效样本」，各带时刻）。
   存时刻是必须的：链路睡眠时窗口里会残留几分钟前的样本，
   不按时间过滤就会拿老值当现在（判离误锁/误解锁的老坑）。 */
static int8_t   g_winCell[RTR_WIN_CELLS];
static uint32_t g_winAt[RTR_WIN_CELLS];
static uint8_t  g_winN = 0, g_winIdx = 0;

/* ★ v2.70：One Euro 与下坡限速都已删除 —— 这条曲线只由「10 秒窗中位 +
   越界钳位」构成，示波器上看到的蓝线就是设备算出来的全部，没有第二层加工。
   g_slewCnt 只为兼容旧 App 的 JSON 字段保留，恒为 0。 */
static uint16_t g_slewCnt = 0;

/* ★ 3.31：显示曲线的自适应平滑状态（只在示波器/导出用，判定链不经过它）。
   -127 = 未初始化。每来一个新样本推进一次，最大步长 4dB/格（8dB/s），
   小偏差直接压平（死区 1dB），大偏差按比例追。 */
static int16_t g_disp = -127;

/* 已入窗的格号（同一格主循环会进来多次）。0xFFFFFFFF = 还没入过。 */
static uint32_t g_addedSlot = 0xFFFFFFFF;

/* 判定值（-127 = 没证据）。g_outAt 只在「有新证据」时刷新，
   所以链路睡眠 2 秒后自然返回 -127，不会拿旧值判离。 */
static int      g_out = -127;
static int      g_outMed = -127;  // 最近一次窗中位（导出/诊断）
static uint32_t g_outAt = 0;

/* 钳位计数（导出用）：> -10 与 < -99 的样本各多少。 */
static uint16_t g_clipCnt = 0, g_clipHi = 0, g_clipLo = 0;
/* ★ 3.18：真实空洞统计（主循环被别的活拖住时，格子只能记「没样本」）。
   为什么要计数：1212-1705 用户说「每刷新一次中间少点」，得能分清两种成因 ——
   App 拼页拼丢了（结构性，修一次就不再出现） vs 设备主循环停顿（真空洞，
   波形上本来就该断）。这两个数随每一页下发，日志里能直接看到。 */
static uint32_t g_gapCells = 0;   // 累计被推进成空洞的格数
static uint16_t g_gapRun   = 0;   // 当前连续空洞长度
static uint16_t g_gapMax   = 0;   // 本次开电最长一段连续空洞

/* ★ v2.56：采样改成「手机连着就自动跑」，不再要 App 点开关。
   g_linked  = 这一拍有没有手机链路（示波器/判定是否在出数）
   g_started = 本次上电后是否已经起过时间轴（第一次连上手机才算）
   g_lastMs  = 上一次推进的时刻；没链路时用它把时间轴「冻结」平移，
               这样断开期间不会把 10 分钟的波形冲成一片空洞。 */
static bool    g_linked = false;
static bool    g_started = false;
static uint32_t g_lastMs = 0;
static uint32_t g_t0 = 0;        // 本次开始的 millis 零点
static uint32_t g_tick = 0;      // 已经推过的 90ms 格数（就是「写入次数」）
/* ★ v2.55：g_reads 是「写进缓冲的读数次数」，不是格数 —— 同一格 90ms 内会被
   主循环写多次（每次拿到新包都覆盖），所以它会大于格数。格数一律在导出时扫
   缓冲现算（countValid），别拿这个计数当格数印出去。 */
static int      g_reads = 0;     // 拿到新读数并写入的次数
static uint16_t g_tgt = 0xFFFF;  // 当前采样的链路（一条手机链路）
static uint32_t g_askMs = 0;

/* 电子围栏穿越事件（最多 32 条，覆盖最早的）。 */
struct FEv { uint32_t ms; int8_t rssi; uint8_t out; };
static FEv     g_ev[32];
static uint8_t g_evN = 0, g_evHead = 0;

static void clearAll() {
  memset(g_buf, RTR_GAP, sizeof(g_buf));
  memset(g_fbuf, RTR_GAP, sizeof(g_fbuf));
  memset(g_jbuf, RTR_GAP, sizeof(g_jbuf));
  memset(g_winCell, RTR_GAP, sizeof(g_winCell));
  memset(g_winAt, 0, sizeof(g_winAt));
  g_winN = 0; g_winIdx = 0;
  g_out = -127; g_outMed = -127; g_outAt = 0;
  g_addedSlot = 0xFFFFFFFF;
  g_clipCnt = 0; g_clipHi = 0; g_clipLo = 0; g_slewCnt = 0;
  g_tick = 0; g_reads = 0; g_tgt = 0xFFFF; g_askMs = 0;
  g_evN = 0; g_evHead = 0;
  g_disp = -127;
  g_t0 = millis() ? millis() : 1;
}

void rtrBegin() {
  g_linked = false;
  g_started = false;
  g_lastMs = 0;
  clearAll();
}

uint16_t rtrTarget() { return g_tgt; }

/* ★ 3.26：判定层每拍把「目标链路实际参与判离的那个中位数」交进来。
   只画到当前格，不改任何判定状态，也不参与滤波 —— 纯粹是让示波器
   和设备判定看同一个数。 */
void rtrMarkJudge(int v) {
  if (g_tick == 0) return;
  if (v == -127) return;
  if (v > RTR_CEIL_DB) v = RTR_CEIL_DB;
  if (v < RTR_FLOOR_DB) v = RTR_FLOOR_DB;
  g_jbuf[(g_tick - 1) % RTR_N] = (int8_t)v;
}

/* ★ v2.70：结算显示曲线的值 —— 每来一个**新有效样本**调用一次。
   ① 窗内（最近 9900ms + 1 格容差）中位数
   ② 越界钳位
   曲线 = 中位 + 钳位，没有任何低通/限速。判定链在 rssi.cpp 走
   rtrRecentRawMed(1000) → 4 点中位，不经过这里，所以这里只影响示波器与导出。
   窗内有效样本 < 55：不出值、不刷新 g_outAt（宁可没证据）。 */
static void publishFilter(uint32_t now) {
  int a[RTR_WIN_CELLS];
  int cnt = 0;
  uint32_t span = (uint32_t)RTR_WIN_MS + (uint32_t)RTR_PER_MS;   // 1080ms
  for (int i = 0; i < g_winN; i++) {
    if ((uint32_t)(now - g_winAt[i]) > span) continue;
    a[cnt++] = g_winCell[i];
  }
  if (cnt < RTR_WIN_MIN) return;

  for (int i = 1; i < cnt; i++) {              // 最多 11 个，插入排序
    int v = a[i], j = i - 1;
    while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
    a[j + 1] = v;
  }
  int med = a[cnt / 2];
  g_outMed = med;

  /* ★ v2.70：曲线就是中位本身，只做越界钳位。
     v2.69 删了 One Euro 却把 v2.64 的下坡限速留着 —— 蓝线因此变成
     「10 秒中位再被 20dB/s 拖着走」的第三种东西，跟界面写的不是一回事。
     v2.69 还漏掉一处：rtrSmooth() 仍拿已删除的 g_oeInit 当闸门，它永远是
     false ⇒ 每一格都写空 ⇒ 示波器上蓝线整条消失。这次两处一起修。 */
  int y = med;
  if (y > RTR_CEIL_DB) y = RTR_CEIL_DB;
  if (y < RTR_FLOOR_DB) y = RTR_FLOOR_DB;

  /* ★ 3.31：10 秒中位仍然会整段跳（-8 / -35 两组来回切，一次跳 20+dB），
     示波器看着就是一块一块的方波。这里再加一层自适应一阶跟踪：
       · 偏差 ≤1dB：不动（死区，抹掉来回抖）
       · 3~9dB：走 25%（中等变化，柔和跟随）
       · ≥10dB：走 45%，但每格最多 4dB（8dB/s 上限，永远不会出现竖线）
     判定链用的是 rssi.cpp 的 1 秒原始中位，不经过这里，灵敏度不受影响。 */
  if (g_disp == -127 || !g_outAt || (uint32_t)(now - g_outAt) > 3000) {
    g_disp = (int16_t)y;               // 首次 / 断链超过 3 秒：直接对齐，不拖尾
  } else {
    int d = y - (int)g_disp;
    int ad = d < 0 ? -d : d;
    int st = 0;
    if (ad <= 1) st = 0;
    else if (ad >= 10) st = (d * 45) / 100;
    else if (ad >= 3)  st = (d * 25) / 100;
    else st = (d > 0) ? 1 : -1;
    if (st == 0 && ad > 1) st = (d > 0) ? 1 : -1;
    if (st > 3) st = 3;
    if (st < -3) st = -3;
    g_disp = (int16_t)((int)g_disp + st);
  }
  g_out = (int)g_disp;
  g_outAt = now;
}

/* 判定值：只认「2 秒内有过新证据」的值。 */
int rtrSmooth() {
  if (g_out == -127) return -127;
  uint32_t nowms = millis() ? millis() : 1;
  if (!g_outAt || (uint32_t)(nowms - g_outAt) > RTR_STALE_MS) return -127;
  return g_out;
}

/* ★ v2.62：最近 ms 毫秒的原始中位数。判离前的交叉核对。
   1210 误锁时判定值是 -83、原始读数整整 7 秒全是 -7/-8 ——
   只要判离前拿原始值对一眼，这次误锁根本不会发生。 */
int rtrRecentRawMed(uint32_t ms) {
  if (g_tick == 0) return -127;
  uint32_t n = ms / (uint32_t)RTR_PER_MS;
  if (n < 3) n = 3;
  if (n > (uint32_t)RTR_N) n = (uint32_t)RTR_N;
  int a[64];
  int cnt = 0;
  for (uint32_t i = 0; i < n && cnt < 64; i++) {
    uint32_t s = (g_tick - 1 - i) % RTR_N;
    int8_t v = g_buf[s];
    if (v == (int8_t)RTR_GAP) continue;
    a[cnt++] = v;
  }
  if (cnt < 3) return -127;
  for (int i = 1; i < cnt; i++) {
    int v = a[i], j = i - 1;
    while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
    a[j + 1] = v;
  }
  return a[cnt / 2];
}

/* ★★★ v2.72：上包络（约 88 分位）。与 rtrRecentRawMed 同样的取样，
   只把返回值换成「第 2 强的那个」：11 个样本里取第 10 名，
   单个野值救不了，两个以上的强包就能说明手机在跟前。 */
int rtrRecentRawTop(uint32_t ms) {
  if (g_tick == 0) return -127;
  uint32_t n = ms / (uint32_t)RTR_PER_MS;
  if (n < 3) n = 3;
  if (n > (uint32_t)RTR_N) n = (uint32_t)RTR_N;
  int a[64];
  int cnt = 0;
  for (uint32_t i = 0; i < n && cnt < 64; i++) {
    uint32_t s = (g_tick - 1 - i) % RTR_N;
    int8_t v = g_buf[s];
    if (v == (int8_t)RTR_GAP) continue;
    a[cnt++] = v;
  }
  if (cnt < 3) return -127;
  for (int i = 1; i < cnt; i++) {
    int v = a[i], j = i - 1;
    while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
    a[j + 1] = v;
  }
  int k = cnt - 1 - (cnt / 8);          // 11 个样本 → 第 10 名（第 2 强）
  if (k < 0) k = 0;
  return a[k];
}

/* 真格数 / 真越线格数：一律扫缓冲现算，不用写入计数（同一格会被写多次）。 */
static int countValid() {
  int cnt = (g_tick >= RTR_N) ? RTR_N : (int)g_tick;
  int v = 0;
  for (int k = 0; k < cnt; k++) {
    int idx = (int)((g_tick - cnt + k) % (uint32_t)RTR_N);
    if ((uint8_t)g_buf[idx] != (uint8_t)RTR_GAP) v++;
  }
  return v;
}

void rtrFenceEvent(bool out, int rssi) {
  /* ★ 3.37：原来这里是 if (!g_linked) return。
     上锁=手机走远，链路往往正好在这一刻消失 —— 于是**每次锁车线都被丢掉**，
     解锁线却从来不丢（人在旁边，链路好）。改成只要有时间轴就记；
     事件时间戳独立，格号在导出时按 first 现算，不影响判定。 */
  if (!g_started) return;
  uint8_t h = g_evHead;
  g_ev[h].ms = millis() ? millis() : 1;
  g_ev[h].rssi = (int8_t)((rssi > 20 || rssi < -127) ? RTR_GAP : rssi);
  g_ev[h].out = out ? 1 : 0;
  g_evHead = (uint8_t)((h + 1) % 32);
  if (g_evN < 32) g_evN++;
}

/* 选一条手机链路当采样目标：优先沿用上一条（避免几条链路读数互相跳变），
   它不在了就取当前最弱的一条（判离就是由最弱那条决定的）。 */
static uint16_t pickTarget() {
  uint16_t cid[4];
  int n = hidPhoneConnIds(cid, 4);
  if (n <= 0) return 0xFFFF;
  for (int i = 0; i < n; i++) if (cid[i] == g_tgt) return g_tgt;
  uint16_t best = cid[0];
  int bestR = 127;
  for (int i = 0; i < n; i++) {
    int r = hidRssiOf(cid[i]);
    if (r == -127) continue;
    if (r < bestR) { bestR = r; best = cid[i]; }
  }
  return best;
}

void rtrTick() {
  uint32_t now = millis(); if (!now) now = 1;

  uint16_t cid[4];
  int nc = hidPhoneConnIds(cid, 4);

  /* ── ★ 3.32：断链不再冻结时间轴 ──────────────────────────────
     旧行为：没有手机链路时 g_t0 跟着 now 平移，等于把断开的那一段从时间轴
     里剪掉；重连时再把 t0 对回 tick，旧波形与新读数首尾相接。用户看到的
     就是「中间的空档被接回来、上锁/解锁竖线往前跑、波形不往前走」。
     现在：时间照墙钟走，没采到的格子写 RTR_GAP —— 断开就是断开的空洞，
     重连后接着现在的位置写，空档永远留在那儿。断开超过一整环（10 分钟）
     才整环作废，因为那些旧格本来也要被覆盖了。 */
  if (!g_started) {
    if (nc <= 0) { g_lastMs = now; return; }   // 从没连过手机：不建时间轴
    clearAll();
    g_started = true;
    logf("rtr start per=%ums keep=%us n=%u", (unsigned)RTR_PER_MS,
         (unsigned)RTR_KEEP_SEC, (unsigned)RTR_N);
  }

  if (nc <= 0) {
    if (g_linked) {
      g_linked = false;
      logf("rtr link lost ticks=%lu valid=%d (gap kept)",
           (unsigned long)g_tick, countValid());
    }
  } else if (!g_linked) {
    g_linked = true;
    logf("rtr resume ticks=%lu (gap kept)", (unsigned long)g_tick);
  }
  g_lastMs = now;

  /* 链路在 30ms 快档才能让 90ms 的格子拿到新包；这里每拍续一下。 */
  hidLinkTouch();

  /* ★ 3.32 修：clearAll() 里取的是「此刻」的 millis，可能比本拍开头捕获的
     now 晚几毫秒。若本拍刚建时间轴（g_t0 = 稍后的值），now - g_t0 会无符号
     下溢成 42 亿毫秒 → want ≈ 859 万格 → 整环被误清空、事件竖线全部算飞。
     这里先把这种「零点在将来」的情况压回本拍 now。 */
  if ((int32_t)(now - g_t0) < 0) g_t0 = now;

  uint32_t want = (uint32_t)((now - g_t0) / RTR_PER_MS);
  if (want < g_tick) return;                  // 时钟异常（理论上不会）先不动
  uint32_t adv = want - g_tick;
  if (adv > RTR_N) {                          // 停了十分钟以上：整环作废
    memset(g_buf, RTR_GAP, sizeof(g_buf));
    memset(g_fbuf, RTR_GAP, sizeof(g_fbuf));
    memset(g_jbuf, RTR_GAP, sizeof(g_jbuf));
    memset(g_winCell, RTR_GAP, sizeof(g_winCell));
    memset(g_winAt, 0, sizeof(g_winAt));
    g_winN = 0; g_winIdx = 0;
    g_out = -127; g_outMed = -127; g_outAt = 0;
    g_addedSlot = 0xFFFFFFFF;
    g_clipHi = 0; g_clipLo = 0;
    g_tick = want; g_reads = 0;
    adv = 1;
  }

  /* 推格子：每格默认「没有样本」，本次真正采到的那一格再写值。
     —— 这样主循环被别的活拖慢时，波形上留下的是真实的空洞，不是拉平的假线。 */
  while (g_tick < want) {
    g_buf[g_tick % RTR_N] = (int8_t)RTR_GAP;
    g_fbuf[g_tick % RTR_N] = (int8_t)RTR_GAP;
    g_tick++;
    g_gapCells++;
    if (++g_gapRun > g_gapMax) g_gapMax = g_gapRun;
  }

  if (nc <= 0) return;   // 断链：时间轴已经推进（上面填了空格），不采样

  uint16_t tgt = pickTarget();
  if (tgt != g_tgt) {
    g_tgt = tgt;
    /* 换目标链路 = 换了一台设备/一条射频：窗口和滤波状态必须清空，
       否则前后两条链路的读数会被当成同一条的连续值，出现假跳变。 */
    memset(g_winCell, RTR_GAP, sizeof(g_winCell));
    memset(g_winAt, 0, sizeof(g_winAt));
    g_winN = 0; g_winIdx = 0;
    g_out = -127; g_outMed = -127; g_outAt = 0;
    g_addedSlot = 0xFFFFFFFF;
    g_disp = -127;
    logf("rtr target conn=%u", (unsigned)tgt);
  }
  if (tgt == 0xFFFF) return;

  /* ★★★ 3.20（用户 12-12「20 秒窗口读到的值没那么多，时间对不上」）：
     格子是 500ms，但读数只有 1Hz —— 每两个格共用同一个读数，波形是梯田，
     而且旧值最多能晚 2 秒才写进格子里（时间轴被拉长）。
     现在示波器自己按格节拍问：每 500ms 一次、缓存超 350ms 就补问，
     每格都能拿到一个「这半秒内」的新读数；写入门限同步收到 900ms，
     读不到就写真空洞，不再拿两秒前的值冒充现在。 */
  if ((uint32_t)(now - g_askMs) >= 400) {
    g_askMs = now;
    uint32_t age0 = hidRssiAgoMs(tgt);
    if (age0 == 0xFFFFFFFFUL || age0 > 350) hidAskRssi(tgt);
  }

  /* 用的是「上一次请求回来的那个值」：read_rssi 是异步的，
     刚发出去的请求要几十毫秒后才有回调。500ms 的格子刚好装下这个延迟。
     超过 900ms 还没新值 = 链路在睡眠/丢包，写哨兵，不拿旧值冒充。 */
  uint32_t ago = hidRssiAgoMs(tgt);
  int r = hidRssiOf(tgt);
  int8_t v = (int8_t)RTR_GAP;
  if (r != -127 && ago != 0xFFFFFFFFUL && ago <= 900) {
    v = (int8_t)((r > 0) ? 0 : r);
    g_reads++;
  }
  /* 当前格子 = g_tick-1（上面已经推到 want）。 */
  uint32_t slot = (g_tick == 0) ? 0 : (g_tick - 1);
  g_buf[slot % RTR_N] = v;
  if (v != (int8_t)RTR_GAP) g_gapRun = 0;   // 有真读数 = 这一段空洞结束

  /* ★ v2.58：同一格会被主循环反复写（want 不变时每次进来都落一次），
     入窗只做一次 —— 否则一整窗会被同一个读数灌满，中位数变假。 */
  if (slot != g_addedSlot) {
    g_addedSlot = slot;
    if (v != (int8_t)RTR_GAP) {
      /* 绝对上下限：钳位，不丢弃。
         1210 误锁（日志 1615）的根因就是丢弃：手机在充电板上，读数全是
         -7/-8 被 >-10 丢光，一窗 11 格里只剩 1 个偶然的 -83，中位数变 -83，
         判定层连看 7.2 秒 -83 → 判离 → 锁车。
         极强 / 极弱不是「不可信」，方向是确定的，钳到边界即可。 */
      if (v > RTR_CEIL_DB) {
        v = (int8_t)RTR_CEIL_DB;
        if (g_clipHi < 65535) g_clipHi++;
        if (g_clipCnt < 65535) g_clipCnt++;
      } else if (v < RTR_FLOOR_DB) {
        v = (int8_t)RTR_FLOOR_DB;
        if (g_clipLo < 65535) g_clipLo++;
        if (g_clipCnt < 65535) g_clipCnt++;
      }
      g_winCell[g_winIdx] = v;
      g_winAt[g_winIdx] = now;
      g_winIdx = (uint8_t)((g_winIdx + 1) % RTR_WIN_CELLS);
      if (g_winN < RTR_WIN_CELLS) g_winN++;
      /* 有新样本才推进滤波：没有新信息的格保持原输出（与对比图同一口径）。 */
      publishFilter(now);
    }
  }
  /* 同一格记一份「当前生效的判定值」，画在示波器上就是判定真正吃的值。 */
  int fv = rtrSmooth();
  g_fbuf[slot % RTR_N] = (fv != -127) ? (int8_t)fv : (int8_t)RTR_GAP;
}

/* ── 导出：采样记录随日志一起走 ───────────────────────────────────────
   ★★★ 3.22（用户 12-12：「直接删示波器，只让 ESP32 自己采样、自己判断，
   导出日志的时候能导出采样记录就行」）：
   实时波形通道（Q:rt / Q:rts / Q:rp / Q:rtsm / Q:rta）整条删掉 ——
   App 不再向设备要曲线，设备也不再为「画图」拼任何 JSON/hex。
   采样本身保留：判离/解闩锁吃的是这里的 1 秒原始中位（rtrRecentRawMed），
   这是唯一的数据来源，删了就等于把走远锁车和靠近解锁一起删掉。
   留下的出口只有这一条：Q:log 导出时把最近 10 分钟的采样追加在日志后面，
   格式是纯数字（一格一个 dBm，"." = 那一格没采到），谁都能直接看。 */
size_t rtrDumpLog(char* dst, size_t cap) {
  if (!dst || cap < 160) return 0;
  int have = (g_tick >= RTR_N) ? RTR_N : (int)g_tick;
  int first = g_tick - have;              // 最旧一格在整条时间轴上的序号
  size_t k = (size_t)snprintf(dst, cap,
      "--- rssi trace per=%ums cells=%d valid=%d gap=%lu gmax=%u thr=%d unlock=%d live=%d conn=%u\n",
      (unsigned)RTR_PER_MS, have, countValid(), (unsigned long)g_gapCells,
      (unsigned)g_gapMax, cfgRssiThr(), cfgRssiUnlockThr(),
      (int)g_linked, (unsigned)g_tgt);
  if (k >= cap - 1) { dst[cap - 1] = 0; return cap - 1; }
  k += (size_t)snprintf(dst + k, cap - k,
      "t0=%lu now=%lu first=%d tick=%lu\n",
      (unsigned long)g_t0, (unsigned long)(millis() ? millis() : 1),
      first, (unsigned long)g_tick);
  if (k >= cap - 1) { dst[cap - 1] = 0; return cap - 1; }
  /* 一格一个值：-65 / -100 / "."（无样本）。每行 40 个，txt 里能直接目视。 */
  int col = 0;
  for (int i = 0; i < have; i++) {
    if (k + 8 >= cap) break;
    uint8_t b = (uint8_t)g_buf[(uint32_t)(first + i) % (uint32_t)RTR_N];
    if (b == (uint8_t)RTR_GAP) {
      dst[k++] = '.';
    } else {
      k += (size_t)snprintf(dst + k, cap - k, "%d", (int)(int8_t)b);
    }
    col++;
    if (col >= 40) { dst[k++] = '\n'; col = 0; }
    else { dst[k++] = ' '; }
  }
  if (col) dst[k++] = '\n';
  dst[k] = 0;
  return k;
}

/* ★★★ 3.24：示波器数据（一行 JSON）。
   ★ 3.37：两处改动，都是「锁车线会丢」的根因：
   1) ev 段原来写在 v/j/f 后面。格数一多（跑十几分钟就上千格），缓冲在
      v 或 j 中途被写满，函数直接 return —— ev 整段没机会写，上锁竖线消失。
      现在 ev 最先写，后面怎么截都不影响它。
   2) 中途截断时补上 "]}", 让 App 至少能解析出已写的部分。原来返回的是半个
      JSON，App 解析失败会把整帧丢掉，看起来同样是「线没了」。 */
static size_t jClose(char* dst, size_t k, size_t cap) {
  if (k + 3 < cap) { dst[k++] = ']'; dst[k++] = '}'; dst[k] = 0; }
  else if (cap) dst[cap - 1] = 0;
  return k;
}

size_t rtrDumpJson(char* dst, size_t cap) {
  if (!dst || cap < 192) return 0;
  int have = (g_tick >= RTR_N) ? RTR_N : (int)g_tick;
  /* ★ 3.37：只发最近 1200 格（10 分钟）。
     三段各 1200×5 字符 ≈ 18KB，稳稳落在 24KB 响应缓冲内，曲线不再被腰斩；
     车机 WebView 也不用一次解析两万个数字（那正是波形页卡顿的来源）。
     环里仍保留 6667 格，只是不一次性全吐出去。 */
  const int VIEW_MAX = 1200;
  if (have > VIEW_MAX) have = VIEW_MAX;
  int first = g_tick - have;
  uint16_t cid[4];
  int ph = hidPhoneConnIds(cid, 4);
  if (ph < 0) ph = 0;
  size_t k = (size_t)snprintf(dst, cap,
      "{\"per\":%u,\"n\":%d,\"first\":%d,\"tick\":%lu,\"gmax\":%u,"
      "\"thr\":%d,\"unlock\":%d,\"live\":%d,\"conn\":%u,\"ph\":%d,\"itv\":%u,"
      "\"smooth\":%d",
      (unsigned)RTR_PER_MS, have, first, (unsigned long)g_tick,
      (unsigned)g_gapMax, cfgRssiThr(), cfgRssiUnlockThr(),
      (int)g_linked, (unsigned)g_tgt, ph, (unsigned)hidItvMs(),
      rtrSmooth());
  if (k >= cap - 16) { dst[cap - 1] = 0; return cap - 1; }

  /* ── ① ev：判定翻面时刻（上锁=1 / 解锁=0），格号相对 first ──
     必须最先写：这是用户唯一能对上「我走了多远、什么时候锁的」的标记。 */
  if (k + 12 < cap) {
    memcpy(dst + k, ",\"ev\":[", 7); k += 7;
    if (g_evN) {
      uint8_t st = (uint8_t)((g_evHead + 32 - g_evN) % 32);
      for (uint8_t e = 0; e < g_evN; e++) {
        if (k + 28 >= cap) { dst[k] = 0; return jClose(dst, k, cap); }
        FEv& ev = g_ev[(uint8_t)((st + e) % 32)];
        long gi = ((long)ev.ms - (long)g_t0) / (long)RTR_PER_MS - (long)first;
        if (e) dst[k++] = ',';
        k += (size_t)snprintf(dst + k, cap - k, "[%ld,%d]", gi, (int)ev.out);
      }
    }
    dst[k++] = ']';
  }

  /* ── ② v：原始采样 ── */
  if (k + 8 >= cap) { if (k + 1 < cap) { dst[k++] = '}'; } dst[k] = 0; return k; }
  memcpy(dst + k, ",\"v\":[", 6); k += 6;
  for (int i = 0; i < have; i++) {
    if (k + 12 >= cap) { dst[k] = 0; return jClose(dst, k, cap); }
    uint8_t b = (uint8_t)g_buf[(uint32_t)(first + i) % (uint32_t)RTR_N];
    int v = (b == (uint8_t)RTR_GAP) ? 0 : (int)(int8_t)b;
    if (i) dst[k++] = ',';
    k += (size_t)snprintf(dst + k, cap - k, "%d", v);
  }
  dst[k++] = ']';

  /* ── ③ j / f：判定值 / 显示曲线 ── */
  const char* names[2] = {",\"j\":[", ",\"f\":["};
  const int8_t* srcs[2] = {g_jbuf, g_fbuf};
  for (int a = 0; a < 2; a++) {
    size_t nl = strlen(names[a]);
    if (k + nl + 8 >= cap) { if (k + 1 < cap) { dst[k++] = '}'; } dst[k] = 0; return k; }
    memcpy(dst + k, names[a], nl); k += nl;
    for (int i = 0; i < have; i++) {
      if (k + 12 >= cap) { dst[k] = 0; return jClose(dst, k, cap); }
      uint8_t b = (uint8_t)srcs[a][(uint32_t)(first + i) % (uint32_t)RTR_N];
      int v = (b == (uint8_t)RTR_GAP) ? 0 : (int)(int8_t)b;
      if (i) dst[k++] = ',';
      k += (size_t)snprintf(dst + k, cap - k, "%d", v);
    }
    dst[k++] = ']';
  }

  dst[k++] = '}';
  dst[k] = 0;
  return k;
}
