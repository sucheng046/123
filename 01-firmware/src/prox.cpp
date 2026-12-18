#include "prox.h"
#include "rssitrace.h"
#include "logbuf.h"
#include "hid_phone.h"
#include "cfg.h"
#include "rssi.h"
#include "ble_key.h"
#include "tmstage.h"
#include <esp_system.h>

/* ★ v3.10（豆包线，2026-12-12）：panic/看门狗重启后的 60 秒「不碰车」窗。
   现场日志 12-11 23:45：panic 重启 → preLink=0 → suppress=0s → 开机 10 秒
   ARRIVE → 解锁。设备在重启循环里时，每次开机都补一次解锁 = 「车反复自己解锁」。
   重启原因非正常（PANIC/各类 WDT）时，开机 60 秒内自动解锁/自动上锁一律不发；
   手动按钮不受影响（走 carKeyManual，不经过这里）。状态跟踪照常，窗过后恢复。 */
static uint32_t g_panicSupUntil = 0;
static bool     g_panicSupInit = false;
static void panicSupInit() {
  if (g_panicSupInit) return;
  g_panicSupInit = true;
  esp_reset_reason_t rr = esp_reset_reason();
  if (rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT ||
      rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) {
    g_panicSupUntil = millis() + 60000UL;
    logf("panic-boot suppress 60s (no auto unlock/lock)");
  }
}

/* ══════════════════════════════════════════════════════════════════════
   v2.45：新增 RSSI 提前判离（见 rssi.h）。判离后 upNow() 返回 false，
          但链路不断 —— 到场/解锁仍按原通断逻辑，解锁距离仍由功率决定。
   v1.56：链路状态判定（无信号值）
   ──────────────────────────────────────────────────────────────────────
   只有两个计时器：

     linkSince : 当前这条 HID 链路是什么时候连上的
     lostSince : 这条链路是什么时候断的

   到场 = 链路连续在线 >= unlockStabSec（默认 2 秒）
   离开 = 断开持续 >= leaveSec（0~20 秒，用户可设）

   没有采样窗、没有中位数、没有投票、没有阈值。链路层已经替我们做过
   CRC/重传/超时，应用层再猜一次只会把「通」猜成「远」。
   ══════════════════════════════════════════════════════════════════════ */

static volatile bool g_present = false;
static volatile bool g_leaving = false;
static volatile bool g_hold = false;
static volatile int g_evt = PROX_EVT_NONE;

static volatile uint32_t g_linkSince = 0;   // 当前链路起点（0=没连）
/* ★★★ v3.04：最近一次 ARRIVE 判定时刻。
   用途只有一个 —— 耗时统计里「判定 → 开锁」这一把尺子。
   以前记的是 hidLinkUpMs()（最老那条可信链路的在线时长），手机开机就连着的话
   那个数会一路涨到几分钟，显示成「连上→开锁 15.5 秒 / 40 分 12 秒」，
   跟用户实际感受到的「我走近了多久车才开」完全不是一回事。 */
static volatile uint32_t g_arriveAt = 0;
static volatile uint32_t g_lostSince = 0;   // 本次断开起点（0=没断）
static volatile uint32_t g_lastUpMs = 0;    // 最后一次确认在线
static volatile uint32_t g_leaveStart = 0;
static volatile uint32_t g_leaveWin = 15;
/* ★ v2.44：最近一次发 LEAVE 的时刻。用来区分「链路抖了一下」和「人真走了又回来」，
   见 proxCancelLeave()。0 = 本次布防后还没发过 LEAVE。 */
static volatile uint32_t g_leaveDropMs = 0;
/* ★★★ v2.65：本次开机后「是否亲眼见过链路不在线」。
   解锁改成只看连接之后，光有 g_linkSince 不够 —— 命令跑完 judge resume、
   改参数 rearm 都会把 g_linkSince 重置成现在，链路其实一直没断，
   两秒后就会补一个 ARRIVE 把车解开。加这道闩：必须真的看见过「不在线」，
   下一次上线才算一次新的到达。它不是信号判定，是链路沿判定。 */
static volatile bool g_sawDown = false;

/* ★★★ v2.66（用户 2026-12-09 定案）：
   「从上锁到断开信号这个中间，不再做任何的解锁上锁。默认它就是断开的。
    除非下一次重新连接上。」

   上锁那一刻把在场判死。即使手机链路还连着（按 RSSI 判离锁车时刻意不断链），
   也一律按「已断开」走：不发 ARRIVE、不补解锁、不重复锁。
   只有亲眼看见手机链路真的掉了，才解除封闩；下一次连上 = 一次新的到达。

   ★ 解闩必须看 hidPhoneConnected()，不能看 upNow()：RSSI 判离会让 upNow()
     变 false 而链路还在 —— 那正是「上锁后信号还没断」要封住的情况。
     用 upNow() 解闩等于根本没封。 */
static volatile bool g_postLock = false;
/* ★★★ v2.72：最近一次上锁的时刻。用于「上锁后重新武装自动上锁」的等待：
   刚锁完那几秒 RSSI 还在跳，立刻武装会让抖动再锁一次；等满
   PROX_UNLOCK_GUARD_MS 再武装，人还在车边才恢复。 */
static volatile uint32_t g_lockAt = 0;

/* ★★★ v2.71：最近一次「解锁已经发出去」的时刻。
   解锁之后 PROX_UNLOCK_GUARD_MS 内一律不许自动上锁（见 proxLoop 断开分支）。
   0 = 本次开机还没解锁过。 */
static volatile uint32_t g_unlockAt = 0;
static uint32_t g_guardLogAt = 0;
/* ★★★ 3.39：本地主动关车机链路之后的自证宽限窗。
   12-13 现场（20:05 日志）：keep idle close 15 秒一到，EE:F6 / 80:5F / 7C:18
   三条 GATTS 链路在同一毫秒全部以 0x16（本地主机终止）掉线，2.5 秒后一起
   自动回连 —— 每 20 秒整一轮。判定层只看到「断了 2.5 秒 ≥ 离开窗 2 秒」，
   于是锁车 → 回连稳 1 秒 → 解锁 → 再断，车自己反复又锁又开。
   自己掐的链路不能当「人走了」用：4 秒内不开离开窗。 */
static volatile uint32_t g_selfGraceUntil = 0;
/* ★★★ v2.92：「稳满了但读数没上穿」的日志节流（排查解不开的原因） */
static uint32_t g_nearLogAt = 0;

/* ★★★ v2.67：
   · g_linkWasUp —— 上一次观测到的手机链路电平。proxLoop 在检查 g_hold 之前更新，
     所以「车控链执行期间」的掉链沿也看得见。v2.66 把解闩放在 g_hold return 之后，
     锁车链那 3~8 秒里手机断了又连回来，设备完全没记到 → 封闩永远解不掉。
   · g_holdDown —— 这段冻结里（含冻结开始那一刻）到底有没有见过「不在线」。
     解冻时用它决定 g_sawDown，而不是无条件清掉：链跑的时候手机真的断过又回来，
     那也是一次新到达，不该被 resume 吞掉；链跑之前一直连着，才不算到达。 */
static bool g_linkWasUp = false;
static bool g_holdDown = false;

static SemaphoreHandle_t g_mux = nullptr;

/* ★ v2.45：「人真的在附近吗」。
   hidPhoneConnected() 只回答「链路在不在」——手机上楼、人走到 70m 外，
   链路照样在。RSSI 判离后这里返回 false，让后面的状态机按「人不在」走。

   ★ 监督修正（P1）：这里刻意**不去断链路**。上一版说好的「锁完主动断链」
   被否决：v1.62 的实测记录写着，主动断一条链路会在 100ms 内把另一条 HID
   一起带走，日志现场是 `link down -> LEAVE -> 锁车 -> 重连 -> ARRIVE -> 解锁
   -> 又断` 三连循环 —— 判定层不该去碰射频。
   ★ v2.65：解锁已不再看 RSSI（连上即解，见 proxLoop 的 ARRIVE 分支）；
   RSSI 只负责判离，upNow() 里的 rssiAway() 就是「判离后别再假装在线」。 */
static bool upNow() {
  if (rssiAway()) return false;
  return hidPhoneConnected();
}

/* ★ v2.45：断链时刻回拨。
   离开时间必须是「用户设的秒数」这一个口径，不能叠两个窗口：
     · 控制器宣布超时（0x08）→ 回拨一个 LINK_SUP_TOUT（从最后一次听到手机算）
     · RSSI 已判离 → 回拨整个 leaveSec（这窗口已经在 RSSI 那边确认过了）
   两者不叠加，取大的那个。 */
static uint32_t lostBackMs(uint32_t now) {
  uint32_t back = 0;
  if (hidLastGoneReason() == 0x08 && (uint32_t)(now - hidLastGoneMs()) <= 1500UL) {
    back = hidLinkTimeoutMs();
  }
  uint32_t win = cfgLeaveSec();
  if (win > 20) win = 20;
  if (rssiAway() && win > 0) {
    uint32_t b2 = win * 1000UL + 200;
    if (b2 > back) back = b2;
  }
  return back;
}

static void postEvt(int e) {
  if (g_mux) xSemaphoreTake(g_mux, portMAX_DELAY);
  g_evt = e;
  if (g_mux) xSemaphoreGive(g_mux);
}

void proxBegin() {
  if (!g_mux) g_mux = xSemaphoreCreateMutex();
  /* ★ v2.67：开机时按「链路本来就断着」起算，但**只在链路真的断着**时才算。
     v2.65 之后 g_sawDown 的含义是「亲眼见过链路不在线」；开机这一刻链路要是
     已经连着（软复位前就挂着），那不算一次新的到达。 */
  g_sawDown = !hidPhoneConnected();
  g_linkWasUp = hidPhoneConnected();
  g_postLock = false;
  g_unlockAt = 0;
  logAdd("prox: link-state only (no rssi)");
}

/* ★★★ v2.66：任何一条上锁帧提交时调用（自动离开 / 按距离 / 手动）。
   ★ v2.67：链路此刻已经断了就没什么可封的 —— 下一次连上本来就是一次新到达。
     只有「链路还在」才需要封住，等它真掉一次（掉链沿在 proxLoop 顶部记，冻结期
     间也看得见）。v2.66 无条件上闩，结果锁车链跑的时候手机断过又连回来，
     闩就永远解不掉。 */
void proxNoteLockSent() {
  /* ★ 3.43：波形竖线移到 ble_key 真正 writeFrame 那一拍（见 ble_key.cpp
     cmd 0x%02X sent 处）。这里只维护判定状态，不再打点 —— 排链不等于发出。 */
  bool linkUp = hidPhoneConnected();
  g_postLock = linkUp;
  g_lockAt = millis();
  if (!g_lockAt) g_lockAt = 1;
  g_present = false;       // 默认按断开：补解锁、冷静期、界面全部按不在场
  g_leaving = false;
  g_leaveStart = 0;
  g_leaveDropMs = 0;       // 上锁后没有「刚发的 LEAVE」可撤销
  logAdd(linkUp ? "lock: seal until relink" : "lock: link already down");
}

/* ★★★ v2.67：App 手动解锁成功。
   以前 A:unlock 只发帧，不碰判定层：present 一直是 false，于是这一趟
   手动开完、人走开，prox 直接 `if (!g_present) return;` —— 永远不自动锁车。
   手动开的门也是「我们开的门」：恢复在场、解闩、把之前那次离开作废。 */
void proxNoteUnlockSent() {
  /* ★ 3.43：同上，竖线在 ble_key 写帧处打，这里只维护在场状态。 */
  g_postLock = false;
  g_present = true;
  g_sawDown = false;
  g_leaving = false;
  g_leaveStart = 0;
  g_leaveDropMs = 0;
  /* ★★★ v2.71：解锁后 15 秒保护期从这里起算；同时把 RSSI 侧的「已判离」
     闩锁和弱计时清掉 —— 解锁之前攒的弱证据不许跨过这次解锁去锁车。 */
  g_unlockAt = millis();
  if (!g_unlockAt) g_unlockAt = 1;
  g_lostSince = 0;
  rssiNoteUnlock();
  logAdd("unlock: present");
  logf("unlock guard %us (no auto lock)", (unsigned)(PROX_UNLOCK_GUARD_MS / 1000));
}

bool proxUnlockArmed() { return !g_postLock; }

/* 冻结/解冻。解冻时把两个计时器都重置到「现在」：
   冻结期间发生的断链/回连不算证据，否则一次车控链跑完就会立刻补一个
   LEAVE（把车锁上）或 ARRIVE（把车打开）。 */
void proxSetHold(bool on) {
  if (g_hold == on) return;
  g_hold = on;
  if (on) {
    /* ★ v2.67：冻结开始那一刻就已经是「不在线」，也算这段冻结里见过断开。
       锁车链正是从链路已经断掉的时候开始的。 */
    g_holdDown = !hidPhoneConnected();
    logAdd("judge pause");
    return;
  }
  uint32_t now = millis();
  bool up = upNow();
  g_linkSince = up ? now : 0;
  g_lostSince = up ? 0 : (now - lostBackMs(now));
  /* ★ v2.67：冻结期间真掉过链（或者冻结开始时就是断的）⇒ 保留「见过不在线」，
     下一次连上要能算到达；一直连着 ⇒ 命令后 resume 不能当成新到达。 */
  g_sawDown = g_holdDown;
  g_holdDown = false;
  g_leaving = false;
  g_leaveStart = 0;
  logAdd("judge resume");
}

bool proxHeld() { return g_hold; }

void proxLoop() {
  static uint32_t last = 0;
  /* 50ms 看一眼链路状态。这里不碰射频，成本就是一次 bool 读。 */
  if (millis() - last < 50) return;
  last = millis();
  panicSupInit();

  /* ★★★ v2.67：链路沿必须在 g_hold 之前更新。
     车控链执行期间判定是冻结的，但「手机真的掉过一次」是物理事实，不会因为
     冻结就不存在。封闩靠它解；解冻时的 g_sawDown 也靠它区分
     「链跑的时候断过又回来（新到达）」和「一直连着（命令后的假到达）」。 */
  bool link = hidPhoneConnected();
  if (g_linkWasUp && !link) {
    g_sawDown = true;
    if (g_hold) g_holdDown = true;
    if (g_postLock) {
      g_postLock = false;
      logAdd("relink armed (link down)");
    }
  }
  g_linkWasUp = link;

  if (g_hold) return;

  uint32_t now = millis();
  bool up = upNow();

  /* ★★★ 3.46：去掉里面的 cfgRssiUnlockThr()!=0 前置。
     3.45 只有「解锁阈值开关打开」才走这条解闩路 —— 而 Lite 一键推荐的
     「连接即解锁 + 阈值上锁」正是解锁阈值关闭(unlockThrOn=0)！于是按
     距离锁车后链路不断 → 封闩永不解开 → 人站回门边也永远不发 ARRIVE
     = 必罚站。rssiAway 本身只由上锁阈值产生，与解锁阈值开关无关。 */
  if (g_postLock && g_lockAt &&
      (uint32_t)(now - g_lockAt) >= 5000UL && rssiAway()) {
    g_postLock = false;
    g_sawDown = true;        // 这也是一次「真的不在线」，下一条到达算新到达
    logAdd("relink armed (rssi away)");
  }

  if (up) {
    g_lastUpMs = now;
    g_lostSince = 0;
    if (!g_linkSince) {
      g_linkSince = now;
      logf("link up");
    }
    /* ★ v2.66：上锁封闩期间即使链路连着、稳满时间也不许 ARRIVE。 */
    /* ★★★ v2.72：封闩只封「解锁」，不能把「上锁」也一起封死。
       2210 日志：143.6 锁车（误锁）→ 人从车里把门打开 → 294.9 走远、
       311 蓝牙断了，车一直没锁。因为封闩把 present 按成 false，
       `if (!g_present) return;` 让离开判定整段失效 —— 车开着的状态，
       设备永远不锁。现在：锁满 15 秒后，只要链路在、判定不 away、
       稳满解锁稳定时间，就把 present 重新武装（只恢复上锁能力）。
       这里绝不产生 ARRIVE：g_sawDown 仍只认物理链路沿，g_postLock 也还立着，
       所以不会把车解锁 —— 只会让「人走了」这件事重新能锁。 */
    if (g_postLock && !g_present && g_lockAt &&
        (uint32_t)(now - g_lockAt) >= PROX_UNLOCK_GUARD_MS) {
      uint32_t stable2 = cfgUnlockStabSec() * 1000UL;
      /* ★★★ 3.45：重新武装还必须「人真的在围栏内」。
         以前只看链路在 + 稳满，人在十米外（链路挂着但读数 -95）也会被
         武装成 present=true —— 这一个 true 就把下一次走近的 ARRIVE 吞了：
         人回到车边，present 已经是 true，永远不会再发解锁。 */
      if (now - g_linkSince >= stable2 && rssiNearOk()) {
        g_present = true;
        logAdd("lock re-arm (no unlock)");
      }
    }
    if (!g_present && g_sawDown && !g_postLock) {
      uint32_t stable = cfgUnlockStabSec() * 1000UL;
      /* ★★★ v2.92：解锁阈值开关打开时，除了「断过又回来 + 稳满」，还必须
         读数真的上穿了解锁线（rssiNearOk）。原因是链路重建那一秒：
         新的 RSSI 槽还没样本，away 恒 false，upNow() 直接 true ——
         手机在十几米外重连也会在 2 秒后把车解开（v2.52 那次事故）。
         开关关闭时 rssiNearOk() 恒 true，行为回到 v2.65「连上就解」。 */
      if (now - g_linkSince >= stable && rssiNearOk() && now >= g_panicSupUntil) {
        /* ★★★ v2.65（用户 2026-12-09 定案）：**解锁不再判任何信号值**。
           用户原话：「解锁不需要判断信号值，只要连接上就解锁。锁车才需要判定
           信号值，因为锁车距离太远了；手机断联时间太长了，但解锁手机连接
           本来就需要很长时间，可能人已经走到车跟前了。」
           现场日志 1749：连上后 med 稳在 -81、解锁线 -79，差 2dB，设备
           在门口干等 20 秒；最后是手机信号自己抬到 -79 以上才开门。
           判定层再准，也不该让「已经连上」的人站在门口等一个 dB 数。
           现在：链路在（upNow 已排除车机链路）+ 认证通过 + 稳满
           「解锁稳定时间」→ ARRIVE。信号只用于锁车，不参与开门。
           ★ v2.92：上面这段是「解锁阈值开关关闭」时的口径；开关打开时
           用户明确要求看阈值上穿，恢复信号闸门。
           g_sawDown 保证这是「断过又回来」的新链路，不是命令/resume
           把计时器重置出来的假到达。 */
        g_present = true;
        g_leaving = false;
        g_leaveStart = 0;
        g_arriveAt = now;              // ★ v3.04：本次「判定到场」的时刻
        tmsMark(TMS_ARRIVE);           // ★ 3.05：分步耗时
        /* ★ 3.07：判定到场 = 人已在车边，射频全让给车机。
           预热若已排队/已在跑，bleWarmNow 会自己跳过；这里只补「还没开始连」的情况。 */
        bleCarPrio(15000);
        bleWarmNow();
        postEvt(PROX_EVT_ARRIVE);
        logf("ARRIVE link=%lums stab=%lus med=%d unlock=%d near=%d warm=%d",
             (unsigned long)(now - g_linkSince), (unsigned long)(stable / 1000),
             rssiMed(), cfgRssiUnlockThr(), (int)rssiNearOk(), (int)bleWarmState());
        g_sawDown = false;
      } else if (now - g_linkSince >= stable) {
        /* ★★★ v2.92：链路已经稳满、但读数还没上穿解锁线 —— 这是「解不开」
           的唯一原因，必须留下证据（5 秒一条，不刷屏）。否则现场只能说
           「没开」，没法判断是信号不够、还是样本还没攒够。
           排查口径：
             med 比 unlock 小 2~8dB  → 人就在车边，纯粹是阈值填太深，调浅一点
             n=0 / med=-127          → 还没拿到读数（链路刚建，再等两三秒）
             med 远小于 unlock       → 手机读数本身进不到这条线，调浅或关掉开关 */
        if ((uint32_t)(now - g_nearLogAt) >= 5000) {
          g_nearLogAt = now;
          logf("ARRIVE wait link=%lums med=%d unlock=%d near=%d",
               (unsigned long)(now - g_linkSince), rssiMed(),
               cfgRssiUnlockThr(), (int)rssiNearOk());
        }
      }
    }
    return;
  }

  /* ── 链路断开 ─────────────────────────────────────────────────── */
  /* ★ v2.67：解闩已经挪到函数最上面（冻结期间也要看得见）。
     ★ v2.67：「见过不在线」只认真正的链路沿（函数最上面那段），这里**不再**置位。
       以前这里无条件置 g_sawDown = true，而 up=false 也包括「RSSI 判离但链路还连着」：
       站在车边信号抖一下（人一步没动、链路一直没断）就被记成「见过不在线」，
       信号回来 2 秒后补一个 ARRIVE —— 把锁着的车解开。改参数后的 rearm 同理。 */
  if (g_linkSince) {
    g_linkSince = 0;
    /* ★ v2.42（用户 12-08：「断联时间就是用户设的离开判定时间，你为什么又加 6 秒」）
       控制器要连续丢 6 秒包才把链路标成断开（LINK_SUP_TOUT）。以前 g_lostSince
       取的是「宣布断开」这一刻，于是用户设 2 秒，实际是「离开后 8 秒」才锁。
       这里只在 0x08（连接超时）时把起点回拨一个超时窗 —— 等于从「最后一次听到
       手机」起算，用户设几秒就是几秒。对端主动断（0x16/0x13）没有这段空窗，
       一律不回拨，避免提前锁车。 */
    uint32_t back = lostBackMs(now);
    g_lostSince = now - back;
    logf("link down%s", rssiAway() ? " (rssi away)" : "");
  }
  if (!g_present) return;

  /* ★★★ 3.39：宽限窗内（本地刚关过车机链路）的断链不算离开。
     手机链路是自己被连坐带走的，2 秒后 0x16/回连都只是余波；
     这里把离开计时贴着「现在」走，窗一过就从当下重新数 leaveSec。 */
  if (g_selfGraceUntil && (int32_t)(now - g_selfGraceUntil) < 0) {
    g_lostSince = now;
    if (g_leaving) {
      g_leaving = false;
      g_leaveStart = 0;
    }
    return;
  }

  /* ★★★ v2.71：解锁后的上锁保护期。
     2207 日志：141.4 解锁 → 142.2 RSSI 判离 → 143.6 就把车锁了（1.8 秒）。
     根因不是判据不准，是**离开窗倒着穿回了解锁之前**：RSSI 判离后
     lostBackMs() 把断链时刻回拨 leaveSec+0.2 秒，正好落进解锁前那段
     「手机在兜里、读数 -85」的时间，1 秒就够格。
     这里把「上锁」的最早时刻钉死在解锁 + PROX_UNLOCK_GUARD_MS：
       · 保护期内不想离开窗、不改 present，只把 g_lostSince 拉到「现在」；
       · 保护期一过，离开窗从那一拍重新数 leaveSec 秒（不吃任何回拨）。
     手动锁不经过这里（carKeyManual 另有路径），所以「我要锁」随时生效。 */
  if (g_unlockAt) {
    uint32_t age = (uint32_t)(now - g_unlockAt);
    if (age < PROX_UNLOCK_GUARD_MS) {
      g_lostSince = now;
      if (g_leaving) {
        g_leaving = false;
        g_leaveStart = 0;
      }
      if ((uint32_t)(now - g_guardLogAt) >= 5000) {
        g_guardLogAt = now;
        logf("unlock guard left=%us (no auto lock)",
             (unsigned)((PROX_UNLOCK_GUARD_MS - age) / 1000));
      }
      return;
    }
  }

  uint32_t win = cfgLeaveSec();
  if (win > 20) win = 20;
  if (!g_leaving) {
    g_leaving = true;
    g_leaveStart = now;
    g_leaveWin = win;
    logf("leave win %lus", (unsigned long)win);
  } else {
    /* ★ v1.86（红蓝对抗 R-PROX-07）：窗已经开始了就按开始那刻的值走完。
       以前每圈重读 cfgLeaveSec()，用户在倒计时里把「离开判定」从 15 秒改
       成 0 秒，车会毫无预告地立刻上锁，而界面还在显示剩 9 秒。 */
    win = g_leaveWin;
  }
  uint32_t gone = (now - g_lostSince) / 1000;
  if ((win == 0 || gone >= win) && now >= g_panicSupUntil) {
    g_present = false;
    g_leaving = false;
    g_leaveStart = 0;
    /* ★ 3.31：判离后作废上一次到场锚点。否则几十分钟后某次没有新 ARRIVE 的
       解锁会拿这个旧锚点算耗时，界面上就出现「上次解锁 几百秒」。 */
    g_arriveAt = 0;
    tmsMark(TMS_AWAY);                 // ★ 3.05：分步耗时（判离成立）
    postEvt(PROX_EVT_LEAVE);
    g_leaveDropMs = now;
    logf("LEAVE drop %lus", (unsigned long)gone);
  }
}

int proxTakeEvent() {
  int e = PROX_EVT_NONE;
  if (g_mux) xSemaphoreTake(g_mux, portMAX_DELAY);
  e = g_evt;
  g_evt = PROX_EVT_NONE;
  if (g_mux) xSemaphoreGive(g_mux);
  return e;
}

bool proxPresent() { return g_present; }

void proxNoteSelfDrop() {
  g_selfGraceUntil = millis() + 4000UL;
  if (!g_selfGraceUntil) g_selfGraceUntil = 1;
  logAdd("self drop -> no leave 4s");
}

/* ★★★ v3.04：距「判定到场（ARRIVE）」过了多少毫秒（0xFFFFFFFF = 本次开机还没有过）。
   只用于统计，不参与任何判定。 */
uint32_t proxArriveAgoMs() {
  if (!g_arriveAt) return 0xFFFFFFFFUL;
  uint32_t now = millis(); if (!now) now = 1;
  return (uint32_t)(now - g_arriveAt);
}

/* ★ v2.35（12-07 21:19 日志「最后一次解锁是他突然自己解锁了」）：
   离开窗到点 → 发 LEAVE（presence 清成 false）→ 500ms 内手机又连回来 →
   SM 把锁车压下去（away probe abort phone-back），但**没有任何人把 presence 恢复**。
   2 秒稳定判定一到，prox 又发一次 ARRIVE ⇒ 车自己解锁、发 0x05。
   日志对照：1929.9 phone gone r=0x16（iPhone 自己断链）→ 1932.0 LEAVE drop 2s
   → 1932.5 probe abort phone-back → 1934.5 ARRIVE link=2031ms → 解锁。

   这里把 presence 无声恢复：那次离开是误判，人一直在原地，既不该锁也不该解锁。
   不 postEvt —— 恢复本身不是事件。

   ★ v2.44（12-08 17:18 日志「走到车边不解锁」）：
   恢复 presence 只在「LEAVE 刚发出去就回来」时成立。人真走了几十秒再回来，
   present 必须保持 false —— 否则等于**假装已经解锁过**，这次到达永远不会发 ARRIVE：
     · 17341.8 HB p=0 pl=2/0  锁车链排上了、首帧还没写（present 已 false）
     · 17382.0 link up        人回来，手机链路认证通过
     · 17382.8 PLAN leave cancel 807ms before first frame → leave cancel
       → 旧代码在这里把 present 置 true → 之后 50 秒没有任何 ARRIVE
   判据用「距上次 LEAVE 多久」：3 秒内 = 抖动；超过 = 人真离开过，
   让稳定判定自己重新发 ARRIVE 去解锁。 */
void proxCancelLeave() {
  if (g_hold) return;
  /* ★ v2.66：上锁封闩期间不存在「撤销离开」这回事 —— 在场被按在断开态，
     任何撤销都不能把它恢复成在场，否则又会补一次解锁。 */
  if (g_postLock) {
    g_leaving = false;
    g_leaveStart = 0;
    logAdd("leave cancel ignored (sealed)");
    return;
  }
  uint32_t now = millis();
  bool up = upNow();
  bool sameMoment = g_leaveDropMs && (uint32_t)(now - g_leaveDropMs) <= 3000UL;
  if (sameMoment) {
    g_present = true;            // 抖动：人一直在，解锁事件本来就已经消费过
    g_sawDown = false;           // ★ v2.65：取消掉的离开不算一次新的到达
  }
  /* else：present 保持 false，g_linkSince 从这一刻重新计时 → 稳定 2 秒后正常 ARRIVE */
  g_leaving = false;
  g_leaveStart = 0;
  g_linkSince = up ? now : 0;
  g_lostSince = up ? 0 : now;
  logAdd(sameMoment ? "leave cancel" : "leave cancel (re-arm arrive)");
}

bool proxLeaving() { return g_leaving; }

uint32_t proxLeaveLeftSec() {
  if (!g_leaving || !g_leaveStart) return 0;
  uint32_t e = (millis() - g_leaveStart) / 1000;
  uint32_t w = g_leaveWin;
  return e >= w ? 0 : (w - e);
}

uint32_t proxLinkUpSec() {
  if (!g_linkSince) return 0;
  return (millis() - g_linkSince) / 1000;
}

uint32_t proxSinceLeaveMs() {
  if (!g_leaveDropMs) return 0xFFFFFFFFUL;
  return (uint32_t)(millis() - g_leaveDropMs);
}

/* ★ 3.36：耗时统计的两个真起点。只读，不参与任何判定。 */
uint32_t proxLinkUpAgoMs() {
  if (!g_linkSince) return 0xFFFFFFFFUL;
  uint32_t now = millis(); if (!now) now = 1;
  return (uint32_t)(now - g_linkSince);
}

uint32_t proxLostAgoMs() {
  if (!g_lostSince) return 0xFFFFFFFFUL;
  uint32_t now = millis(); if (!now) now = 1;
  return (uint32_t)(now - g_lostSince);
}

String proxStatusJson() {
  String j = "{";
  j += "\"present\":" + String(g_present ? "true" : "false") + ",";
  j += "\"leaving\":" + String(g_leaving ? "true" : "false") + ",";
  j += "\"leftSec\":" + String(proxLeaveLeftSec()) + ",";
  j += "\"win\":" + String(cfgLeaveSec()) + ",";
  j += "\"stab\":" + String(cfgUnlockStabSec()) + ",";
  j += "\"link\":" + String(proxLinkUpSec()) + ",";
  j += "\"hold\":" + String(g_hold ? "true" : "false") + ",";
  j += "\"phone\":" + String(upNow() ? "true" : "false") + ",";
  j += "\"peers\":" + String(hidPeerCount()) + ",";
  j += "\"away\":" + String(rssiAway() ? "true" : "false") + ",";
  j += "\"sealed\":" + String(g_postLock ? "true" : "false") + ",";
  j += "\"rssi\":" + rssiStatusJson();
  j += "}";
  return j;
}
