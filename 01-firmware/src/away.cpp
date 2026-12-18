#include "away.h"
#include "cfg.h"
#include "crypto_util.h"
#include "logbuf.h"
#include "hid_phone.h"
#include "rssi.h"
#include <esp_system.h>      /* esp_random：首次生成 6 位密码 */

/* ══════════════════════════════════════════════════════════════════════
   v1.81 —— 回到「锁车前看一眼」这一个动作。没有常驻监听，没有长会话。

   广播帧（车机发）：
     company 0x0D0D | 'Q' 'K' ver=1 | act | ttl(min) | seq | mode | 0xA5 | cmac[4]
     cmac = AES-CMAC( K, 前 11 字节 )
     K    = AES-CMAC( "QKAWAY01QKAWAY01", 6 位密码 )   ← v1.92 起，与 dkey 无关
   act: 1=开始  2=停止
   mode: 0=不锁不熄火  1=可锁只拦熄火
   ══════════════════════════════════════════════════════════════════════ */

#define AWAY_PROBE_MS      500UL   /* 单轮接收窗上限，命中即收 */
#define AWAY_START_TO_MS   400UL   /* START_COMPLETE 迟迟不来就判没听到 */
#define AWAY_STOP_TO_MS    300UL   /* 等 STOP_COMPLETE 的上限 */
#define AWAY_MAX_SEC       3600UL
/* ★ v1.85：手机连着车机媒体蓝牙（A2DP/HFP）时，车机射频时隙被音频占走，
   单轮 500ms 里经常一帧广播都挤不进来 → 判 MISS 直接锁车，临时下车形同失效。
   现在 MISS 后让射频喘 350ms，再补一轮 500ms；两轮都没帧才认「车机没在播」。
   代价：媒体蓝牙占用重时，锁车最多晚约 0.9 秒。 */
#define AWAY_PROBE_ROUNDS  2
#define AWAY_RETRY_GAP_MS  350UL

#define AWAY_CMD_ON        1
#define AWAY_CMD_OFF       2

/* ── dkey 派生密钥 ─────────────────────────────────────────────────── */
static bool    g_keyOk = false;
static uint8_t g_key[16];

/* ── App 标志通道（不占射频） ──────────────────────────────────────── */
static uint32_t g_until = 0;
static uint8_t  g_flagMode = AWAY_MODE_BLOCK_BOTH;

/* ── ★ v2.45：车机链路持有型（连接在 = 生效，连接断 = 立刻取消） ── */
static uint16_t g_awayConn = 0xFFFF;   // 开这次临时下车的那条 connId
static volatile bool g_awayByLink = false;

/* ── 本次探测窗 ────────────────────────────────────────────────────── */
static volatile bool     g_hit = false;
static volatile uint8_t  g_hitMode = AWAY_MODE_BLOCK_BOTH;
static volatile uint8_t  g_hitTtlMin = 0;
static volatile uint32_t g_lastRx = 0;
static volatile uint32_t g_advN = 0, g_qkN = 0, g_badN = 0;

static bool     g_armed = false;
static uint32_t g_armMs = 0;      /* awayProbeBegin 时刻（算启动超时） */
static uint32_t g_t0 = 0;         /* SCAN_START_COMPLETE 时刻（窗从这里算） */
static uint8_t  g_round = 0;      /* 当前第几轮（1..AWAY_PROBE_ROUNDS） */
static bool     g_retryPend = false;
static uint32_t g_retryAt = 0;
/* ★ v1.86（红蓝对抗 R-AWAY-05）：上一轮如果没收到 STOP_COMPLETE（controller
   忙、回调丢了），g_scanning 会残留 true。awayProbeBegin 里 scanRequest()
   看到 g_scanning 就直接 return —— 之后每一轮探测都不扫、全部 MISS，
   表现就是「临时下车设了不生效，日志全是 away MISS adv=0」。
   现在 begin 时若发现还在扫，先停；等 STOP_COMPLETE 到了再重开。 */
static bool     g_restartAfterStop = false;

static bool     g_paramsSet = false;
static bool     g_requested = false;
static bool     g_scanning = false;
static bool     g_stopping = false;
static bool     g_stopDone = true;
static uint32_t g_stopMs = 0;

static bool     g_logAdv = false, g_logQk = false;

/* ── v2.00：车机 App 在帧尾追加的 6 字节车况（只显示，不参与判定）──── */
static volatile bool     g_stOk = false;
static volatile uint32_t g_stAt = 0;
static volatile uint8_t  g_stDoors = 0, g_stBelt = 0, g_stHandle = 0;
static volatile uint8_t  g_stPower = 0, g_stGear = 0, g_stLock = 0;
static volatile uint8_t  g_stSpeed = 0xFF, g_stPassN = 0xFF, g_stMask = 0;
static bool     g_stLog = false;

/* 100% 占空：interval == window = 30ms。车机 100ms 一帧，窗内必覆盖。
   ★ v1.85：PASSIVE → ACTIVE。车机改成可连接广播后，我们发 SCAN_REQ，
   它立刻回 SCAN_RSP（内容与主包相同）。A2DP 把广播挤掉一半时，
   solicited 的 SCAN_RSP 往往还能挤进来，命中率翻倍。 */
static esp_ble_scan_params_t g_sp = {
  BLE_SCAN_TYPE_ACTIVE,
  BLE_ADDR_TYPE_PUBLIC,
  BLE_SCAN_FILTER_ALLOW_ALL,
  0x30,                        /* interval 30ms */
  0x30,                        /* window   30ms */
  BLE_SCAN_DUPLICATE_DISABLE,
};

static void scanRequest() {
  if (g_requested || g_scanning) return;
  g_requested = true;
  g_stopDone = false;
  if (!g_paramsSet) {
    esp_err_t e = esp_ble_gap_set_scan_params(&g_sp);
    if (e != ESP_OK) {
      g_requested = false;
      g_stopDone = true;
      logAdd("away scan param err");   // v2.20：可能被协议栈回调间接调用，不许 logf
    }
    return;
  }
  esp_err_t e = esp_ble_gap_start_scanning(0);
  if (e != ESP_OK) {
    g_requested = false;
    g_stopDone = true;
    logf("away scan start err %d", (int)e);
  }
}

static void scanStopReq() {
  if (!g_scanning) { g_stopDone = true; return; }
  if (g_stopping) return;
  g_stopping = true;
  g_stopMs = millis();
  esp_ble_gap_stop_scanning();
}

/* ★ v2.38（2026-12-07 22:02 日志）：控车扫描前给探针让路。
   整机只有一个 GAP 扫描实例：away 探针用 esp_ble_gap_start_scanning，
   车机链路用 BLEScan::start —— 两边同时起，BLEScan::start 直接返回 false，
   于是 blejob 只拿到「半截扫描结果」（日志 fast probe miss 96ms / 278ms，
   接着 scan no target found=2 挑不到车机）。控车比探针优先：这里把探针这一轮
   停掉，探针下一拍会自己重开（poll 里仍有 g_armed 和重试）。 */
void awayScanYield() {
  g_restartAfterStop = false;     // 别在 STOP_COMPLETE 回调里又把扫描抢回来
  if (g_scanning || g_requested) {
    g_requested = false;
    scanStopReq();
  }
}

static bool handleFrame(const uint8_t* f) {
  if (!g_keyOk) return false;
  uint8_t tag[16];
  aesCmac(g_key, f, 11, tag);
  if (memcmp(tag, f + 11, 4) != 0) {
    g_badN++;
    static uint32_t bad = 0;
    if ((++bad % 20) == 1) logAdd("away bad cmac");
    return false;
  }

  uint8_t act = f[3];
  uint8_t ttl = f[4];
  uint8_t mode = (f[10] == 0xA5 && f[9] <= AWAY_MODE_LOCK_OK) ? f[9] : AWAY_MODE_BLOCK_BOTH;

  if (act == AWAY_CMD_OFF) {
    g_hit = false;
    logAdd("away cancel frame");
    return false;
  }
  if (act != AWAY_CMD_ON) return false;

  g_hitMode   = mode;
  g_hitTtlMin = ttl;
  g_lastRx    = millis();
  if (!g_hit) {
    g_hit = true;
    logf("away on ttl=%umin mode=%u", (unsigned)ttl, (unsigned)mode);
  }
  return true;
}

/* ── v2.00：车机 App 在 [15..20] 追加的车况块 ─────────────────────── */
static void handleStatus(const uint8_t* f, int flen) {
  if (flen < 21) return;                 /* 老车机只有 15 字节，整块跳过 */
  const uint8_t* s = f + 15;
  if ((s[0] & 0x80) == 0) return;        /* 有效位没置，说明这帧没带车况 */
  int sum = 0;
  for (int i = 0; i < 5; i++) sum = (sum + s[i]) & 0xFF;
  if (sum != (int)s[5]) { g_stOk = false; return; }

  g_stDoors  = (uint8_t)(s[0] & 0x0F);
  g_stBelt   = (uint8_t)((s[0] >> 5) & 0x01);
  g_stHandle = (uint8_t)((s[0] >> 6) & 0x01);
  g_stPower  = (uint8_t)(s[1] & 0x03);
  g_stGear   = (uint8_t)((s[1] >> 2) & 0x07);
  g_stLock   = (uint8_t)((s[1] >> 5) & 0x01);
  g_stSpeed  = s[2];
  g_stPassN  = (uint8_t)((s[3] >> 4) & 0x07);
  g_stMask   = s[4];
  g_stAt     = millis();
  g_stOk     = true;

  if (!g_stLog) {
    g_stLog = true;
    logDefer(DL_AWAY_ST, nullptr, (uint8_t)g_stMask,
             (uint16_t)(millis() > 0xFFFF ? 0xFFFF : millis()));
  }
}

static void handleAdv(const uint8_t* d, int len) {
  if (!g_armed) return;              /* 窗没开就别解析，免得干扰别的扫描 */
  if (!g_logAdv && len > 0) {
    g_logAdv = true;
    logDefer(DL_AWAY_ADV, nullptr, 0, (uint16_t)len);
  }
  g_advN++;
  int i = 0;
  while (i + 1 < len) {
    int l = d[i];
    if (l == 0) break;
    if (i + 1 + l > len) break;
    const uint8_t* p = d + i + 1;
    if (p[0] == 0xFF && l >= 18) {
      const uint8_t* m = p + 1;
      if ((m[0] | (m[1] << 8)) == 0x0D0D) {
        const uint8_t* f = m + 2;
        int flen = l - 3;                 /* 去掉 type(1) + company(2) */
        if (f[0] == 'Q' && f[1] == 'K' && f[2] == 1) {
          if (!g_logQk) { g_logQk = true; logAdd("away QK frame seen"); }
          g_qkN++;
          if (handleFrame(f)) handleStatus(f, flen);
        }
      }
    }
    i += l + 1;
  }
}

/* ── 对外 ──────────────────────────────────────────────────────────── */
/* ★★★ v1.92（现场 2026-12-05：老钥匙车 dk=无 → 读取密钥恒空 → 临时下车死）：
   密钥来源从「AES-CMAC(dkey,"QKAWAY01")」改成设备自持的 6 位数字：
       K = AES-CMAC( "QKAWAY01QKAWAY01", pin[6] )
   与 dkey 解耦。密码第一次用到时本地生成（避开弱码）并落盘，之后固定；
   App 读出来给车机端输一次，两边算出的 K 一样。
   锁车/解锁时序一个字不动 —— 这里只换了「用哪把钥匙签名」。 */
bool awayKeyRefresh() {
  String pin = cfgAwayPin();
  if (pin.length() != 6) {
    if (g_keyOk) {
      g_keyOk = false;
      memset(g_key, 0, sizeof(g_key));
      logAdd("away key lost (no pin)");
    }
    return false;
  }
  static const uint8_t salt[16] = {'Q', 'K', 'A', 'W', 'A', 'Y', '0', '1',
                                   'Q', 'K', 'A', 'W', 'A', 'Y', '0', '1'};
  uint8_t tag[16];
  aesCmac(salt, (const uint8_t*)pin.c_str(), 6, tag);
  if (g_keyOk && memcmp(g_key, tag, 16) == 0) return true;
  memcpy(g_key, tag, 16);
  g_keyOk = true;
  logf("away key ready pin=%s", pin.c_str());
  return true;
}

/** 保证本机有一串可用的 6 位密码；没有就生成一个并落盘。 */
String awayPin() {
  String p = cfgAwayPin();
  if (p.length() == 6) return p;
  for (int i = 0; i < 32; i++) {
    char b[8];
    snprintf(b, sizeof(b), "%06u", (unsigned)(esp_random() % 900000UL + 100000UL));
    if (!cfgAwayPinValid(String(b))) continue;
    cfgSetAwayPin(String(b));
    logf("away pin new %s", b);
    return String(b);
  }
  logAdd("away pin gen fail");
  return String();
}

void awayInit() {
  awayPin();
  if (!awayKeyRefresh()) logAdd("away off: no pin");
}

void awayOnGap(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t* p) {
  switch (event) {
    case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
      g_paramsSet = (p->scan_param_cmpl.status == ESP_BT_STATUS_SUCCESS);
      if (g_paramsSet && g_requested && !g_scanning) {
        esp_ble_gap_start_scanning(0);
      }
      break;

    case ESP_GAP_BLE_SCAN_START_COMPLETE_EVT:
      g_scanning = (p->scan_start_cmpl.status == ESP_BT_STATUS_SUCCESS);
      if (g_scanning) {
        g_t0 = millis();           /* 窗从「真的开始扫」才起算 */
        /* ★ v2.20：这个回调跑在 btc_task（只剩 320B 栈），不许 logf —— 改成延迟日志。 */
        logDefer(DL_AWAY_SCAN, nullptr, 1, (uint16_t)((g_t0 - g_armMs) > 0xFFFF ? 0xFFFF : (g_t0 - g_armMs)));
      } else {
        g_requested = false;
        g_stopDone = true;
        logDefer(DL_AWAY_SCAN, nullptr, 0, (uint16_t)p->scan_start_cmpl.status);
      }
      break;

    case ESP_GAP_BLE_SCAN_STOP_COMPLETE_EVT:
      g_scanning = false;
      g_stopping = false;
      g_requested = false;
      g_stopDone = true;
      /* ★ v1.86：begin 时被上一轮的残留扫描挡住 → 停干净了再开这一轮。 */
      if (g_restartAfterStop) {
        g_restartAfterStop = false;
        if (g_armed) scanRequest();
      }
      break;

    case ESP_GAP_BLE_SCAN_RESULT_EVT:
      if (p->scan_rst.search_evt == ESP_GAP_SEARCH_INQ_RES_EVT) {
        handleAdv(p->scan_rst.ble_adv, (int)p->scan_rst.adv_data_len);
      }
      break;

    default:
      break;
  }
}

void awayProbeBegin() {
  g_hit = false;
  g_hitMode = AWAY_MODE_BLOCK_BOTH;
  g_hitTtlMin = 0;
  g_advN = 0;
  g_qkN = 0;
  g_badN = 0;
  g_logAdv = false;
  g_logQk = false;
  g_stLog = false;
  g_armed = true;
  g_armMs = millis();
  g_t0 = 0;
  g_round = 1;
  g_retryPend = false;
  g_stopping = false;
  g_requested = false;
  /* ★ v1.86：残留扫描必须先停干净，否则这一轮永远不会开扫（见 g_restartAfterStop）。 */
  if (g_scanning) {
    g_restartAfterStop = true;
    scanStopReq();
  } else {
    g_restartAfterStop = false;
    g_stopDone = true;
    scanRequest();
  }
  logAdd("away probe 500ms");
}

int awayProbePoll() {
  if (!g_armed) return AWAY_PROBE_RUN;
  uint32_t now = millis();

  /* 第一轮没听到 → 喘 350ms 再补一轮（扫描必须先停干净再重开） */
  if (g_retryPend) {
    if ((int32_t)(now - g_retryAt) < 0) return AWAY_PROBE_RUN;
    g_retryPend = false;
    g_round++;
    g_armMs = now;
    g_t0 = 0;
    g_stopping = false;
    g_requested = false;
    g_stopDone = true;
    scanRequest();
    logf("away probe retry r%u", (unsigned)g_round);
    return AWAY_PROBE_RUN;
  }

  /* 手机又连回来 → 人没走，这一拍作废（锁了马上又会解锁）
     ★★★ v2.49（12-09 05:30 日志「一直无法上锁」）：
     这里原来只判 hidConnected()（peerAny，连车机链路也算），而且不看这次
     LEAVE 是怎么来的。RSSI 判离**不会断链路** —— 手机一直连着，只是读数低于
     阈值。于是每次探测的第一拍就命中「手机连着」→ abort → proxCancelLeave()
     把 presence 恢复 → 3 秒后再判一次离 → 再 abort …… 日志里
     `rssi AWAY med=-73 → LEAVE → away probe abort phone-back 0~1ms` 无限循环，
     一条锁车指令都发不出去。
     「手机回来」只有在**链路真的断过**时才是证据；RSSI 判的离，链路本来就
     还在（人已经走远但射频还够得着），这时候连着不构成任何反证。 */
  if (hidPhoneConnected() && !rssiAway()) {
    scanStopReq();
    if (g_scanning || !g_stopDone) {
      if (now - g_stopMs < AWAY_STOP_TO_MS) return AWAY_PROBE_RUN;
    }
    g_armed = false;
    logf("away probe abort phone-back %ums", (unsigned)(now - g_armMs));
    return AWAY_PROBE_ABORT;
  }

  int res = AWAY_PROBE_RUN;
  if (g_hit) {
    res = AWAY_PROBE_HIT;
  } else if (!g_t0) {
    if (now - g_armMs >= AWAY_START_TO_MS) res = AWAY_PROBE_MISS;   /* 扫描没起来 */
  } else if (now - g_t0 >= AWAY_PROBE_MS) {
    res = AWAY_PROBE_MISS;                                          /* 窗到了没听到 */
  }

  if (res == AWAY_PROBE_RUN) return AWAY_PROBE_RUN;

  /* 收窗：必须等 STOP_COMPLETE，扫描真停了才允许锁车链去连 */
  scanStopReq();
  if (g_scanning || !g_stopDone) {
    if (now - g_stopMs < AWAY_STOP_TO_MS) return AWAY_PROBE_RUN;
    g_stopDone = true;          /* 兜底：300ms 还没回就认为已经停了 */
    g_scanning = false;
  }

  if (res == AWAY_PROBE_MISS && g_round < AWAY_PROBE_ROUNDS) {
    g_retryPend = true;
    g_retryAt = millis() + AWAY_RETRY_GAP_MS;
    logf("away miss r%u/adv=%u/qk=%u -> retry", (unsigned)g_round,
         (unsigned)g_advN, (unsigned)g_qkN);
    return AWAY_PROBE_RUN;      /* g_armed 保持 true，下一轮继续 poll */
  }

  g_armed = false;
  if (res == AWAY_PROBE_HIT) {
    logf("away HIT adv=%u qk=%u %ums mode=%u ttl=%umin",
         (unsigned)g_advN, (unsigned)g_qkN, (unsigned)(now - g_armMs),
         (unsigned)g_hitMode, (unsigned)g_hitTtlMin);
  } else {
    logf("away MISS adv=%u qk=%u bad=%u %ums",
         (unsigned)g_advN, (unsigned)g_qkN, (unsigned)g_badN,
         (unsigned)(now - g_armMs));
  }
  return res;
}

void awayLoop() {
  /* App 标志过期 */
  static bool was = false;
  bool now = awayFlagActive();
  if (was && !now) logAdd("away expire -> lock resumed");
  was = now;

  /* 保险：窗开着但主循环没来 poll（不该发生），到点也收掉 */
  if (g_armed && g_t0 && (int32_t)(millis() - (g_t0 + AWAY_PROBE_MS + AWAY_STOP_TO_MS)) >= 0) {
    scanStopReq();
  }
}

bool awayFlagActive() {
  if (g_awayByLink) {
    /* ★ v2.45 自愈：链路已经没了（断开回调漏掉、异常掉线）就当场取消。
       这个分支绝不能返回 true —— 一旦卡住就是「永远不锁车」，是最危险的失败方向。
       每拍查一次 hidConnAlive()，代价只是一次 4 元素数组遍历。 */
    if (!hidConnAlive(g_awayConn)) {
      logf("away link dead conn=%u -> auto off", (unsigned)g_awayConn);
      g_awayByLink = false;
      g_awayConn = 0xFFFF;
      g_flagMode = AWAY_MODE_BLOCK_BOTH;
      logAdd("away off (link dead)");
      return false;
    }
    return true;
  }
  if (!g_until) return false;
  return (int32_t)(millis() - g_until) < 0;
}

bool awayCapable() {
  if (!g_keyOk) awayKeyRefresh();   /* v1.90：dkey 可能在开机之后才写入 */
  return g_keyOk;
}

/* ★ v1.86（红蓝对抗 R-AWAY-07）：以前只看 g_hit，不看时间。
   ttl=5 分钟的那一档，探测结束 5 分钟后 awayLeftSec() 已经回到 0
   （状态页显示「已过期」），但 awayActive() 仍然 true —— 车的锁车动作
   照样被拦住。用户看到 0 秒以为失效了，实际车一直没锁，这是最危险的那种
   「显示与行为不一致」。现在：无限制（ttl=0）恒真，计时档必须还有剩余。 */
bool awayActive() {
  if (awayFlagActive()) return true;
  if (!g_hit) return false;
  if (g_hitTtlMin == 0) return true;
  return awayLeftSec() > 0;
}

uint8_t awayMode() {
  if (awayFlagActive()) return g_flagMode;
  if (awayActive()) return g_hitMode;
  return AWAY_MODE_BLOCK_BOTH;
}

uint32_t awayLeftSec() {
  if (awayFlagActive()) {
    return (uint32_t)((int32_t)(g_until - millis()) / 1000);
  }
  if (g_hit) {
    /* ★ v1.85：ttl=0 = 无限制。以前算出 ttl=0，el>=0 恒真 → left 立刻 0，
       App 看到「已过期」，用户选的无限制被当成 1 分钟甚至 0 秒。
       无限制只由「车机停播/手动关闭/重启」结束，不按时间。 */
    if (g_hitTtlMin == 0) return 86400UL;
    uint32_t el = (millis() - g_lastRx) / 1000;
    uint32_t ttl = (uint32_t)g_hitTtlMin * 60UL;
    return el >= ttl ? 0 : (ttl - el);
  }
  return 0;
}

void awayClear(const char* why) {
  /* ★★★ v1.86（红蓝对抗 R-AWAY-19）：ARRIVE 只清「这次探测的命中缓存」，
     不再动 App 下发的标志通道 g_until。
     老逻辑一回来就把 g_until 清掉 —— 用户选「无限制」后只要手机短暂回连
     一次（等红灯、去后备箱拿东西），临时下车就被无声取消，而界面上根本没
     人点过停止；用户明确说过结束条件只有「手动停 / 车机重启」。
     标志通道按自己的 ttl 自然到期，探测命中缓存每次 LEAVE 都会重新问车机。 */
  bool flag = awayFlagActive();
  g_hit = false;
  g_armed = false;
  scanStopReq();
  logf("away hit cleared %s%s", why ? why : "", flag ? " (flag kept)" : "");
}

void awaySet(uint32_t sec, uint8_t mode) {
  if (sec == 0) {
    /* ★ v2.45：取消要连链路持有型一起清 —— 否则车机发的 W:away=0
       只清了定时通道，链路型还挂在那儿继续拦锁车。 */
    bool hadLink = g_awayByLink;
    g_awayByLink = false;
    g_awayConn = 0xFFFF;
    if (g_until || hadLink) {
      g_until = 0;
      g_flagMode = AWAY_MODE_BLOCK_BOTH;
      logAdd(hadLink ? "away cleared (car link off)" : "away cleared cancel");
    }
    return;
  }
  if (sec > AWAY_MAX_SEC) sec = AWAY_MAX_SEC;
  uint32_t at = millis() + sec * 1000UL;
  if (at == 0) at = 1;
  /* 定时通道一开，链路通道让位（两套语义不同时存在，避免谁覆盖谁的歧义） */
  g_awayByLink = false;
  g_awayConn = 0xFFFF;
  g_until = at;
  g_flagMode = (mode == AWAY_MODE_LOCK_OK) ? AWAY_MODE_LOCK_OK : AWAY_MODE_BLOCK_BOTH;
  logf("away set %us mode=%u", (unsigned)sec, (unsigned)g_flagMode);
  logAdd("away on (from app)");
}

/* ══════════════════════════════════════════════════════════════════════
   ★ v2.45：车机链路持有型。时长不再由命令给，由连接活多久决定。
   ══════════════════════════════════════════════════════════════════════ */
bool awayLinkOn(uint16_t connId, uint8_t mode) {
  if (g_awayByLink && g_awayConn == connId) return true;   // 重复写同一条，幂等
  g_awayByLink = true;
  g_awayConn = connId;
  g_until = 0;                                             // 不看时间，只看链路
  g_flagMode = (mode == AWAY_MODE_LOCK_OK) ? AWAY_MODE_LOCK_OK : AWAY_MODE_BLOCK_BOTH;
  logf("away link on conn=%u mode=%u", (unsigned)connId, (unsigned)g_flagMode);
  logAdd("away on (car link)");
  return true;
}

void awayLinkGone(uint16_t connId) {
  if (!g_awayByLink) return;
  /* connId=0xFFFF 是主动清（不是某条链路的断开事件）；
     否则只有「开着这次临时下车的那条链路」断了才算数 ——
     手机链路抖一下不能把车机开的临时下车误取消。 */
  if (connId != 0xFFFF && g_awayConn != connId) return;
  logf("away link off conn=%u", (unsigned)g_awayConn);
  g_awayByLink = false;
  g_awayConn = 0xFFFF;
  g_flagMode = AWAY_MODE_BLOCK_BOTH;
  logAdd("away off (link down)");
}

bool awayLinkHeld() { return g_awayByLink; }

String awayKeyHex() {
  if (!g_keyOk) awayKeyRefresh();   /* v1.90：同上，别让「刚写进去的 dkey」读成空 */
  if (!g_keyOk) return String();
  static const char* hx = "0123456789ABCDEF";
  char out[33];
  for (int i = 0; i < 16; i++) {
    out[i * 2]     = hx[(g_key[i] >> 4) & 0xF];
    out[i * 2 + 1] = hx[g_key[i] & 0xF];
  }
  out[32] = 0;
  return String(out);
}

/* ── v2.00：最近一次收到的车况（只读，给状态接口和日志用）────────── */

String awayStJson() {
  if (!g_stOk) return String("{\"ok\":false}");
  uint32_t ago = (millis() - g_stAt) / 1000UL;
  char b[160];
  snprintf(b, sizeof(b),
           "{\"ok\":true,\"d\":%u,\"p\":%u,\"g\":%u,\"s\":%u,\"b\":%u,\"l\":%u,"
           "\"h\":%u,\"n\":%u,\"m\":%u,\"ago\":%u}",
           (unsigned)g_stDoors, (unsigned)g_stPower, (unsigned)g_stGear,
           (unsigned)g_stSpeed, (unsigned)g_stBelt, (unsigned)g_stLock,
           (unsigned)g_stHandle, (unsigned)g_stPassN, (unsigned)g_stMask,
           (unsigned)ago);
  return String(b);
}
