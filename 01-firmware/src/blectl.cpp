#include "blectl.h"
#include "rssitrace.h"
#include "logmac.h"
#include "version.h"
#include "cfg.h"
#include "prox.h"
#include "hid_phone.h"
#include "away.h"
#include "ble_key.h"
#include "byd_frame.h"
#include "logbuf.h"
#include "plan.h"
#include "bootstat.h"
#include "usbcdc.h"
#include "fwota.h"

#include <esp_ota_ops.h>

/* ★ v3.04：main.cpp 里的耗时统计清零（不是 blectl 的职责，单独声明）。 */
void tmClearAll();

/* ══════════════════════════════════════════════════════════════════════
   BLE 控制通道实现要点
   ──────────────────────────────────────────────────────────────────────
   1. 读/写回调跑在 btc_task（栈 3072）。回调里只有 memcpy 和置标志，
      任何 String 拼接、NVS 写入、flash 写入都在主循环做。
      （v1.30 的 PANIC 就是在这个回调里拼状态串拼出来的。）
   2. 响应放在一块 24KB 静态缓冲里，不碰堆 —— 日志 19KB、状态 2KB 都装得下。
      分片读：App 写 R<offset> 指定下一次读的起点，单次最多 480 字节。
   3. 固件升级不走这条通道：B:/E: 整套 BLE 直传已删除（2.89），升级只走
      WiFi（wifi_ota.cpp）。回调里只剩 memcpy 和置标志，永不碰 flash。
   ══════════════════════════════════════════════════════════════════════ */

#define RESP_CAP     24576
#define RESP_HEAD    16
/* 配置写入是一条 k=v&k=v 串（十几个字段），实测 250~320 字节。
   200 会把它截断，后半段字段静默丢失 —— 界面改了不生效就是这么来的。 */
#define CMD_CAP      480


static char g_resp[RESP_CAP];
static volatile size_t   g_respLen = 0;
static volatile size_t   g_respOff = 0;
static volatile uint32_t g_respUntil = 0;    // 0 = 没有响应，读回状态文本
/* ★★★ v1.86（红蓝对抗 R-BCTL-01）：响应缓冲只有一份。
   同一条命令的「写」和「读」必须来自同一条链路 —— 以前两台绑定过的手机
   同时开着配置页时，A 写的命令、B 来读就能读到 A 的日志/配置（而 A 自己
   反而读不到，界面报「读取失败」）。现在记下这条响应属于哪个 conn_id，
   别的链路来读只给只读状态文本。 */
static volatile uint16_t g_respConn = 0xFFFF;

static char g_cmd[CMD_CAP];
static volatile bool g_cmdPend = false;
static volatile uint16_t g_cmdConn = 0xFFFF;   // v1.49：这条命令来自哪条链路
/* ★ 3.17：被后到命令挤掉/覆盖的次数（诊断用）。 */
static uint16_t g_cmdPreempt = 0;
/* ★ 3.17：命令缓冲的写入序号 —— 主循环靠它判断自己拷到的是不是完整一份。 */
static volatile uint32_t g_cmdSeq = 0;








/* ── 响应缓冲 ──────────────────────────────────────────────────────── */
static void respBegin() {
  g_respLen = RESP_HEAD;      // 预留头部，最后回填总长
}
static bool respAdd(const char* s, size_t n) {
  if (g_respLen + n >= RESP_CAP) return false;
  memcpy(g_resp + g_respLen, s, n);
  g_respLen += n;
  return true;
}
static bool respAddStr(const String& s) { return respAdd(s.c_str(), s.length()); }
static void respCommit() {
  /* ★ v1.87（R-FW-BCTL-01）：主循环正在拼响应时，btc_task 收到任意一条非 R 写
     （App 每 4 秒一次的 K:fast 就够）会把 g_respLen 清 0。这里 g_respLen 是
     size_t，0-16 直接下溢成 2^64-16 → memmove 写穿整个 .bss → HardFault 复位。
     OTA 期间命中还会废掉这一轮升级。 */
  if (g_respLen < RESP_HEAD) { g_respLen = 0; g_respOff = 0; return; }
  size_t body = g_respLen - RESP_HEAD;
  char h[RESP_HEAD + 1];
  snprintf(h, sizeof(h), "#%u\n", (unsigned)body);
  size_t hl = strlen(h);
  memmove(g_resp + hl, g_resp + RESP_HEAD, body);
  memcpy(g_resp, h, hl);
  g_respLen = hl + body;
  g_respOff = 0;
  g_respUntil = millis() + 60000;
}

/* ★ v1.86：isSafeQuery() 已删除。
   v1.50 曾计划「未加密链路允许只读诊断」，v1.67 把这条设计整个推翻了
   （未加密 + 没开 BOOT 窗口，读也返回 0 字节）。留着它只会让人以为
   还有一条免鉴权的读通道。 */

/* ── 回调（btc_task）──────────────────────────────────────────────── */
void bctlOnWrite(const uint8_t* d, size_t n, uint16_t connId) {
  if (!n) return;
  /* ★★★ v1.67 安全闸：没加密、又没开 BOOT 窗口，一个字节都不收。
     v1.50 时这里是「没指定我的手机就全放行」，目的是让新机能写配置；
     但它同时也放行了 OTA 数据片和所有命令，等于刷完镜像就没有门。
     现在只留一道物理条件：按过 BOOT（窗口开）才允许未加密写入。
     窗口内仍会催一次加密 —— 配对谈完，链路才进入长期可信。 */
  if (!hidConnEncrypted(connId)) {
    /* 3.50：未加密链路来敲门先记下、让主循环按绑定身份催加密（不再只在配对窗口催）。 */
    hidNudgeEncrypt(connId);
    if (!hidPairWindowActive()) return;
  }


  /* ★ v1.84：R<offset> 只是移动「响应读指针」，没有任何副作用，直接在这里执行，
     不进主循环队列。以前它和 App 紧接着的那次读赛跑：写已经到了协议栈，
     主循环还没消费这条 R，读却先跑完了 —— 读回来的还是上一片，
     拼出来的 JSON 多一段少一段，状态页就「读取失败」。
     （App 写完立刻读，间隔只有几毫秒，靠主循环绝对赶不上。） */
  if (n >= 2 && n <= 12 && d[0] == 'R') {
    long off = 0;
    bool numeric = true;
    for (size_t i = 1; i < n; i++) {
      if (d[i] < '0' || d[i] > '9') { numeric = false; break; }
      off = off * 10 + (long)(d[i] - '0');
      /* ★ v1.87（R-FW-BCTL-07）：上限从 200000 收到缓冲容量。以前超界值会让
         读侧落到 `off >= len ⇒ 归零重放`，App 拼出「正文+正文」，解析必败。 */
      if (off > (long)RESP_CAP) off = RESP_CAP;
    }
    if (numeric) {
      /* ★ v1.87（R-FW-BCTL-02）：不是响应主人，不许挪别人的读指针。 */
      if (g_respConn != 0xFFFF && connId != g_respConn) return;
      g_respOff = (size_t)off;
      g_respUntil = millis() + 60000;
      return;
    }
  }

  /* ★★★ 3.17：命令不能再「静默丢弃」。
     旧写法是「上一条还没被主循环取走 → return，新命令扔掉」。但 App 写完这一笔
     就会立刻读响应，读到的却是**上一条**还留在缓冲里的合法响应（60 秒有效期），
     于是把它当成本条的结果 —— 1212-1637 的 App 日志里「Q:status ← {"per":500,
     "tick":2817,...}」（那是 Q:rt 的 JSON）就是这么来的。用户看到的是
     「时好时坏、读出来的东西不对」。
     现在：后来的覆盖先来的（App 早已放弃上一条，超时会自己重发）；
     只有 K 心跳不抢队列 —— 它不回包，抢了只会把正在跑的大响应当掉。 */
  if (g_cmdPend) {
    if (n >= 1 && d[0] == 'K') return;
    g_cmdPreempt++;
    if ((g_cmdPreempt & 0x0F) == 1) logf("cmd preempt %u", (unsigned)g_cmdPreempt);
  }
  /* ★ v1.84：新命令一进来就把上一份响应作废。否则 App「写完立刻读」那几毫秒
     里读到的还是上一条的尾巴（刚读过日志，19KB 的尾片被当成状态 JSON 解析，
     状态页就报「读取失败 / 读到了但不是 JSON」）。清掉之后，读到的要么是新
     命令的响应，要么是兜底状态文本 —— 不会再串包。 */
  g_respLen = 0;
  g_respOff = 0;
  g_respUntil = 0;
  g_respConn = 0xFFFF;      // v1.86：旧响应的主也一起作废
  size_t k = n < (CMD_CAP - 1) ? n : (CMD_CAP - 1);
  memcpy(g_cmd, d, k);
  g_cmd[k] = 0;
  g_cmdConn = connId;
  g_cmdSeq++;               // ★ 3.17：告诉主循环「这一份是新的，且已写完」
  g_cmdPend = true;
}

size_t bctlOnRead(char* out, size_t cap, uint16_t connId) {
  /* ★ v1.67：读也要过门。特征本身是明文 READ，谁连着都能读；这里按链路挡：
     没加密又没开 BOOT 窗口，返回空 —— 连响应片带状态文本都不给。 */
  if (!hidConnEncrypted(connId) && !hidPairWindowActive()) return 0;
  if (!out || !cap) return 0;
  /* ★ v1.87（R-FW-BCTL-02 / R-FW-KEY-08）：g_respConn 以前只写不读，
     「响应绑定链路」注释写了但没实现 —— 两台绑定过的手机同时在线时，
     B 可以把 A 的 Q:config / Q:log 整段读走（含车 MAC、绑定地址、手机号尾号）。
     现在只有响应主人能读；别人落到下面的状态文本分支。 */
  bool mine = (g_respConn == 0xFFFF || connId == g_respConn);
  if (mine && g_respUntil && millis() < g_respUntil && g_respLen) {
    /* ★★★ v1.84：「已经读完」不能再回 0 字节。
       老逻辑 off == len ⇒ k = 0，App 读到空包就判「设备无响应」；
       更糟的是这次空读还把这 60 秒有效期又续上 —— App 每 5 秒来读一次，
       这份读完的响应就永远不过期，状态页一直读不出来。
       （点一次「读取日志」能好，是因为新命令的 respCommit 把 off 归了零。）
       现在读到尾就自动回到开头，读请求天然可重复，不再有卡死的中间态。 */
    if (g_respOff >= g_respLen) g_respOff = 0;
    size_t off = g_respOff;
    size_t k = g_respLen - off;
    if (k > BCTL_CHUNK) k = BCTL_CHUNK;
    if (k > cap - 1) k = cap - 1;
    memcpy(out, g_resp + off, k);
    out[k] = 0;
    g_respOff = off + k;
    if (k) g_respUntil = millis() + 60000;
    return k;
  }
  const char* s = planStatusCached();
  size_t k = strlen(s);
  if (k > cap - 1) k = cap - 1;
  memcpy(out, s, k);
  out[k] = 0;
  return k;
}

/* ★ v1.66：升级那条链路断了。只置标志 —— btc_task 里绝对不能碰 flash。 */
void bctlOnLinkDown(uint16_t connId) {
  /* ★ v2.45：车机链路持有型临时下车 —— 是它开的就在这儿立刻取消。
     只看 connId，不看对端身份：开着这次临时下车的那条链路断了就必须恢复锁车，
     没有任何宽限窗口（用户明确要求「连接中断必须取消」）。 */
  awayLinkGone(connId);
}

/* ── 配置写入（等价原 /api/config 的 k=v&k=v）──────────────────────── */
static String urlDec(const String& s) {
  String o;
  o.reserve(s.length());
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '+') { o += ' '; continue; }
    if (c == '%' && i + 2 < s.length()) {
      auto hex = [](char x) -> int {
        if (x >= '0' && x <= '9') return x - '0';
        if (x >= 'a' && x <= 'f') return x - 'a' + 10;
        if (x >= 'A' && x <= 'F') return x - 'A' + 10;
        return -1;
      };
      int a = hex(s[i + 1]), b = hex(s[i + 2]);
      if (a >= 0 && b >= 0) { o += (char)((a << 4) | b); i += 2; continue; }
    }
    o += c;
  }
  return o;
}

static bool kvGet(const String& body, const char* key, String* out) {
  String pat = String(key) + "=";
  int p = 0;
  while (p <= (int)body.length()) {
    int e = body.indexOf('&', p);
    if (e < 0) e = body.length();
    if (e > p) {
      String kv = body.substring(p, e);
      if (kv.startsWith(pat)) {
        if (out) *out = urlDec(kv.substring(pat.length()));
        return true;
      }
    }
    if (e >= (int)body.length()) break;
    p = e + 1;
  }
  return false;
}
static int kvInt(const String& body, const char* key, int def) {
  String v;
  if (!kvGet(body, key, &v) || !v.length()) return def;
  return v.toInt();
}

static void copyStr(char* dst, size_t cap, const String& s) {
  size_t n = s.length();
  if (n >= cap) n = cap - 1;
  memcpy(dst, s.c_str(), n);
  dst[n] = 0;
}

static void doConfigSave(const String& body) {
  String v;
  if (kvGet(body, "dkey", &v)) {
    v.trim();
    v.toLowerCase();
    /* ★★★ v1.86（红蓝对抗 R-CFG-01）：这里以前 `v.length() == 0` 也算合法 ——
       App 只要有一次把 dkey 拼成空串（凭据没读到、字段被截断、用户手改 payload），
       这条就把设备根密钥清成空串。后果不是「少一个功能」，而是：
         · awayInit() 拿不到 dkey → 临时下车彻底无效；
         · 车控帧全部签不出来 → 车钥匙变成一块只能读状态的砖。
       而且回包照样 ok:true，用户完全不知道。
       dkey 只能由 32 位十六进制覆盖；空值和畸形值一律忽略。 */
    bool hex32 = (v.length() == 32);
    for (size_t i = 0; hex32 && i < v.length(); i++) {
      char c = v[i];
      if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) hex32 = false;
    }
    if (hex32) copyStr(g_cfg.dkeyHex, sizeof(g_cfg.dkeyHex), v);
    else logf("cfg dkey ignored len=%u", (unsigned)v.length());
  }
  int n;
  n = kvInt(body, "keyNumber", -1);   if (n >= 0) g_cfg.keyNumber = (uint16_t)n;
  if (kvGet(body, "carMac", &v)) {
    v.trim();
    v.toUpperCase();
    /* ★ v2.01：车机 MAC 变了就把「上次连过的地址」缓存作废 ——
       否则新配置指向 A 车，缓存里还是 B 车的地址，第一条指令就发错车。 */
    if (!v.equalsIgnoreCase(String(g_cfg.carMac))) cfgClearCachedAddr();
    copyStr(g_cfg.carMac, sizeof(g_cfg.carMac), v);
  }
  n = kvInt(body, "leaveSec", -1);    if (n >= 0) g_cfg.leaveSec = (uint16_t)constrain(n, 0, 20);
  /* ★ v2.45：上锁判定距离 0=关(只用通断) 1=近 2=中 3=远。独立 key，不进 AppConfig。 */
  n = kvInt(body, "rssiLevel", -1);   if (n >= 0) cfgSetRssiLevel((uint8_t)constrain(n, 0, 3));
  /* ★ v2.50：手动阈值（绝对值 dBm）。-1 = 清除（回到档位换算）/ 0 = 关闭 /
     -110 ~ -30 = 直接用。越界的值整条忽略，不做钳位 —— 免得 -200 被悄悄变成 -110。 */
  n = kvInt(body, "rssiThr", -9999);
  if (n != -9999) {
    if (!cfgSetRssiThr(n)) logf("cfg rssiThr ignored %d", n);
    else logf("cfg rssiThr=%d -> thr=%d on=%d", n, cfgRssiThr(), (int)cfgRssiLockOn());
  }
  /* ★ v2.92：锁车阈值开关（独立）。0 = 那一边只看连接，不看信号值。 */
  n = kvInt(body, "lockThrOn", -1);
  if (n >= 0) {
    cfgSetRssiLockOn(n != 0);
    logf("cfg lockThrOn=%d -> thr=%d", (int)(n != 0), cfgRssiThr());
  }
  /* ★ v2.56：解锁阈值（电子围栏另一条线）。★ v2.92：默认 -80 / 独立开关。
     -1 = 恢复默认 -80 并打开；0 = 关闭（连上即解）；-110 ~ -30 = 直接用。 */
  n = kvInt(body, "unlockThr", -9999);
  if (n != -9999) {
    if (!cfgSetRssiUnlockThr(n)) logf("cfg unlockThr ignored %d", n);
    else logf("cfg unlockThr=%d -> unlock=%d on=%d", n,
              cfgRssiUnlockThr(), (int)cfgRssiUnlockOn());
  }
  n = kvInt(body, "unlockThrOn", -1);
  if (n >= 0) {
    cfgSetRssiUnlockOn(n != 0);
    logf("cfg unlockThrOn=%d -> unlock=%d", (int)(n != 0), cfgRssiUnlockThr());
  }
  /* ★ v2.14：HID 形态（0 键盘 / 1 鼠标 / 2 手柄）。重启后由 hidBegin 建描述符，
     所以这里只落盘；App 会紧接着发 A:reboot。 */
  n = kvInt(body, "hidMode", -1);     if (n >= 0) cfgSetHidMode((uint8_t)constrain(n, 0, 2));
  n = kvInt(body, "ustab", -1);       if (n >= 0) cfgSetUnlockStabSec((uint16_t)constrain(n, 0, 10));
  n = kvInt(body, "keepSec", -1);     if (n >= 0) g_cfg.keepSec = (uint16_t)constrain(n, 0, 3600);
  n = kvInt(body, "unlockEn", -1);    if (n >= 0) g_cfg.unlockEn = (n != 0);
  n = kvInt(body, "lockEn", -1);      if (n >= 0) g_cfg.lockEn = (n != 0);
  n = kvInt(body, "keepConn", -1);    if (n >= 0) g_cfg.keepConn = (n != 0);
  n = kvInt(body, "hiden", -1);       if (n >= 0) hidSetOn(n != 0);
  /* ★ v2.06：release 配置项已作废。车机链路改成强制「用完就丢」，
     老 App 若还下发 release=0，直接忽略（不再有长期保持这个状态）。 */
  n = kvInt(body, "release", -1);
  if (n >= 0) logf("cfg release=%d ignored", (int)(n != 0));

  n = kvInt(body, "lockActs", -1);    if (n >= 0) cfgSetLockActs((uint8_t)constrain(n, 0, 15));
  n = kvInt(body, "lockOrder", -1);   if (n >= 0) cfgSetLockOrder((uint8_t)(n != 0));
  n = kvInt(body, "stepGapMs", -1);   if (n >= 0) cfgSetStepGapMs((uint16_t)constrain(n, 1500, 10000));
  n = kvInt(body, "unlockFlash", -1); if (n >= 0) cfgSetUnlockFlash(n != 0);
  n = kvInt(body, "txp", -1);
  if (n >= 0) { cfgSetTxPower((uint8_t)constrain(n, 0, 8)); hidSetTxPower(cfgTxPower()); }
  /* ★ v2.30：保持长连接（App 手动开关，默认关）。打开后动作链跑完不再断开车机链路、
     空闲也不回收，解锁/锁车帧走热链路；代价是占用蓝牙名额，影响遥控泊车。 */
  n = kvInt(body, "linkHold", -1);
  if (n >= 0) { cfgSetLinkHold(n != 0); logf("cfg linkHold=%d", (int)(n != 0)); }
  n = kvInt(body, "unlockStart", -1); if (n >= 0) cfgSetUnlockStart(n != 0);
  n = kvInt(body, "unlockStartMs", -1); if (n >= 0) cfgSetUnlockStartMs((uint16_t)constrain(n, 0, 30000));
  n = kvInt(body, "startCmd", -1);    if (n >= 0) cfgSetStartCmd((uint8_t)(n == 3 ? 0x03 : 0x02));
  n = kvInt(body, "legacy", -1);      if (n >= 0) cfgSetLegacy(n != 0);
  /* 老钥匙凭据：蓝牙密码 28 hex + 授权手机号。只有老钥匙车才需要，
     DK 车推空值也无害（不参与认证）。 */
  if (kvGet(body, "legacyPwd", &v)) cfgSetLegacyPwd(v);
  if (kvGet(body, "legacyPhone", &v)) cfgSetLegacyPhone(v);

  cfgSave();
  /* ★ v1.90：dkey 变了就立刻重算本机密钥。以前只等下次开机：
     一键配置写完当场读「车机端密钥」还是 {"k":""}，用户只会以为坏了。 */
  if (awayKeyRefresh())
    logf("cfg key ready n=%u", (unsigned)g_cfg.keyNumber);
  else
    logAdd("cfg key empty");
}

/* ── 状态 / 功耗 ──────────────────────────────────────────────────── */
static String statusJson() {
  String j = "{";
  /* v1.59：固件版本。App 配置页进页面自动读，用来核对设备跑的是哪一版；
     老固件没有这个字段，App 会显示「未上报」而不是猜。 */
  j += "\"ver\":\"" CARKEY_FW_VERSION "\",";
  j += "\"release\":" + String(cfgRelEnabled() ? 1 : 0) + ",";
  /* ★ 3.28：配对窗剩余秒数（0 = 没开）。App 的「开启配对窗口」按钮靠它
     变成可关闭的开关，也让 BOOT 键开的窗在界面上看得见。 */
  j += "\"pair\":" + String((unsigned long)(hidPairWindowActive() ? (hidPairWindowLeftMs() / 1000) : 0)) + ",";
  j += "\"prox\":" + proxStatusJson() + ",";
  j += "\"away\":{\"on\":" + String(awayActive() ? "true" : "false") +
       ",\"left\":" + String((unsigned long)awayLeftSec()) +
       ",\"link\":" + String(awayLinkHeld() ? "true" : "false") +
       ",\"mode\":" + String((int)awayMode()) +
       ",\"st\":" + awayStJson() + "},";
  j += "\"ble\":" + bleStatusJson() + ",";
  j += "\"phone\":" + hidStatusJson() + ",";
  /* ★ v2.90：上一次解锁/锁车的耗时（连上→指令、阈值→锁车）。App 直接显示。 */
  j += "\"tm\":" + tmStatusJson() + ",";
  /* ★ v2.90：开机统计（断电/崩溃/看门狗/软重启次数 + 上一轮运行时长）。 */
  j += "\"boot\":" + bootStatJson() + ",";
  j += "\"heap\":" + String(ESP.getFreeHeap()) + ",";
  j += "\"chip\":\"" + String(ESP.getChipModel()) + "\",";
  j += "\"up\":" + String(millis() / 1000);
  j += "}";
  return j;
}

static String powerJson() {
  bool adv   = hidAdvOn();
  int  peers = hidPeerCount();
  int  txp   = (int)cfgTxPower();

  int cpuMa  = (getCpuFrequencyMhz() > 100) ? 40 : 30;
  int advMa  = adv ? (8 + txp * 2) : 0;
  int connMa = peers > 0 ? 12 : 0;
  int raw    = cpuMa + advMa + connMa;
  int total  = raw * 115 / 100;

  String j = "{";
  j += "\"cpu\":" + String(cpuMa) + ",";
  j += "\"ap\":0,";
  j += "\"apOn\":false,";
  j += "\"apCli\":0,";
  j += "\"adv\":" + String(advMa) + ",";
  j += "\"advOn\":" + String(adv ? "true" : "false") + ",";
  j += "\"conn\":" + String(connMa) + ",";
  j += "\"peers\":" + String(peers) + ",";
  j += "\"txp\":" + String(txp) + ",";
  j += "\"total\":" + String(total) + ",";
  j += "\"idle\":" + String((cpuMa + advMa) * 115 / 100) + ",";
  j += "\"up\":" + String(millis() / 1000) + ",";
  j += "\"heap\":" + String(ESP.getFreeHeap()) + ",";
  j += "\"mahDay\":" + String(total * 24L / 1000);
  j += "}";
  return j;
}

/* ── 命令分发（主循环）───────────────────────────────────────────── */
/* ★ v2.45：这条链路是不是「用户手动标记的车机」。
   只认 MAC 白名单，不看 trusted —— 车机可能只是加密配对、没走「钉住我的手机」流程。 */
/* ★★★ 3.23：串口 = 可信。线是你自己插的，等价于「我的手机 + 已加密」。
   其它链路仍然按原来的规则（必须绑定 LTK 加密过）。 */
static bool bctlTrusted(uint16_t connId) {
  if (connId == CTL_CONN_SERIAL) return true;
  return hidConnTrusted(connId);
}

static bool carConnOf(uint16_t connId) {
  return hidConnIsCar(connId);   // bda 和 IRK 真身都查，RPA 车机也能对上
}


static void handleCmd(const char* cmd, uint16_t connId) {
  String s(cmd);
  s.trim();
  if (!s.length()) return;
  /* ★ v1.86：这份响应归这条链路，别的链路来读只给状态文本（R-BCTL-01）。 */
  g_respConn = connId;
  /* v1.60：只要手机这条链路上有命令在跑，就把连接间隔切到快档
     （30ms），读完 20 秒没动静再回 1500ms。放在最前面 ——
     后面每一条分支都可以直接 return，不能漏掉提速。
     ★ 3.56：串口(USB)来的命令不算 —— App 连着 USB 时每 3 秒一次 Q:status 轮询，
     以前每条都调 hidLinkTouch() 把手机那条 BLE 链路反复钉在 30ms 快档，
     待机功耗被顶高（0.09W↔0.18W 来回跳），而 USB 命令的响应走的是 USB 本身，
     提速 BLE 毫无意义。只有真的走在 BLE 链路上的命令才切快档。 */
  bool isSerial = (connId == CTL_CONN_SERIAL);
  if (!isSerial) hidLinkTouch();
  /* ★★★ v1.67：门的定义改了 —— 只有两种链路能说话：
       ① 已经加密的链路（回连的绑定手机）；
       ② BOOT 窗口内的链路（按一下 BOOT 才有的 60 秒，用于首次配对）。
     以前这里有一条 `blankDev = !hidTrustSet()` 的全放行分支：设备只要没指定
     「我的手机」（出厂，或者 USB 刷了整片镜像把 NVS 覆盖掉），任何手机连上来
     都能 Q:config、A:unlock、W:、B:/E: 刷固件。那条分支就是「刷完镜像车敞开」
     的根因，v1.67 整条删除。未加密、又没按 BOOT，一个字节都不处理。 */
  bool connEnc = isSerial || hidConnEncrypted(connId);
  bool pairWin = isSerial || hidPairWindowActive();
  if (!connEnc && !pairWin) {
    logf("ctl deny-unenc %c conn=%u", s[0], (unsigned)connId);
    respBegin();
    respAddStr("ERR:auth");
    respCommit();
    return;
  }

  char c0 = s[0];

  /* ★★★ 3.24：固件升级 / 整片线刷只认数据线。
     蓝牙侧发 O: / F: 一律 ERR:auth —— 这条通道不在加密门里，它比门更硬：
     不是「谁可信」，而是「根本没接这根线」。 */
  if (c0 == 'O' || c0 == 'F') {
    if (!isSerial) {
      logf("ctl deny %c (wired only)", c0);
      respBegin();
      respAddStr("ERR:auth");
      respCommit();
      return;
    }
    fwOtaLine(s.c_str());
    return;
  }

  /* ★ v1.49 / v1.67：高危命令必须来自「我的手机」。
     · A（控车）：只认 trusted —— 必须是用绑定表里的 LTK 加密过的链路，
       窗口里也不行。开门不给「临时授权」。
     · P / W / H（写配置、配对、清绑定）：trusted 或窗口内，配手机要用。 */
  if (c0 == 'P' || c0 == 'W' || c0 == 'H' || c0 == 'A' || c0 == 'N') {
    bool trusted = bctlTrusted(connId);
    bool allow = (c0 == 'A' || c0 == 'N')
                     ? trusted
                     : (trusted || pairWin);
    /* ★ v2.45：白名单车机的 W:away 单独放行。
       它的身份由「加密链路 + 用户在 App 里手动标记的 MAC」共同保证，
       不再依赖 6 位密码签名，也不要求它走手机的「钉住」流程。 */
    /* ★ v2.47：另外放行“已绑定（拿得出老 LTK）的链路”发的无秒数 W:away。
       为什么：车机头部单元的地址会轮换（RPA），白名单按 MAC 存的话一轮换就失效，
       车机再点临时下车就回 ERR:auth。而“能拿得出绑定密钥”本身就是身份证明，
       不依赖地址。认下来之后会当场把它写进白名单（自愈）。 */
    if (!allow && c0 == 'W' && s.startsWith("W:away=") && hidConnEncrypted(connId) &&
        (carConnOf(connId) || bctlTrusted(connId))) allow = true;
    if (!allow) {
      logf("ctl deny %c conn=%u", c0, (unsigned)connId);
      respBegin();
      respAddStr("ERR:auth");
      respCommit();
      return;
    }
  }

  /* ★ 3.54：设备页手动断开的禁连名单只到「下一条指令」为止。
     A/W/P/H（H:kick 自己除外）算指令；查询 Q:/分片读 R:/心跳 K:/清统计 C:
     与页面每 4 秒轮询一律不算 —— 不然刚断开的设备马上被放回来。 */
  if (c0 == 'A' || c0 == 'W' || c0 == 'P' ||
      (c0 == 'H' && !s.startsWith("H:kick"))) {
    hidBlockClear();
  }

  if (c0 == 'R') {                       // 分片读：只移指针
    long off = s.substring(1).toInt();
    if (off < 0) off = 0;
    g_respOff = (size_t)off;
    g_respUntil = millis() + 60000;
    return;
  }

  /* ★ v1.83：K:fast / K:slow —— 配置页心跳，只改连接间隔，不回包。
     不回包是刻意的：这条命令是 App 每 4 秒续一次的旁路心跳，不该占响应缓冲，
     否则会和正在跑的那条 Q:/P: 抢 g_resp。 */
  if (c0 == 'K') {
    String a = s.substring(1);
    while (a.startsWith(":")) a = a.substring(1);
    if (a.startsWith("fast")) hidLinkHold(20000);
    else if (a.startsWith("slow")) hidLinkHold(0);
    return;
  }

  /* ★★★ v3.04：C:stat —— 清零设备运行统计。
     清的是：开机/断电/崩溃/卡死/软重启次数（NVS）+ 上次解锁·锁车耗时（RAM）。
     不清：本次开机的复位原因、判定参数、绑定表、白名单、日志环。
     App 账户页「设备运行状况」的「清除」按钮发这一条。
     只给「我的手机」—— 清零是维护动作，不给任意连上来的链路做。 */
  if (c0 == 'C') {
    if (!bctlTrusted(connId)) {
      logf("ctl deny C conn=%u", (unsigned)connId);
      respBegin();
      respAddStr("ERR:auth");
      respCommit();
      return;
    }
    String a = s.substring(1);
    while (a.startsWith(":")) a = a.substring(1);
    a.trim();
    if (a == "stat") {
      bootStatClear();
      tmClearAll();
      logf("ctl C:stat ok conn=%u", (unsigned)connId);
      respBegin();
      respAddStr("{\"ok\":true}");
      respCommit();
    } else {
      respBegin();
      respAddStr("ERR:unk");
      respCommit();
    }
    return;
  }

  if (c0 == 'Q') {                       // 查询
    String what = s.substring(1);
    if (what.startsWith(":")) what = what.substring(1);
    what.trim();
    respBegin();
    if (what == "awaykey") {
      /* ★ v1.92：车机端要的是 6 位密码（车机端自己用同一套派生算 K）。
         k 仍然回 —— 老 App（3.26.169 及更早）只认 32 位 hex，回上它就不用
         跟着升级：老 App 复制的那串 hex 就是本机的 K，车机端照旧按 32 位存。
         只给「我的手机」（绑定 LTK 加密过的链路），其它一律 ERR:auth。 */
      if (!bctlTrusted(connId)) {
        respAddStr("ERR:auth");
      } else {
        String pin = awayPin();
        String k = awayKeyHex();
        if (pin.length() == 6 && k.length() == 32) {
          respAddStr("{\"pin\":\"" + pin + "\",\"k\":\"" + k + "\"}");
        } else {
          respAddStr("{\"pin\":\"\",\"k\":\"\",\"why\":\"nopin\"}");
        }
      }
    } else if (what == "status") {
      respAddStr(statusJson());
    } else if (what == "config") {
      respAddStr(cfgToJson());
    } else if (what == "power") {
      respAddStr(powerJson());
    } else if (what == "car") {
      /* ★ v2.45：车机白名单。App 用它渲染「当前已标记的车机」列表。 */
      respAddStr(String("{\"n\":") + cfgCarCount() + ",\"list\":\"" + cfgCarToText() + "\"}");
    } else if (what == "phones") {
      /* ★ v1.70：手机清单（绑定表 ∪ 在线链路），App 用它做逐台取消授权。 */
      respAddStr(hidPhonesJson());
    } else if (what == "clients") {
      respAddStr("[]");
    } else if (what == "log") {
      /* ★ v2.18：日志里有开机那行 `away key ready pin=...`（车机侧的 6 位密码），
         以前只要链路加密就整份吐出去 —— 陌生设备在「配对成功、还没被判拒」的
         那几十毫秒里发一条 Q:log 就能带走。现在只给可信链路。 */
      if (!bctlTrusted(connId)) {
        respAddStr("ERR:auth");
      } else {
        /* 直接写进响应缓冲，跳过 19KB 的临时 String。
           ★★★ 3.22：波形页已删，采样只从这里出去 —— 先给采样记录留位，
           再让日志写剩下的部分（logDumpTo 自己会砍最旧的行，不会把
           日志尾巴切断）。 */
        size_t bodyCap = RESP_CAP - RESP_HEAD - 1;
        size_t reserve = 6400;                     // 1200 格 × 最多 5 字符（-100 + 空格）+ 两行头
        size_t logCap  = (bodyCap > reserve + 2048) ? (bodyCap - reserve) : bodyCap;
        size_t n = logDumpTo(g_resp + RESP_HEAD, logCap);
        size_t m = rtrDumpLog(g_resp + RESP_HEAD + n, bodyCap - n);
        g_respLen = RESP_HEAD + n + m;
      }
    } else if (what == "wave") {
      /* ★★★ 3.24：示波器数据。只在数据线上用（蓝牙那条 480B 分片读
         装不下 1200 格），所以这里直接写进响应体，不分片。 */
      size_t bodyCap = RESP_CAP - RESP_HEAD - 1;
      size_t n = rtrDumpJson(g_resp + RESP_HEAD, bodyCap);
      g_respLen = RESP_HEAD + n;
    } else if (what.startsWith("scan")) {
      int sec = 6;
      int p = what.indexOf(':');
      if (p > 0) sec = what.substring(p + 1).toInt();
      if (sec < 2) sec = 2;
      if (sec > 10) sec = 10;
      respAddStr(bleScanDevices((uint32_t)sec * 1000));
    } else {
      respAddStr("ERR:cmd");
    }
    respCommit();
    return;
  }

  if (c0 == 'P') {                       // 保存配置
    /* ★ v1.48：App 发的是 "P:dkey=..&keyNumber=.."，原来把 ":dkey=.." 整段交给
       doConfigSave，kvGet 按 '&' 切片后第一段以 ':' 开头、startsWith("dkey=") 不成立
       ⇒ **dkey 从来没被写进去过**，而回包照样 ok:true（假成功）。
       后面几段（keyNumber/carMac/rssi…）位置靠后不受影响，所以只丢第一项。 */
    String body = s.substring(1);
    while (body.startsWith(":")) body = body.substring(1);
    doConfigSave(body);
    respBegin();
    /* ★ v2.16：回包带上 HID 形态的两个真值 ——
       hidMode = 已落盘（下次开机用），hidRun = 本次开机实际建的。
       两者不等就是「写了没重启」；App 用它给出准确提示，
       避免界面切了手柄、设备还在跑键盘的假成功。 */
    respAddStr(String("{\"ok\":true,\"hidMode\":") + String((int)cfgHidMode()) +
               ",\"hidRun\":" + String((int)hidRunMode()) + "}");
    respCommit();
    return;
  }

  if (c0 == 'W') {                       // 白名单
    String a = s.substring(1);
    respBegin();
    if (a.startsWith(":add,")) {
      uint8_t m[6];
      String mac = a.substring(5);
      if (sscanf(mac.c_str(), "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx",
                 &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) == 6) {
        cfgWlAdd(m);
        respAddStr("{\"ok\":true}");
      } else {
        respAddStr("{\"ok\":false}");
      }
    } else if (a == ":clear") {
      cfgWlClear();
      respAddStr("{\"ok\":true}");
    } else if (a.startsWith(":away=")) {
      /* ★ 3.53（用户）：临时下车统一语义 —— 不区分车机/手机（只要链路加密认证过，
         上面的 trusted 门已经保证），生效就断开钥匙端↔车机链路固定 60 秒。
         命令里的定时只给「拦截指令」用（带秒数→定时拦截；不带秒数→链路持有），
         与断开时长无关：断开时长是死的 60 秒。 */
      String v = a.substring(6);
      int comma = v.indexOf(',');
      bool asCar = carConnOf(connId);
      if (!asCar && comma < 0 && hidConnEncrypted(connId) && bctlTrusted(connId)) {
        uint8_t bd[6];
        /* ★ v2.73：自动认车也过同一道门 —— 只有真配对过的对端才能进白名单。
           钥匙本机不会出现在绑定表里，所以「把钥匙标成车机」这条在这里也走不通。 */
        if (hidConnBda(connId, bd) && hidBondHas(bd) && cfgCarAdd(bd)) {
          char mb[20];
          hidBdaToStr(bd, mb, sizeof(mb));
          logf("away car auto-mark %s", mb);
          asCar = true;
        }
      }
      bool on = false;
      long secRaw = 0;
      int modeRaw = 0;
      if (comma >= 0) {
        /* 定时形式：W:away=<秒>,<方式> —— 定时只管拦截指令，不管断开时长 */
        secRaw = v.substring(0, comma).toInt();
        if (secRaw < 0) secRaw = 0;
        modeRaw = v.substring(comma + 1).toInt();
        on = secRaw > 0 && modeRaw > 0;
      } else {
        /* 链路持有形式：W:away=<方式>（0=取消 1=不锁车 2=可锁只拦熄火） */
        modeRaw = v.toInt();
        on = modeRaw > 0;
      }
      uint8_t mode = (modeRaw >= 2) ? AWAY_MODE_LOCK_OK : AWAY_MODE_BLOCK_BOTH;
      uint32_t pauseSec = 0;
      if (!on) {
        awaySet(0, 0);                     // 取消：内部同时清链路持有型
      } else {
        if (comma >= 0) awaySet((uint32_t)secRaw, mode);   // 定时只作用于拦截
        else awayLinkOn(connId, mode);                      // 不定时：拦截跟链路走
        pauseSec = 60;                                      // 断开固定 1 分钟
        bleLinkPause(pauseSec);
        logf("away on conn=%u m=%d sec=%ld pause=%us", (unsigned)connId,
             (int)mode, secRaw, (unsigned)pauseSec);
      }
      respAddStr("{\"ok\":true,\"on\":" + String(awayActive() ? "true" : "false") +
                 ",\"left\":" + String((unsigned long)awayLeftSec()) +
                 ",\"mode\":" + String((int)awayMode()) +
                 ",\"link\":" + String(awayLinkHeld() ? "true" : "false") +
                 ",\"pause\":" + String((unsigned long)pauseSec) + "}");
    } else if (a.startsWith(":car=")) {
      /* ★ v2.45：车机白名单增删。只给「我的手机」（已钉住密钥的链路）操作 ——
         把一个 MAC 提升成「不参与解锁/上锁 + 可发 W:away」是高权限动作。 */
      if (!bctlTrusted(connId)) {
        respAddStr("ERR:auth");
      } else {
        String m = a.substring(5);
        m.trim();
        if (m == "clear") {
          cfgCarClear();
          respAddStr("{\"ok\":true,\"n\":0}");
        } else {
          bool del = m.startsWith("-");
          if (del) { m = m.substring(1); m.trim(); }
          uint8_t b[6];
          if (sscanf(m.c_str(), "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx",
                     &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6) {
            if (del) {
              cfgCarDel(b);
              respAddStr("{\"ok\":true,\"n\":" + String(cfgCarCount()) + "}");
            } else if (!hidBondHas(b)) {
              /* ★★★ v2.73（用户 2026-12-10 定案）：临时下车只认
                 「手机」或「车机媒体蓝牙」，**绝不允许把车蓝牙钥匙设成判据**。
                 这两类都必须真配对过（在绑定表里）才能进白名单；
                 钥匙本机、别的钥匙、随手填的地址全部在这里挡掉。
                 放进来会连着坏两件事：那只设备从此不参与解锁/上锁，
                 而且多出一个能发 W:away 拦锁车的来源。 */
              logf("car mark reject (not bonded)");
              respAddStr("{\"ok\":false,\"err\":\"notbonded\"}");
            } else {
              cfgCarAdd(b);
              respAddStr("{\"ok\":true,\"n\":" + String(cfgCarCount()) + "}");
            }
          } else {
            respAddStr("{\"ok\":false,\"err\":\"mac\"}");
          }
        }
      }
    } else {
      respAddStr("ERR:cmd");
    }
    respCommit();
    return;
  }

  if (c0 == 'H') {                       // HID 控制
    String a = s.substring(1);
    respBegin();
    String out = "{\"ok\":true}";
    if (a.startsWith(":on=")) {
      hidSetOn(a.substring(4).toInt() != 0);
    } else if (a == ":pair") {
      /* ★★★ 3.23（用户 12-12「App 按钮开启配对功能」）：
         不用再摸 BOOT 键 —— 网页/车机上点一下就直接开 120 秒配窗。
         只给可信链路（手机 LTK 或 USB 数据线），见 handleCmd 顶部的门。 */
      hidOpenPairWindow(120000);
      out = String("{\"ok\":true,\"sec\":120}");
    } else if (a == ":pairstop") {
      hidClosePairWindow();
      out = String("{\"ok\":true}");
    } else if (a == ":kick") {
      /* 旧调用方：不带地址 = 断全部在线手机链路并禁连（兼容保留） */
      int n = hidKick();
      out = String("{\"ok\":true,\"n\":") + n + ",\"block\":true}";
    } else if (a.startsWith(":kick=")) {
      /* ★ 3.54：设备页「断开」—— 只断目标那一台，直到下一次指令前不再回连。 */
      String mac = a.substring(6);
      mac.trim();
      int n = hidKickMac(mac);
      if (n < 0) out = "{\"ok\":false,\"err\":\"mac\"}";
      else out = String("{\"ok\":true,\"mac\":\"") + mac + "\",\"n\":" + n +
                 ",\"block\":true}";
    } else if (a == ":restart") {
      hidRestartAdv();
    } else if (a == ":trust") {
      String e = hidSetTrustHere();
      if (e.length()) out = String("{\"ok\":false,\"err\":\"") + e + "\"}";
    } else if (a == ":untrust") {
      hidClearTrust();
    } else if (a == ":unpair") {
      int n = hidClearBonds();
      out = String("{\"ok\":true,\"n\":") + n + "}";
    } else if (a.startsWith(":unbond=")) {
      /* ★ v1.70：取消单台手机的授权（删绑定 + 断链 + 是「我的手机」就一起清）。 */
      int n = hidRemoveBondMac(a.substring(8));
      out = String("{\"ok\":true,\"n\":") + n + "}";
    } else {
      out = "ERR:cmd";
    }
    respAddStr(out);
    respCommit();
    return;
  }

  if (c0 == 'A') {                       // 动作
    String a = s.substring(1);
    respBegin();
    if (a == ":unlock" || a == ":lock") {
      /* ★ v2.67：走 carKeyManual —— 打断在跑的链、手动解锁恢复在场、
         手动锁上闩并起冷静期。见 main.cpp 里的完整理由。 */
      bool ok = carKeyManual(a == ":unlock", nullptr);
      respAddStr(ok ? "{\"ok\":true}" : "{\"ok\":false,\"err\":\"busy\"}");
    } else if (a == ":reboot") {
      respAddStr("{\"ok\":true}");
      respCommit();
      delay(200);
      ESP.restart();
      return;
    } else if (a == ":link") {
      /* ★ v2.34：立即建链 + 真认证（手动断开后恢复用）。 */
      bleLinkResume();
      respAddStr("{\"ok\":true}");
    } else if (a == ":unlink" || a.startsWith(":unlink=")) {
      /* ★ 3.53（用户）：断开钥匙端↔车机链路，时长固定 60 秒（死的 1 分钟），
         不接受参数改时长；链路只要加密认证过就能发（车机/手机不区分）。 */
      uint32_t sec = 60;
      bool had = bleLinkPause(sec);
      respAddStr(String("{\"ok\":true,\"had\":") + (had ? "true" : "false") +
                 ",\"sec\":" + String((unsigned long)sec) + "}");
    } else {
      respAddStr("ERR:cmd");
    }
    respCommit();
    return;
  }

  respBegin();
  respAddStr("ERR:cmd");
  respCommit();
}

/* ── 初始化与主循环 ───────────────────────────────────────────────── */
void bctlBegin() {
  g_respLen = 0;
  g_respOff = 0;
  g_respUntil = 0;
  g_cmdPend = false;
  {
    const esp_partition_t* run = esp_ota_get_running_partition();
    const esp_partition_t* nxt = esp_ota_get_next_update_partition(NULL);
    logf("part run=%s@0x%x next=%s@0x%x",
         run ? run->label : "?", (unsigned)(run ? run->address : 0),
         nxt ? nxt->label : "-", (unsigned)(nxt ? nxt->address : 0));
  }
  logAdd("bctl: ble cfg/log");
}

void bctlLoop() {
  /* 1. 命令 */
  if (g_cmdPend) {
    /* ★ 3.17：允许后到命令覆盖之后，「取命令」和「写命令」会同时发生。
       以前 g_cmdPend 一为假新写入就被丢掉，这段没有并发；现在有了。
       用序号判断这一份有没有被写手动过：动过就整份作废、下一拍重取，
       绝不把半截命令交给 handleCmd（半截 "A:unlock" 可能被执行成别的）。 */
    g_cmdPend = false;              // 先认领
    uint32_t s1 = g_cmdSeq;
    char buf[CMD_CAP];
    memcpy(buf, g_cmd, sizeof(buf));
    uint16_t cid = g_cmdConn;
    if (s1 != g_cmdSeq) {           // 拷贝期间被新命令改了
      g_cmdPend = true;
      return;
    }
    handleCmd(buf, cid);
  }
}

/* ★★★ 3.23：串口入口。和蓝牙共用 handleCmd，只是在主循环里直接执行、
   响应整段吐出去（不分片、不需要 R<offset> 那种读指针）。 */
void bctlSerialLine(const char* line) {
  if (!line || !*line) return;
  handleCmd(line, CTL_CONN_SERIAL);
  size_t n = g_respLen;
  if (n) {
    size_t off = 0;
    if (g_resp[0] == '#') {
      size_t lim = (n < RESP_HEAD) ? n : RESP_HEAD;
      for (size_t i = 0; i < lim; i++) {
        if (g_resp[i] == '\n') { off = i + 1; break; }
      }
    }
    if (off < n) {
      const char* src = g_resp + off;
      size_t left = n - off;
      int guard = 0;
      while (left > 0 && guard++ < 256) {
        size_t k = left > 1024 ? 1024 : left;
        size_t w = usbcdcWrite(src, k);
        if (w == 0) break;
        src += w;
        left -= w;
      }
      usbcdcWrite("\r\n", 2);
    }
  }
  g_respLen = 0;
  g_respOff = 0;
  g_respConn = 0xFFFF;
}
