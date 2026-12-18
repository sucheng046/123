#include "cfg.h"
#include "logmac.h"
#include "legacy_crypto.h"   // lf_norm_mobile：老钥匙手机号归一化

AppConfig g_cfg;
SemaphoreHandle_t g_cfgMux = nullptr;

static Preferences prefs;
/* v2.30：保持长连接的 RAM 副本（NVS 键 lnkhold）。定义必须在 cfgBegin 之前。 */
static bool g_lnkHold = false;

static void setDefault() {
  memset(&g_cfg, 0, sizeof(g_cfg));
  g_cfg.ver = 1;
  /* v1.46：apSsid/apPass 已废弃（WiFi 整块删除），但**字段必须留着**：
     AppConfig 是整块二进制存进 NVS 的，sizeof 一变，cfgBegin 的
     n == sizeof(AppConfig) 就不成立 ⇒ 全部恢复默认 ⇒ 用户的 dkey / 车机 MAC
     / 阈值全部清空。留两个空数组只是几十字节 RAM，代价远小于丢配置。 */
  g_cfg.apSsid[0] = 0;
  g_cfg.apPass[0] = 0;
  g_cfg.wlCount = 0;
  g_cfg.dkeyHex[0] = 0;
  g_cfg.keyNumber = 1;
  g_cfg.carMac[0] = 0;
  strcpy(g_cfg.writeUuid, "42590002-4155-544F-E0A9-E50E24DCCA9E");
  strcpy(g_cfg.notifyUuid, "42590003-4155-544F-E0A9-E50E24DCCA9E");
  g_cfg.leaveSec = 2;      // ★ 3.37：离开确认默认 2 秒（3.32 是 5，更早是 15）
  /* v1.56：两个 RSSI 门限字段已废弃（判定不再读信号），置 0 占位。
     字段不能删 —— 见 cfg.h 的说明：sizeof 一变就丢 dkey / 车机 MAC。 */
  g_cfg.rssiNear = 0;
  g_cfg.rssiFar = 0;
  g_cfg.unlockEn = true;
  g_cfg.lockEn = true;
  /* v1.56：车机链路改为「操作时连、操作完断」，不再有保活窗口。 */
  g_cfg.keepConn = false;
  g_cfg.keepSec = 0;
}

void cfgBegin() {
  if (!g_cfgMux) g_cfgMux = xSemaphoreCreateMutex();
  prefs.begin("carkey", false);
  /* v2.06：老的 relen=false 一律作废。车机链路强制「用完就丢」。 */
  if (prefs.isKey("relen")) prefs.remove("relen");
  /* v2.30：保持长连接（独立键）—— 开机读一次进 RAM，判定/回收路径不再碰 NVS。 */
  g_lnkHold = prefs.getBool("lnkhold", false);
  size_t n = prefs.getBytesLength("cfg");
  if (n == sizeof(AppConfig)) {
    prefs.getBytes("cfg", &g_cfg, sizeof(AppConfig));
    if (g_cfg.ver != 1) setDefault();
  } else {
    setDefault();
    cfgSave();
  }
  /* v1.56：离开窗收到 0~20；老配置里的 5/15/120 都按这个范围归一。 */
  if (g_cfg.leaveSec > 20) g_cfg.leaveSec = 20;

  /* ★ 3.32：离开确认默认值从 15 秒改成 5 秒。只迁移「还是旧默认 15」的
     设备；用户自己设过的 0/6/10/20 一律不动。 */
  if (!prefs.isKey("lv5mig")) {
    if (g_cfg.leaveSec == 15) {
      g_cfg.leaveSec = 5;
      cfgSave();
      CKP("[CFG] leaveSec default 15 -> 5\n");
    }
    prefs.putBool("lv5mig", true);
  }

  /* ★ v2.32：功率档位从 10 档（末尾追加 -15/-18）改成 9 档单调（0=-15 … 8=+9）。
     旧设备里的 8/9 是那两个「追加档」，在新表里会指到 +6/+9（反而最强），
     开机一次性迁移到 0，并记一条日志，之后不再动。
     ★ 3.55：只有 NVS 里真的存着 txp 才迁移。以前 getUChar 带默认 8，
     全新/清过 NVS 的设备会被当成「旧值 8」直接写成 0（最弱档 -15dBm），
     之后 cfgTxPower 的默认值永远轮不到 —— 新固件的默认功率就成了最弱档。 */
  if (!prefs.isKey("txpmig")) {
    prefs.putBool("txpmig", true);
    if (prefs.isKey("txp")) {
      uint8_t old = prefs.getUChar("txp", 8);
      uint8_t fix = old;
      if (old >= 8) fix = 0;
      if (old != fix) prefs.putUChar("txp", fix);
      CKP("[CFG] txp migrate %u -> %u\n", (unsigned)old, (unsigned)fix);
    }
  }
  CKP("[CFG] wl=%d key=%s leave=%us stab=%us txp=%u\n",
                g_cfg.wlCount,
                g_cfg.dkeyHex[0] ? "set" : "empty", (unsigned)g_cfg.leaveSec,
                (unsigned)cfgUnlockStabSec(), (unsigned)cfgTxPower());
}

void cfgSave() {
  if (g_cfgMux) xSemaphoreTake(g_cfgMux, portMAX_DELAY);
  prefs.putBytes("cfg", &g_cfg, sizeof(AppConfig));
  if (g_cfgMux) xSemaphoreGive(g_cfgMux);
}

bool cfgHasKey() {
  return strlen(g_cfg.dkeyHex) == 32;
}

static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

bool cfgDkeyBytes(uint8_t out[16]) {
  if (strlen(g_cfg.dkeyHex) != 32) return false;
  for (int i = 0; i < 16; i++) {
    int h = hexVal(g_cfg.dkeyHex[i * 2]);
    int l = hexVal(g_cfg.dkeyHex[i * 2 + 1]);
    if (h < 0 || l < 0) return false;
    out[i] = (uint8_t)((h << 4) | l);
  }
  return true;
}

bool cfgWlHas(const uint8_t mac[6]) {
  for (int i = 0; i < g_cfg.wlCount; i++)
    if (memcmp(g_cfg.wl[i], mac, 6) == 0) return true;
  return false;
}

void cfgWlAdd(const uint8_t mac[6]) {
  if (cfgWlHas(mac)) return;
  if (g_cfg.wlCount < MAX_WL) {
    memcpy(g_cfg.wl[g_cfg.wlCount], mac, 6);
    g_cfg.wlCount++;
  } else {
    memmove(g_cfg.wl[0], g_cfg.wl[1], 6 * (MAX_WL - 1));
    memcpy(g_cfg.wl[MAX_WL - 1], mac, 6);
  }
  cfgSave();
}

void cfgWlClear() {
  g_cfg.wlCount = 0;
  cfgSave();
}

String cfgWlToText() {
  String s;
  char b[20];
  for (int i = 0; i < g_cfg.wlCount; i++) {
    snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X",
             g_cfg.wl[i][0], g_cfg.wl[i][1], g_cfg.wl[i][2],
             g_cfg.wl[i][3], g_cfg.wl[i][4], g_cfg.wl[i][5]);
    if (s.length()) s += ",";
    s += b;
  }
  return s;
}

static String jesc(const char* s) {
  String o;
  for (const char* p = s; *p; p++) {
    char c = *p;
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((unsigned char)c < 0x20) { char b[8]; snprintf(b, sizeof(b), "\\u%04x", c); o += b; }
    else o += c;
  }
  return o;
}

String cfgToJson() {
  String j = "{";
  /* v1.46：ssid/pass 恒为空串 —— WiFi 已删除。保留这两个键只是为了不让
     旧版 App 的 JSON 解析因为缺字段而报错。 */
  j += "\"ssid\":\"\",";
  j += "\"pass\":\"\",";
  j += "\"wl\":\"" + cfgWlToText() + "\",";
  /* ★ v1.49：dkey 是这台钥匙的根密钥，拿到明文就能在任意设备上克隆一把 ——
     不再回明文，只回「有没有」。写配置时 dkey 仍由 App 的扫码授权流程带全，
     不依赖这条读接口。 */
  j += "\"dkey\":\"" + String(g_cfg.dkeyHex[0] ? "set" : "") + "\",";
  j += "\"keyNumber\":" + String(g_cfg.keyNumber) + ",";
  j += "\"carMac\":\"" + jesc(g_cfg.carMac) + "\",";
  j += "\"writeUuid\":\"" + jesc(g_cfg.writeUuid) + "\",";
  j += "\"notifyUuid\":\"" + jesc(g_cfg.notifyUuid) + "\",";
  j += "\"leaveSec\":" + String(g_cfg.leaveSec) + ",";
  j += "\"rssiLevel\":" + String((int)cfgRssiLevel()) + ",";   // ★ v2.45 上锁判定距离
  /* ★ v2.50：实际生效的阈值（手动填的绝对值 / 档位换算结果都从这里看），
     以及「是不是手动填的」。App 用它回显，不再靠猜。 */
  j += "\"rssiThr\":" + String(cfgRssiThr()) + ",";
  j += "\"rssiManual\":" + String(cfgRssiManual() ? "true" : "false") + ",";
  /* ★ v2.92：两个阈值开关（独立）。false = 那一边只看连接，不看信号值。 */
  j += "\"lockThrOn\":" + String(cfgRssiLockOn() ? "true" : "false") + ",";
  /* ★ v2.56：解锁阈值（电子围栏另一条线）。★ v2.92：默认 -80，独立于锁车线。 */
  j += "\"rssiUnlock\":" + String(cfgRssiUnlockThr()) + ",";
  j += "\"unlockManual\":" + String(cfgRssiUnlockManual() ? "true" : "false") + ",";
  j += "\"unlockThrOn\":" + String(cfgRssiUnlockOn() ? "true" : "false") + ",";
  j += "\"hidMode\":" + String((int)cfgHidMode()) + ",";   // ★ v2.14 0键盘/1鼠标/2手柄
  j += "\"ustab\":" + String(cfgUnlockStabSec()) + ",";
  j += "\"unlockEn\":" + String(g_cfg.unlockEn ? "true" : "false") + ",";
  j += "\"lockEn\":" + String(g_cfg.lockEn ? "true" : "false") + ",";
  j += "\"keepConn\":" + String(g_cfg.keepConn ? "true" : "false") + ",";
  j += "\"keepSec\":" + String(g_cfg.keepSec) + ",";
  /* ★ 动作链（独立 key，不属于 AppConfig 结构）—— App 的一键配置要能读到
     当前值，否则每次打开都显示成默认值，用户以为没保存。 */
  j += "\"lockActs\":" + String(cfgLockActs()) + ",";
  j += "\"lockOrder\":" + String(cfgLockOrder()) + ",";
  j += "\"stepGapMs\":" + String(cfgStepGapMs()) + ",";
  j += "\"lockRecheckSec\":" + String(cfgLockRecheckSec()) + ",";
  j += "\"unlockStart\":" + String(cfgUnlockStart() ? "true" : "false") + ",";
  j += "\"unlockStartMs\":" + String(cfgUnlockStartMs()) + ",";
  j += "\"startCmd\":" + String(cfgStartCmd()) + ",";
  j += "\"unlockFlash\":" + String(cfgUnlockFlash() ? "true" : "false") + ",";
  /* v1.22：发射功率 —— 独立 key。v1.56 起它是唯一的「距离旋钮」。 */
  j += "\"txp\":" + String((int)cfgTxPower()) + ",";
  /* v2.30：保持长连接开关（App 回显用）。 */
  j += "\"lnkhold\":" + String(cfgLinkHold() ? "true" : "false") + ",";
  j += "\"legacy\":" + String(cfgLegacy() ? "true" : "false") + ",";
  /* 老钥匙凭据是否齐备：App 据此提示「缺蓝牙密码/手机号」，别让用户看一个
     「连上了不动」的哑状态。只报有无，不回显密码本身。 */
  j += "\"legacyCred\":" + String(cfgHasLegacyCred() ? "true" : "false") + ",";
  /* v1.64：老钥匙凭据排障只报长度，不回显内容。
     28 = 14 字节蓝牙密码齐了；0 = App 根本没推上来（不是设备丢的）。 */
  j += "\"lpwdLen\":" + String((int)cfgLegacyPwd().length()) + ",";
  j += "\"lphoneLen\":" + String((int)cfgLegacyPhone().length()) + ",";
  j += "\"legacyPhoneTail\":\"";
  String ph = cfgLegacyPhone();
  if (ph.length() >= 4) j += ph.substring(ph.length() - 4);
  j += "\"";
  j += "}";
  return j;
}

// ── 手机蓝牙自动回连（HID）开关，单独一个 key，不动 AppConfig 结构 ──
bool cfgHidEn() {
  return prefs.getBool("hiden", true);
}

void cfgSetHidEn(bool on) {
  if (prefs.getBool("hiden", true) != on) prefs.putBool("hiden", on);
}

/* v2.06：恒为 true。车机链路强制「用完就丢」，不许长期占用。
   接口保留（status JSON 还要报），旧键在 cfgBegin 里已清掉。 */
bool cfgRelEnabled() {
  return true;
}

// ── 车机地址缓存（快速重连用）────────────────────────────────
// 单独用两个 key，不动 AppConfig 的二进制结构：
// 结构一变，老设备上的 dkey/白名单就会因为 size 不符被整套重置。
String cfgCachedAddr() {
  return prefs.getString("caddr", "");
}

uint8_t cfgCachedType() {
  return prefs.getUChar("ctype", 0);
}

void cfgSetCachedAddr(const String& addr, uint8_t type) {
  if (addr.length() < 17) return;
  if (prefs.getString("caddr") != addr) prefs.putString("caddr", addr);
  if (prefs.getUChar("ctype", 255) != type) prefs.putUChar("ctype", type);
}

/* ★ v2.09：缓存对应的**车机真身**（认证成功时随缓存一起写）。
   BLE5 车广播地址随机会变：caddr 存的是当时的活地址，cident 存的是真身；
   下次校验「活地址 或 真身 对上配置 MAC」都算本车，换地址不丢快速路径。 */
String cfgCachedIdentity() {
  return prefs.getString("cident", "");
}

void cfgSetCachedIdentity(const String& id) {
  if (id.length() < 17) return;
  if (prefs.getString("cident") != id) prefs.putString("cident", id);
}

void cfgClearCachedAddr() {
  if (prefs.isKey("caddr")) prefs.remove("caddr");
  if (prefs.isKey("ctype")) prefs.remove("ctype");
}

// ── 唯一可信手机地址（HID）──────────────────────────────────
String cfgTrustAddr() {
  return prefs.getString("trust", "");
}

void cfgSetTrustAddr(const String& addr) {
  if (addr.length() < 17) return;
  if (prefs.getString("trust") != addr) prefs.putString("trust", addr);
}

void cfgClearTrustAddr() {
  prefs.remove("trust");
}

// ── 我的手机的绑定密钥（LTK，16 字节按十六进制存）──────────────
// 只认地址不够：知道 MAC 的人可以冒充这个地址重新配对，把密钥换成他自己的。
// 把第一次认证的 LTK 钉住，之后不一致就说明发生过重配对。

void cfgClearTrustKey() {
  prefs.remove("trustk");
}

// ── 锁车动作链 ────────────────────────────────────────────────
// 读的时候带默认值 + 钳位：万一有人在网页上填了 999999，别让主循环
// 卡在按毫秒算的间隔里。写的时候统一 cfgSave() —— 这些 key 都是本结构
// 之外的单值，puts 本身已经落盘，cfgSave() 只是把 AppConfig 再刷一遍
// （保持既有调用习惯，开销可忽略）。
uint8_t cfgLockActs() {
  return prefs.getUChar("lkActs", 0x01) & 0x0F;
}

void cfgSetLockActs(uint8_t v) {
  v &= 0x0F;
  if (v == 0) v = 0x01;          // 锁车是必选项，不允许整条链空转
  if (prefs.getUChar("lkActs", 0x01) != v) prefs.putUChar("lkActs", v);
}

uint8_t cfgLockOrder() {
  return prefs.getUChar("lkOrder", 0) ? 1 : 0;
}

void cfgSetLockOrder(uint8_t v) {
  v = v ? 1 : 0;
  if (prefs.getUChar("lkOrder", 0) != v) prefs.putUChar("lkOrder", v);
}

uint16_t cfgStepGapMs() {
  uint32_t v = prefs.getUShort("gapMs", 2000);
  if (v < 1500) v = 1500;      // 下限 1.5s，理由见 cfgSetStepGapMs
  if (v > 10000) v = 10000;
  return (uint16_t)v;
}

void cfgSetStepGapMs(uint16_t v) {
  /* ★ 下限是 1500ms，不是 0。
     实测：锁车受理后 40ms 发熄火 → 车端回 0x41「车端操作失败」；
           隔 2 秒再发 → result=1，车真熄火。
     1.5s 是给空口重传 + 车机内部状态机留的余量；再往下压就是在赌，
     赌输的表现是「锁了车但没熄火」，用户根本看不出来。 */
  if (v < 1500) v = 1500;
  if (v > 10000) v = 10000;
  if (prefs.getUShort("gapMs", 2000) != v) prefs.putUShort("gapMs", v);
}

uint16_t cfgLockRecheckSec() {
  uint32_t v = prefs.getUShort("lkRechk", 0);
  if (v > 120) v = 120;
  return (uint16_t)v;
}

bool cfgUnlockStart() {
  return prefs.getBool("uStart", false);
}

void cfgSetUnlockStart(bool v) {
  if (prefs.getBool("uStart", false) != v) prefs.putBool("uStart", v);
}

uint16_t cfgUnlockStartMs() {
  uint32_t v = prefs.getUShort("uStartMs", 1500);
  if (v > 30000) v = 30000;
  return (uint16_t)v;
}

void cfgSetUnlockStartMs(uint16_t v) {
  if (v > 30000) v = 30000;
  if (prefs.getUShort("uStartMs", 1500) != v) prefs.putUShort("uStartMs", v);
}

uint8_t cfgStartCmd() {
  return prefs.getUChar("startCmd", 0x02);
}

void cfgSetStartCmd(uint8_t v) {
  v = (v == 0x03) ? 0x03 : 0x02;   // 只认两个真值，别的一律回落到上电
  if (prefs.getUChar("startCmd", 0x02) != v) prefs.putUChar("startCmd", v);
}

// ── 解锁前先闪灯（2026-11-30）────────────────────────────────
// 单独一个 key；AppConfig 一变长，老设备的 dkey/车机 MAC 会被整套重置。
bool cfgUnlockFlash() {
  return prefs.getBool("uflash", false);
}
void cfgSetUnlockFlash(bool v) {
  if (prefs.getBool("uflash", false) != v) prefs.putBool("uflash", v);
}

bool cfgLegacy() {
  return prefs.getBool("legacy", false);
}

void cfgSetLegacy(bool v) {
  if (prefs.getBool("legacy", false) != v) prefs.putBool("legacy", v);
}

/* ── 老钥匙凭据（TEA/DH 认证用）────────────────────────────────
   shared_bt_password = 14 字节（28 hex）；手机号 = 11 位 uid11。
   独立 key，不进 AppConfig，避免老设备 size 不符被整套重置。 */
String cfgLegacyPwd() {
  return prefs.getString("lpwd", "");
}

void cfgSetLegacyPwd(const String& v) {
  String s = v;
  s.trim();
  s.toUpperCase();
  if (prefs.getString("lpwd", "") != s) prefs.putString("lpwd", s);
}

String cfgLegacyPhone() {
  return prefs.getString("lphone", "");
}

void cfgSetLegacyPhone(const String& v) {
  String s = v;
  s.trim();
  if (prefs.getString("lphone", "") != s) prefs.putString("lphone", s);
}

bool cfgHasLegacyCred() {
  String p = prefs.getString("lpwd", "");
  p.trim();
  if (p.length() != 28) return false;
  for (int i = 0; i < 28; i++) {
    char c = p[i];
    bool hex = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
    if (!hex) return false;
  }
  char uid[12];
  return lf_norm_mobile(prefs.getString("lphone", "").c_str(), uid) == 1;
}

// ── 信号平滑度 / 发射功率（2026-12-01）──────────────────────────────
// 全部独立 key，不碰 AppConfig 结构（理由见 cfg.h 顶部那段）。

uint8_t cfgTxPower() {
  uint8_t v = prefs.getUChar("txp", 8);   // ★ 3.55：默认 8 = +9dBm 最大档（3.37 曾为省电改成 3）
  return v > 8 ? 8 : v;
}
void cfgSetTxPower(uint8_t v) {
  if (v > 8) v = 8;
  if (prefs.getUChar("txp", 8) != v) prefs.putUChar("txp", v);
}

/* ★ v2.30：保持长连接。独立 NVS 键，不进 AppConfig ——
   改这个开关不碰 dkey / 车机 MAC / 白名单，也不会因为 sizeof 变化清空配置。
   RAM 里存一份（g_lnkHold），主循环/回收路径只读变量，不反复读 flash。 */
bool cfgLinkHold() {
  return g_lnkHold;
}
void cfgSetLinkHold(bool on) {
  g_lnkHold = on;
  if (prefs.getBool("lnkhold", false) != on) prefs.putBool("lnkhold", on);
}

/* v1.56：连接态判定的两个参数。走独立 key，不动 AppConfig 结构。 */
uint16_t cfgUnlockStabSec() {
  uint16_t v = prefs.getUShort("ustab", 1);   // ★ 3.37：默认 1 秒
  return v > 10 ? 10 : v;
}
void cfgSetUnlockStabSec(uint16_t v) {
  if (v > 10) v = 10;
  if (prefs.getUShort("ustab", 1) != v) prefs.putUShort("ustab", v);
}

/* 离开时间 0~20 秒。0 = 一断链立刻锁（最激进，只建议在功率压得很低时用）。 */
uint16_t cfgLeaveSec() {
  uint16_t v = g_cfg.leaveSec;
  return v > 20 ? 20 : v;
}

/* ★★★ v2.14：HID 形态（0 键盘 / 1 鼠标 / 2 手柄）。
   独立 key "hidmode"，不进 AppConfig —— 结构一变老配置整套重置。 */
uint8_t cfgHidMode() {
  /* ★ 3.23（用户 12-12「默认游戏手柄模式开启」）：出厂默认改成手柄（2）。
     已存过 "hidmode" 的设备不受影响 —— 只改「从没设过」的默认值。 */
  uint8_t v = prefs.getUChar("hidmode", 2);
  return v > 2 ? 2 : v;
}
void cfgSetHidMode(uint8_t v) {
  if (v > 2) v = 2;
  if (prefs.getUChar("hidmode", 2) != v) prefs.putUChar("hidmode", v);
}
/* ── 临时下车 6 位密码（v1.92）────────────────────────────────
   独立 key "awpin"，不进 AppConfig（结构一变老配置整套重置）。
   20 bit 熵，靠「必须物理在车旁持续广播」兜底；挡住连号/重号这类
   一猜就中的弱码 —— 这类码一旦被邻居试出来，等于把车钥匙送人。 */
bool cfgAwayPinValid(const String& pin) {
  if (pin.length() != 6) return false;
  for (int i = 0; i < 6; i++) {
    char c = pin[i];
    if (c < '0' || c > '9') return false;
  }
  static const char* weak[] = {
    "000000", "111111", "222222", "333333", "444444", "555555",
    "666666", "777777", "888888", "999999",
    "123456", "234567", "345678", "456789", "654321", "987654",
    "123123", "112233", "121212", "000111", "888999",
  };
  for (unsigned i = 0; i < sizeof(weak) / sizeof(weak[0]); i++)
    if (pin == weak[i]) return false;
  return true;
}

String cfgAwayPin() {
  String s = prefs.getString("awpin", "");
  s.trim();
  return cfgAwayPinValid(s) ? s : String();
}

void cfgSetAwayPin(const String& v) {
  String s = v;
  s.trim();
  if (!cfgAwayPinValid(s)) return;
  if (prefs.getString("awpin", "") != s) prefs.putString("awpin", s);
}



/* ══════════════════════════════════════════════════════════════════════
   ★ v2.45：车机白名单
   ──────────────────────────────────────────────────────────────────────
   用户手动标记，只有名单里的 MAC 能：①不参与解锁/上锁判定 ②发 W:away。
   存独立 key "cars"，不碰 AppConfig（整块二进制，sizeof 一变就全量重置）。
   内存里缓存一份，hidPhoneConnected() 每拍都查，不能每次都读 NVS。
   ══════════════════════════════════════════════════════════════════════ */
static uint8_t s_car[MAX_CAR][6];
static int     s_carN = -1;   // -1 = 还没从 NVS 读

static int carParse(const String& text, uint8_t out[MAX_CAR][6]) {
  int n = 0;
  int p = 0;
  while (p < (int)text.length() && n < MAX_CAR) {
    int c = text.indexOf(',', p);
    String one = (c < 0) ? text.substring(p) : text.substring(p, c);
    one.trim();
    unsigned m[6];
    if (sscanf(one.c_str(), "%x:%x:%x:%x:%x:%x",
               &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) == 6) {
      for (int i = 0; i < 6; i++) out[n][i] = (uint8_t)m[i];
      n++;
    }
    if (c < 0) break;
    p = c + 1;
  }
  return n;
}

static void carEnsure() {
  if (s_carN >= 0) return;
  memset(s_car, 0, sizeof(s_car));
  s_carN = carParse(prefs.getString("cars", ""), s_car);
}

static void carFlush() {
  String s;
  char b[20];
  for (int i = 0; i < s_carN; i++) {
    snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X",
             s_car[i][0], s_car[i][1], s_car[i][2],
             s_car[i][3], s_car[i][4], s_car[i][5]);
    if (s.length()) s += ',';
    s += b;
  }
  if (s.length()) prefs.putString("cars", s);
  else prefs.remove("cars");
}

bool cfgCarHas(const uint8_t mac[6]) {
  if (!mac) return false;
  carEnsure();
  for (int i = 0; i < s_carN; i++)
    if (memcmp(s_car[i], mac, 6) == 0) return true;
  return false;
}

bool cfgCarAdd(const uint8_t mac[6]) {
  if (!mac) return false;
  carEnsure();
  if (cfgCarHas(mac)) return true;
  if (s_carN >= MAX_CAR) {          // 满了就淘汰最旧的一条，不报错
    memmove(s_car[0], s_car[1], 6 * (MAX_CAR - 1));
    s_carN = MAX_CAR - 1;
  }
  memcpy(s_car[s_carN], mac, 6);
  s_carN++;
  carFlush();
  return true;
}

bool cfgCarDel(const uint8_t mac[6]) {
  if (!mac) return false;
  carEnsure();
  for (int i = 0; i < s_carN; i++) {
    if (memcmp(s_car[i], mac, 6) == 0) {
      memmove(s_car[i], s_car[i + 1], 6 * (s_carN - i - 1));
      s_carN--;
      carFlush();
      return true;
    }
  }
  return false;
}

void cfgCarClear() {
  s_carN = 0;
  memset(s_car, 0, sizeof(s_car));
  carFlush();
}

int cfgCarCount() {
  carEnsure();
  return s_carN;
}

String cfgCarToText() {
  carEnsure();
  String s;
  char b[20];
  for (int i = 0; i < s_carN; i++) {
    snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X",
             s_car[i][0], s_car[i][1], s_car[i][2],
             s_car[i][3], s_car[i][4], s_car[i][5]);
    if (s.length()) s += ",";
    s += b;
  }
  return s;
}

/* ══════════════════════════════════════════════════════════════════════
   ★ v2.45：上锁判定距离
   ──────────────────────────────────────────────────────────────────────
   RSSI 只做「提前判离」：连续低于阈值满 leaveSec 秒 ⇒ 认定人已经走了，
   把「断开时刻」回拨一个窗口，让原来的锁车链立刻跑，不额外加延迟。
   到场/解锁仍走纯通断，一行不改 —— 解锁距离由发射功率决定（用户自己调）。

   三档阈值按开阔地实测的经验值给，装车后按实际几米锁车再换档：
     近 ≈ 6m (-72)   中 ≈ 10m (-78)   远 ≈ 15m (-84)
   ══════════════════════════════════════════════════════════════════════ */
uint8_t cfgRssiLevel() {
  uint8_t v = prefs.getUChar("rlvl", 2);   // 默认「中」
  return v > 3 ? 3 : v;
}

void cfgSetRssiLevel(uint8_t v) {
  if (v > 3) v = 3;
  if (prefs.getUChar("rlvl", 2) != v) prefs.putUChar("rlvl", v);
}

int cfgRssiThr() {
  /* ★★★ v2.92（用户 2026-12-11「把锁车阈值和功率绑定取消，默认 -90」）：
     1) 功率补偿整个删掉。以前是「档位基准 + 3dB×功率档」现算，用户为了修解锁
        去抬功率，上锁线被一起推走 18~24dB —— 两个旋钮根本不独立。现在阈值是
        绝对 dBm，和发射功率一点关系都没有，填 -90 在任何功率档都是 -90。
     2) 默认值 -90（以前按档位换算，出厂大概 -55~-78 之间飘）。
     3) 开关 key "lon"：关闭 ⇒ 返回 0，调用方按「只看连接」处理。
     4) "rthr" 的 0 不再当「关闭」哨兵 —— 关闭只由开关表达。
        原因：老版本把「填 0」直接写进 rthr，升级后用户在界面上把开关重新
        打开，thr 仍然是 0（等于没开），开关看起来失灵。现在 0 / 异常值
        统一按「没设过」走默认 -90，开关一打开就一定有一条有效的线。 */
  if (!cfgRssiLockOn()) return 0;
  int v = (int)prefs.getShort("rthr", -85);
  if (v >= 0) v = -85;                // 0 / 正值 = 没设过，用默认（★3.37 由 -90 改 -85）
  if (v > -30) v = -30;
  if (v < -110) v = -110;
  return v;
}

bool cfgRssiManual() { return prefs.isKey("rthr"); }

bool cfgRssiLockOn() { return prefs.getBool("lon", true); }

void cfgSetRssiLockOn(bool on) {
  if (prefs.getBool("lon", true) != on) prefs.putBool("lon", on);
}

bool cfgSetRssiThr(int v) {
  if (v == -1) {                      // 恢复默认 -90 并打开开关
    prefs.putShort("rthr", (int16_t)-85);
    cfgSetRssiLockOn(true);
    return true;
  }
  if (v == 0) {                       // 老 App 的「填 0 = 关闭」写法，继续兼容
    cfgSetRssiLockOn(false);
    return true;
  }
  if (v > -30 || v < -110) return false;
  prefs.putShort("rthr", (int16_t)v);
  /* ★ 这里**不**动开关。参数串每次 sync 都会带 rssiThr，如果这里顺手把开关
     打开，用户刚在界面上关掉的开关会在下一次同步偷偷回开（关不掉）。
     打开开关是 setLockThrOn 的职责，两个动作分开。 */
  return true;
}

/* ══════════════════════════════════════════════════════════════════════
   ★ v2.56：解锁阈值（走近侧的那条围栏线）
   ──────────────────────────────────────────────────────────────────────
   用户 2026-12-09：「解锁和上锁现在都要能调阈值，也就是电子围栏。」
   之前锁和解共用 cfgRssiThr() 一个数（v2.53 删掉隐式回差的结果），
   现场的问题是：同一个数在「车里坐着」和「车门外站着」之间没有余量，
   要么车内误判离，要么车边解不开。现在拆成两条显式可填的线：

     上锁线 rthr：平滑值 <= 它，连续满 leaveSec 秒 → 判离/上锁
     解锁线 runl：平滑值 >= 它，连续满 ustab   秒 → 判到车边/解闩

   没填过 runl 就返回 rthr（两条线重合），v2.53 的行为一个字不变 ——
   不填的用户不会因为这次升级莫名其妙多出 15dB 回差。
   ══════════════════════════════════════════════════════════════════════ */
int cfgRssiUnlockThr() {
  /* ★★★ v2.92：「跟随上锁线」这套已经取消 —— 两条线改成各自独立的值 + 各自开关。
     key "runl" 默认 -80；老值 0 / -1（历史上表示「跟随」）统一当成默认 -80。 */
  if (!cfgRssiUnlockOn()) return 0;
  int v = (int)prefs.getShort("runl", -80);
  if (v == 0 || v == -1) v = -80;
  if (v > -30) v = -30;
  if (v < -110) v = -110;
  /* 两条线都打开时，解锁线必须明显强于锁车线：否则「没判离的读数」天然 >= 解锁线，
     解锁门被架空成「只要链路还在就算到车边」。这条在 v2.56 是 App 拦的，
     现在固件也自己兜一道（App 换了、老 App 还在时都得成立）。 */
  if (cfgRssiLockOn()) {
    int l = cfgRssiThr();
    if (l != 0 && v <= l) v = l + 2;
  }
  return v;
}

bool cfgRssiUnlockManual() {
  if (!prefs.isKey("runl")) return false;
  int v = (int)prefs.getShort("runl", -80);
  return v != 0 && v != -1;
}

bool cfgRssiUnlockOn() { return prefs.getBool("uon", true); }

void cfgSetRssiUnlockOn(bool on) {
  if (prefs.getBool("uon", true) != on) prefs.putBool("uon", on);
}

bool cfgSetRssiUnlockThr(int v) {
  if (v == -1) {                      // 恢复默认 -80 并打开开关
    prefs.putShort("runl", (int16_t)-80);
    cfgSetRssiUnlockOn(true);
    return true;
  }
  if (v == 0) {                       // 显式关闭（连上即解，只看连接）
    cfgSetRssiUnlockOn(false);
    return true;
  }
  if (v > -30 || v < -110) return false;
  prefs.putShort("runl", (int16_t)v);
  /* ★ 同 cfgSetRssiThr：不在这里打开开关，否则参数串同步会把用户关掉的开关
     偷偷回开。打开由 setUnlockThrOn 负责。 */
  return true;
}

