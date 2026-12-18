#pragma once
#include <Arduino.h>
#include <Preferences.h>

#define MAX_WL 4

struct AppConfig {
  uint16_t ver;
  char apSsid[33];
  char apPass[65];

  uint8_t wlCount;
  uint8_t wl[MAX_WL][6];

  char dkeyHex[33];       // 32 hex chars = 16 bytes
  uint16_t keyNumber;
  char carMac[18];        // AA:BB:CC:DD:EE:FF
  char writeUuid[37];     // 可写特征 UUID（留空自动选）
  char notifyUuid[37];    // 通知特征 UUID（留空自动选）

  uint16_t leaveSec;      // 离开确认窗（秒，0~20）
  /* v1.56：rssiNear / rssiFar 已废弃，但**字段保留**。
     AppConfig 是整块二进制存 NVS 的，删掉这两个字节 sizeof 就变，
     cfgBegin 的 n == sizeof(AppConfig) 不成立 ⇒ 全量恢复默认 ⇒ dkey/车机 MAC
     全丢。这里只占位，代码里任何地方都不再读写。 */
  int8_t rssiNear;
  int8_t rssiFar;
  bool unlockEn;
  bool lockEn;
  bool keepConn;          // 操作后保持连接
  uint16_t keepSec;       // 保持连接秒数
};

extern AppConfig g_cfg;
extern SemaphoreHandle_t g_cfgMux;

void cfgBegin();
void cfgSave();

String cfgToJson();

bool cfgHasKey();
bool cfgDkeyBytes(uint8_t out[16]);
bool cfgWlHas(const uint8_t mac[6]);
void cfgWlAdd(const uint8_t mac[6]);
void cfgWlClear();
String cfgWlToText();

// 手机蓝牙自动回连（HID 通道）开关，默认开
bool cfgHidEn();
void cfgSetHidEn(bool on);

/* ★ v1.99：车机链路「用完就丢」。默认开 —— 控车一结束就断开车机那条 key 通道，
   平时不占着，官方 App / 另一台手机的本地遥控才连得进来。
   若实测断开会把手机 HID 链路一起带走，固件会自动写 false 退回 v1.62 的保持模式。 */
bool cfgRelEnabled();

/* ★ v2.45：车机白名单 —— 用户手动标记的「临时下车车机」。
   命中这个名单的 MAC 有三条硬语义：
     ① hidPhoneConnected() 永远不把它算成「人在车上」（不参与解锁/上锁判定）
     ② 只有它能发 W:away（不再要 6 位密码 / CMAC 签名）
     ③ 连接断了就取消临时下车（语义由连接存活决定，不是由时长决定）
   单独存 NVS key "cars"，绝不塞进 AppConfig —— 那个结构是整块二进制存的，
   sizeof 一变 cfgBegin 的长度检查就不成立，dkey / 车架号全被恢复默认。 */
#define MAX_CAR 4
bool cfgCarHas(const uint8_t mac[6]);
bool cfgCarAdd(const uint8_t mac[6]);
bool cfgCarDel(const uint8_t mac[6]);
void cfgCarClear();
int  cfgCarCount();
String cfgCarToText();

// 上次成功连上的车机地址/地址类型（单独存，不动 AppConfig 结构，避免旧配置被重置）
String cfgCachedAddr();
uint8_t cfgCachedType();
void cfgSetCachedAddr(const String& addr, uint8_t type);
/* ★ v2.09：缓存对应的**车机真身**（认证成功时随缓存一起落盘）。
   BLE5 车广播地址随机可变：caddr=当时的活地址、cident=真身（=云端 bluetoothMacAddress），
   快速路径校验「活地址或真身对上配置 MAC」任一命中即放行。 */
String cfgCachedIdentity();
void cfgSetCachedIdentity(const String& id);
// v2.01：作废缓存（发现缓存里是手机地址时用，避免之后每条指令都盲连手机）
void cfgClearCachedAddr();

// 唯一可信的手机地址（HID）。空 = 任何连上的设备都算；一旦设了就只认这一台。
// 车机、家人手机都可能把 CarKeyLink 当键盘绑走，不认地址就会「关了自己蓝牙
// 车还在自己开锁」，或者断开后仍被别的设备顶着「在场」。
String cfgTrustAddr();
void cfgSetTrustAddr(const String& addr);
void cfgClearTrustAddr();

// 我的手机的绑定密钥（LTK）。空 = 还没钉住，第一次认证成功后自动写入。
void cfgClearTrustKey();

// ══════════════════════════════════════════════════════════════════════
// 锁车动作链（2026-11-30）
//
// ★ 全部走**独立 Preferences key**，一个字都不加进 AppConfig。
//   上面 cfgCachedAddr 那段注释里的坑同样适用：AppConfig 一旦变长，
//   cfgBegin() 的 `n == sizeof(AppConfig)` 就不成立 ⇒ 整套 setDefault()
//   ⇒ 用户已经配好的 dkey / 车机 MAC / 白名单全部清空。这个代价不能付。
//
// 这些参数以前存在手机 App 里，由 App 自己发蓝牙帧执行；现在车锁由本机执行，
// 所以必须搬到这里 —— 手机不在、App 没启动，照样按这套动作锁车。
// ══════════════════════════════════════════════════════════════════════

// bit0 锁车(0x07) / bit1 熄火(0x09) / bit2 关空调(0x08) / bit3 关车窗(0x0C)
// 默认 0x01：只有锁车。多出来的动作必须是用户主动勾的，不能替人做主。
uint8_t cfgLockActs();
void cfgSetLockActs(uint8_t v);

// 0 = 先锁车再熄火（默认）；1 = 先熄火再锁车。关车窗恒为最后一步。
uint8_t cfgLockOrder();
void cfgSetLockOrder(uint8_t v);

// 相邻两步之间的间隔（ms）。实测：锁车后 40ms 发熄火 → 车端 0x41 失败；
// 隔 2 秒 → 成功。所以下限压到 500ms 也没意义，默认 2000。
uint16_t cfgStepGapMs();
void cfgSetStepGapMs(uint16_t v);

// 锁车复核：整条链跑完 N 秒后再补发一次锁车帧（幂等）。0 = 不复核。
// ⚠ 只能「补发锁车」，不能「查车况」—— 查车况要 0x3D 帧，那是原车 BLE 钥匙
//   通道才有的，本机走手表域拿不到。
uint16_t cfgLockRecheckSec();

// 解锁后自动上电
bool cfgUnlockStart();
void cfgSetUnlockStart(bool v);
uint16_t cfgUnlockStartMs();      // 解锁到上电的延时
void cfgSetUnlockStartMs(uint16_t v);

// 上电指令：0 = 0x02 启动上电（默认）；1 = 0x03 开空调
uint8_t cfgStartCmd();
void cfgSetStartCmd(uint8_t v);

// 走近解锁前先闪一下灯（0x16），再立刻发解锁（0x05）。
// 用途：车在暗处/地库，解锁前先闪灯能看清车在哪，也顺手确认「这次是这台车」。
// 走独立 Preferences key，同样不动 AppConfig 结构。默认关。
bool cfgUnlockFlash();
void cfgSetUnlockFlash(bool v);

// ── 信号平滑度（EMA 系数）—— v1.56 起废弃 ────────────────────────────
// 判定不再读任何信号值，这个系数没有任何消费者。保留函数只为不让旧版
// App 的配置包解析失败；写入后不再影响判定。

// ── v1.56：连接态判定参数 ────────────────────────────────────────────
// 解锁稳定时间：链路连续在线多少秒才认为「人到了」。太短会被刚回连就
// 断开的抖动骗；太长则进车门时多等。默认 2 秒，范围 0~10。
uint16_t cfgUnlockStabSec();
void cfgSetUnlockStabSec(uint16_t v);

// 离开时间：链路断开持续多少秒才锁车。0~20，默认 15。0 = 断开即锁。
uint16_t cfgLeaveSec();

/* ★★★ v2.14（用户 2026-12-06）：HID 模拟设备的形态。
   0 = 键盘（默认）  1 = 鼠标  2 = 游戏手柄
   只改「手机把这块钥匙当成什么」，不发任何输入；用途是保活链路 + 读 RSSI。
   描述符在 hidBegin() 里按这个值建，**改完必须重启才生效**（HID 服务只在开机
   建一次），换形态后手机侧还要「忽略此设备」重新配对才能重新读描述符。 */
uint8_t cfgHidMode();
void cfgSetHidMode(uint8_t v);

// ── 蓝牙发射功率（2026-12-01）─────────────────────────────────────────
//
// 0..8 共 9 档单调递增（3 dBm 步进）：0=-15 1=-12 2=-9 3=-6 4=-3 5=0
// 6=+3 7=+6 8=+9 dBm。**不能重排档位号**：手机端 App 的档位表按 0..8 对齐。
// 默认 8（+9dBm，最大档，最远）。这一档同时作用于手机链路、车机链路、广播和扫描 ——
// 它就是唯一的「距离旋钮」：调低 = 射频围栏缩小 = 更早断链。
// ★ 3.55 核实：S3 控制器本体（libbtdm_app.a）电平表是 16 档 -24..+21 dBm，
// 真芯片上 level→dBm 是一一对应（不夹位）；界面只暴露 -15..+9 这 9 档，
// 所以 9 档都是真实可调的不同功率，没有被硬件吞掉或重复的档。
// 回读看日志「txp lvl=.. now adv=.. def=..」/「txp chk ..」。

uint8_t cfgTxPower();
void cfgSetTxPower(uint8_t v);

// ── 保持长连接（v2.30，App 开关）────────────────────────────────────
//
// 打开后：动作链跑完**不再主动断开车机链路**，空闲也不再 8 秒回收。
// 效果：手机侧那条 HID 和车机侧那条 key 通道都一直热着，解锁/锁车帧
// 直接走现成链路（约 70ms），省掉每次扫到再连 + 认证的 1~3 秒。
// 代价：蓝牙连接名额被占，官方 App / 遥控泊车可能连不进来 ——
// 所以必须由用户在 App 里手动开关，默认关。
// 存独立 NVS 键（不进 AppConfig），改开关不会动到 dkey / 车机 MAC。

bool cfgLinkHold();
void cfgSetLinkHold(bool on);

// ★ v1.41：拉门自动上电 / 踩刹车上电 已删除（连同上电指令的共用说明）。
// 这两个功能要靠车机状态帧判断，现在状态帧不解析了。

// ── 车型标志：老钥匙（keyFamily=legacy）──────────────────────────────
//
// 老钥匙车与 DK 车共用同一张车控码表，差别只在「启动/熄火」两条：
//   · 启动 = 开空调 0x03（老钥匙不认 0x02 上电）
//   · 熄火 = 关空调 0x08（老钥匙不认 0x09）
//   · 关车窗 0x0C 两边通用
// 认证路线也完全不同：走 TEA/DH（见 legacy_crypto.h），不是 dkey + AES。
// 由 App 同步过来，固件按同一口径分流。默认 false（DK 车）。
bool cfgLegacy();
void cfgSetLegacy(bool v);

// ── 老钥匙凭据（key_mode=legacy 时的 TEA/DH 认证用）──────────────
// 老钥匙车云端不下发 dkey，只给「蓝牙密码 + 授权手机号」。这两项走独立
// Preferences key，不进 AppConfig 二进制结构（进了会让老配置 size 不符被清空）。
//   · legacyPwd  ：shared_bt_password，14 字节 = 28 位 hex
//   · legacyPhone：蓝牙授权手机号 11 位（uid11）
String cfgLegacyPwd();
void cfgSetLegacyPwd(const String& v);
String cfgLegacyPhone();
void cfgSetLegacyPhone(const String& v);
/** 老钥匙认证所需的凭据是否齐备（密码 28 hex + 手机号 11 位）。 */
bool cfgHasLegacyCred();

// ── 临时下车 6 位密码（v1.92）──────────────────────────────────────
//
// 以前车机端签帧密钥 = AES-CMAC(dkey, "QKAWAY01")。老钥匙车云端根本不下发
// dkey（现场日志：dk=无），这条链在这类车上永远算不出密钥，「读取密钥」恒空，
// 车机端填不进去，临时下车等于没有。
// 现在改成设备自持的 6 位数字，与 dkey 完全解耦：密码只在本机生成/保存，
// 车机端输同一串。独立 Preferences key，不进 AppConfig 结构。
String cfgAwayPin();
void   cfgSetAwayPin(const String& pin);
/** 6 位纯数字，且不是 000000 / 123456 这类弱码。 */
bool   cfgAwayPinValid(const String& pin);

// ── 上锁判定距离（v2.45）──────────────────────────────────────────
//
// 0 = 关（只用通断，走很远才锁）；1 = 近；2 = 中；3 = 远。
// 独立 Preferences key "rlvl"，不进 AppConfig —— 结构一变老配置整套重置。
//
// 语义：ESP32 测手机 RSSI 的中位数连续低于阈值满 leaveSec 秒 → 判离。
// 只用来「提前判离」，不参与到场/解锁；解锁距离仍由发射功率决定。
uint8_t cfgRssiLevel();      // 已作废：保留只为老 App 的键不报错，不参与任何计算
void    cfgSetRssiLevel(uint8_t v);

/** ★ v2.92：锁车阈值（下穿判据）。key "rthr"，默认 -90 dBm。
    - 与发射功率彻底解绑：不再做「档位基准 + 3dB×功率档」的补偿，
      填多少就是多少（v2.92 之前调功率会连带把这条线推走，两个旋钮不独立）。
    - 开关关闭（cfgRssiLockOn()==false）⇒ 返回 0，调用方按「只看连接」处理。 */
int     cfgRssiThr();
/** -110 ~ -30 = 直接用并打开开关；0 = 关闭开关（只看连接）；-1 = 恢复默认 -90 并打开。 */
bool    cfgSetRssiThr(int v);
bool    cfgRssiManual();     // 是否存过自定义值（回显用）
bool    cfgRssiLockOn();     // 锁车阈值开关，默认开
void    cfgSetRssiLockOn(bool on);

/** ★ v2.92：解锁阈值（上穿判据）。key "runl"，默认 -80 dBm，独立于锁车阈值。
    语义：平滑值 >= 这条线且连续满 ustab 秒 → 算「到车边了」，才允许解锁。
    开关关闭 ⇒ 返回 0，调用方按「只看连接」处理（连上即解，回到 v2.65 行为）。
    两条线同时打开时强制保持 uthr >= thr + 2，否则解锁门被架空。 */
int     cfgRssiUnlockThr();
bool    cfgSetRssiUnlockThr(int v);
bool    cfgRssiUnlockManual();
bool    cfgRssiUnlockOn();   // 解锁阈值开关，默认开
void    cfgSetRssiUnlockOn(bool on);

