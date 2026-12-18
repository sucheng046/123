#pragma once
#include <Arduino.h>
#include <esp_gap_ble_api.h>

/* ══════════════════════════════════════════════════════════════════════
   临时下车 —— v1.81

   做法（就是最初那个思路，没换）：
     车机 App 点「临时下车」后一直广播，100ms 一帧。
     ESP32 只在「离开锁车」这一拍开一次 500ms 的接收窗：
        窗里听到有效帧  → 这次不锁（或只跳过熄火）
        一帧都没听到    → 照常锁
     窗只在手机已经断开之后开（那一刻射频是空的），并且
     「收到第一帧就立刻收窗」，不是每次等满 500ms。

   为什么是 500ms：车机 100ms 一帧 → 窗里有 5 次机会；
   扫描用 100% 占空（interval == window），从 SCAN_START_COMPLETE 起算，
   所以启动开销不算在窗内。

   收窗之后必须等 SCAN_STOP_COMPLETE 才允许锁车链发起连接 ——
   v1.78 就是在这里出的错：stop 发出去 5ms 就 gattc_open，控制器还在
   扫描态，连接请求被吞，而那个 connect 没有超时，任务当场永久卡死。

   手机连着的时候一个字节都不扫。
   ══════════════════════════════════════════════════════════════════════ */

#define AWAY_MODE_BLOCK_BOTH  0   /* 不锁车、不熄火 */
#define AWAY_MODE_LOCK_OK     1   /* 可以锁车，只跳过熄火 */

#define AWAY_PROBE_RUN    0
#define AWAY_PROBE_HIT    1
#define AWAY_PROBE_MISS   2
#define AWAY_PROBE_ABORT  3   /* 手机又连回来了，人没走 */

void awayInit();
/** v1.92：按当前 6 位密码重算/失效本机密钥（密码变了立刻生效，不必等重启）。
    返回 true = 现在有可用密钥。 */
bool awayKeyRefresh();
/** v1.92：本机的 6 位密码；没有就生成一个并落盘。空串 = 生成失败。 */
String awayPin();
/** GAP 事件（由 hid_phone 的 onGap 转发）。 */
void awayOnGap(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t* p);
/** 主循环每拍调用。 */
void awayLoop();

/** 锁车前开一次 500ms 接收窗。 */
void awayProbeBegin();
/** 返回 AWAY_PROBE_RUN 表示还在等；其它值表示已收窗、可以往下走了。 */
int  awayProbePoll();
/** ★ v2.38：控车扫描前让路（整机只有一个 GAP 扫描实例，两边同时起会互相踢）。 */
void awayScanYield();

/** App 下发的标志是否生效（不占射频的那条通道）。 */
bool awayFlagActive();
/** 本机是否具备该功能（有 6 位密码就能校验广播，与 dkey 无关）。 */
bool awayCapable();
/** 临时下车是否生效中（标志或本次探测命中）。 */
bool awayActive();
uint8_t awayMode();
uint32_t awayLeftSec();
void awayClear(const char* why);
/** sec=0 取消；否则生效 sec 秒（上限 3600）。 */
void awaySet(uint32_t sec, uint8_t mode);

/* ══════════════════════════════════════════════════════════════════════
   ★ v2.45：车机链路持有型临时下车
   ──────────────────────────────────────────────────────────────────────
   语义从「发一条带时长的指令」改成「一条连接的生命周期」：

     车机（白名单 MAC，已配对加密）连上 → 发 W:away=<mode>
         → awayLinkOn(connId)：立刻生效，时长 = 连接活多久
     生效期间              → 应用层零通讯（链路层呼吸照旧）
     连接断开              → awayLinkGone(connId)：立刻取消，恢复自动锁车
     用户手动取消          → 车机发 W:away=0 → 同一条连接上取消

   为什么绑 connId：只有「开着这次临时下车的那条链路」断了才取消。
   别的设备（手机）断一下不能误取消车机开的这一个。

   自愈：awayFlagActive() 每拍问 hidConnAlive()，回调万一没来也不会
   卡成「永远不锁车」——那是最危险的失败方向。
   ══════════════════════════════════════════════════════════════════════ */
bool awayLinkOn(uint16_t connId, uint8_t mode);
void awayLinkGone(uint16_t connId);
bool awayLinkHeld();

/** v1.93：车机端（未配对链路）写标志时的签名校验。
    sig = CMAC(K, "AWAY<sec>,<mode>")[0..3]，K 与广播帧同一把（6 位密码派生）。
    为什么要这条：车机播 A2DP 时 BLE 广播会被系统掐掉，钥匙端在离开那一拍
    一帧都听不到 —— 只能让车机直接连上来把标志写进来，不依赖广播。 */
/** 车机端签帧用的 32 位十六进制密钥（= CMAC("QKAWAY01QKAWAY01", 6 位密码)）。空串=没有密码。 */
String awayKeyHex();

/* ══════════════════════════════════════════════════════════════════════
   v2.00：广播帧后面多带的 6 字节车况（车机 App v1.8 起）

     [15] bit7=1 有效 | bit6 主驾微动 | bit5 主驾安全带 | bit3..0 四门(1=开)
     [16] bit1..0 电源(0 OFF/1 ACC/2 ON) | bit4..2 档位(1P/2R/3N/4D/5非P) | bit5 已锁
     [17] 车速 km/h（255=未知）
     [18] bit3..0 各门已锁 | bit6..4 副驾+后排系带人数（7=未知）
     [19] 已知位图：0 门 /1 电源 /2 档 /3 锁 /4 主驾带 /5 车速 /6 微动 /7 副驾带
     [20] [15..19] 的 8 位累加和

   只用于显示和排查，不参与任何锁车/解锁判定；
   累加和不对或没带这段（老车机 15 字节帧）就整块忽略。
   ══════════════════════════════════════════════════════════════════════ */
/** 有没有收到过带车况的帧（收到后一直保留最近一次）。 */
/** 状态 JSON：{"ok":true,"d":..,"p":..,"g":..,"s":..,"b":..,"l":..,"h":..,"n":..,"m":..,"ago":秒} */
String awayStJson();
