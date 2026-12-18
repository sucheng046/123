#pragma once
#include <Arduino.h>

// 手机自动回连通道：ESP32 以 BLE HID 键盘身份广播。
// 手机把它当成输入设备记住之后，靠近就由系统自己连回来 —— 不用 App 在前台，
// 也不用手机去连热点。固件只把「连着 / 断开」当近场证据，从不发送任何按键。

void hidBegin();   // 必须在 bleBegin() 之后调用（共用同一个 BLEDevice）
/* ★ v1.63：必须在 bleBegin() 之前调用 —— 在 controller init 时就把
   modem sleep（sleep_mode=1 + 主晶振）写进配置，之后再改无效。 */
void hidBtPreInit();
/* ★ 3.53-c3e（仅 C3 有实际动作）：提前打开板载 32.768kHz 晶振（GPIO0/1），
   让它先起振；hidBtPreInit() 里校准通过后把 RTC 慢时钟切到外部晶振，
   蓝牙 modem sleep 就改用这颗晶振计时（低功耗）。S3 上空实现。 */
void hidClk32kStart();
void hidLoop();

/* ★ v2.43：在场判定专用 —— 只算手机，不算我们主动连出去的车机链路。
   锁车链会把车机连回来（enc+trusted），用它判在场会「锁完自己又解」。 */
bool hidPhoneConnected();
void hidSetOn(bool on);

// 蓝牙发射功率档位 0..7 → -12/-9/-6/-3/0/+3/+6/+9 dBm。
// 同时作用于连接、广播、扫描三个用途（只设一个会让设备「藏起来」）。
void hidSetTxPower(uint8_t lvl);
void hidTxpTick();

int hidPeerCount();          // 当前连着几台（只算可信手机）
bool hidAdvOn();             // 广播是不是真的在跑（功耗透视要看它）
/* ★ v2.16：本次开机实际建的是哪套 HID（0键盘/1鼠标/2手柄）。
   与 NVS 里存的 cfgHidMode() 对比就能分清「没写进去」和「写了没重启」。 */
uint8_t hidRunMode();
uint32_t hidAdvFailCnt();     // 广播启动被控制器拒绝的累计次数（v2.04）
bool hidCfgFast();            // 配置通道是否正持有 30ms 快档（v2.04）
/* v1.56：判定只依赖这两个 —— 链路在不在、连续在线多久。 */
uint32_t hidLinkUpMs();
String hidBestPeer();        // 最近连上的可信设备地址，日志用
uint32_t hidDiscAgoMs();
String hidStatusJson();
uint32_t hidAdvFailCnt();     // 广播启动被控制器拒绝的累计次数（v2.04）
bool hidCfgFast();            // 配置通道是否正持有 30ms 快档（v2.04）
/* ★ v2.04：配置通道（含 MTU 协商）有任何读写就调一次 —— 6 秒内保持 30ms 快档。
   专门给 btc_task 里的 GATT 回调用的：只记一个 millis()，不做任何阻塞/分配。 */
void hidCfgTouch();
// 键盘 input report 当前 8 字节（hex）。全 00 = 设备侧没按任何键。
String hidKeysHex();

// 唯一可信手机：车机/家人手机绑定 CarKeyLink 后也会自动回连，
// 不认地址就会「关了自己蓝牙，车还在自己开锁」。空 = 不限制。
String hidSetTrustHere();    // 把当前连着的设备记为我的手机；返回 ""=成功，否则为原因码
void hidClearTrust();

void hidRestartAdv();
/** ★ v1.94：把写 W:away 签名命令的那条链路标成车机（不催加密、300ms 后断开）。 */
/* ★ v2.45：车机白名单用。
   hidConnAlive：这条 connId 现在还在不在（away 自愈用，每拍查一次）。 */
bool hidConnAlive(uint16_t connId);
bool hidConnIsCar(uint16_t connId);   // 白名单车机（bda 或 IRK 真身命中）

/* ★ v2.45：手机链路的 RSSI（只给「提前判离」用，不参与到场/解锁）。 */
int  hidPhoneConnIds(uint16_t* out, int max);  // 返回写了几条（可信手机链路）
bool hidAskRssi(uint16_t connId);             // 发一次读取请求（1Hz 足够）
int  hidRssiOf(uint16_t connId);              // -127 = 还没读到
uint32_t hidRssiAgoMs(uint16_t connId);       // 0xFFFFFFFF = 从来没读到
/* ★ 3.21：最新一条 RSSI 回包距今多少毫秒（0xFFFFFFFF = 本次开机一次都没回）。
   用途只有诊断：read_rssi 的请求/回包都要过 btc_task，这个数一直不动 = BLE 主机
   已经不应答了（App 那边就是「读写全无」）。给主循环的静默心跳当佐证。 */
uint32_t hidRssiNewestAgoMs();
/* ★ v2.54：手机最后实际给的连接间隔（毫秒，0=没连）。
   示波器要把它摆在界面上 —— 90ms 一格能不能拿到新包，全看这个数。 */
uint16_t hidItvMs();
/* ★ v1.60：手机链路有控制命令时调一次 —— 连接间隔切到 30ms，
   20 秒没命令自动回 1500ms。只能在主循环（非蓝牙回调）里调。 */
void hidLinkTouch();
/* ★ v1.83：配置页快档持有。ms=0 立刻放开；否则保持 ms（上限 20s），
   由 App 每 4 秒续一次（K:fast）。只能在主循环里调。 */
void hidLinkHold(uint32_t ms);
int hidKick();           // 断开全部当前手机链路（并禁连到下次指令）
/* ★ 3.54：设备页「断开」—— 只断这一台（按 MAC），并禁连到下一次控制指令。
   返回断开的在线链路数；-1 = MAC 格式不对。 */
int hidKickMac(const String& mac);
/* ★ 3.54：禁连名单。hidConnBlocked 给 GATTS onConnect / GATTC connectOne / keepTick 查；
   hidBlockClear 在下一条控制指令到达时整体解除（blectl.cpp 调）。 */
bool hidConnBlocked(const uint8_t* bda);
void hidBlockClear();
int hidClearBonds();     // 清除配对记录，下次需要重新配对
int hidBonds();
/* ★ v1.70：手机清单 —— 绑定表 ∪ 当前连接（未绑定的陌生链路也列出来，才能踢）。
   mine = 是不是「我的手机」那个地址；bonded = 绑定表里有这条密钥。 */
String hidPhonesJson();
/* ★ v1.70：按地址取消单台授权。返回 1=删掉一条绑定，0=没这条绑定（只断开）。 */
int hidRemoveBondMac(const String& mac);
void hidOpenPairWindow(uint32_t ms);
void hidClosePairWindow();
uint32_t hidPairWindowLeftMs();

/* ★ v1.49：控制通道鉴权。写回调里按 conn_id 查这条链路的状态。
   hidConnEncrypted = 链路已完成 SMP 加密（拿得出绑定密钥，或正处在配对窗口）；
   hidConnTrusted   = 这一轮的加密用的是绑定表里已有的 LTK（陌生新配对为 false）。
   两个函数都不做堆分配、不加锁，可以在 btc_task 里安全调用。 */
bool hidConnEncrypted(uint16_t connId);
bool hidConnTrusted(uint16_t connId);
/* ★ v2.73：这个地址是不是一台真配对过的对端（绑定表里有没有）。
   车机白名单只收手机 / 车机媒体蓝牙 —— 它们一定在绑定表；
   钥匙本机与随手填的地址不在，直接拒。 */
bool hidBondHas(const uint8_t* bda);
/* ★ v2.47：链路对端地址（给 blectl 自动认车用）。 */
bool hidConnBda(uint16_t connId, uint8_t out[6]);
void hidBdaToStr(const uint8_t* b, char* out, size_t cap);
bool hidPairWindowActive();
void hidNudgeEncrypt(uint16_t connId);   // 控制通道被敲门 → 立刻发起加密

/* ★ v2.77：hidRadioQuiet() 已删除（停广播+断全部手机链路，是三次升级崩溃的共同前置）。 */
bool hidAnyUnenc();                     // ★ v2.41：有手机链路还在走 SMP（没加密完）

/* ★ v2.42：手机链路最近一次断开的原因码 / 时刻 / 超时窗口。
   prox 用它把「离开计时」改成从「最后一次收到手机」起算，而不是从
   「控制器宣布断链」起算 —— 否则用户设的 2 秒会变成 8 秒。 */
uint8_t  hidLastGoneReason();
uint32_t hidLastGoneMs();
uint32_t hidLinkTimeoutMs();
