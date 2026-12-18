#pragma once
#include <Arduino.h>

enum BleJobResult {
  BLE_JOB_NONE = 0,
  BLE_JOB_OK,
  BLE_JOB_NO_DEVICE,
  BLE_JOB_CONNECT_FAIL,
  BLE_JOB_NO_CHAR,
  BLE_JOB_HANDSHAKE_FAIL,
  BLE_JOB_AUTH_FAIL,
  BLE_JOB_TIMEOUT,
  BLE_JOB_NO_KEY,
  BLE_JOB_NO_ACK,     // v1.42：帧发出去 3 次都没等到 0x24 回执
  BLE_JOB_ACK_FAIL    // v1.42：车机回了回执，但结果是失败（res != 1）
};

void bleBegin();
void bleLoop();

/* 挂起车机链路（断开连接、清任务队列、不再扫描）。
   WiFi 升级进入时调用 —— 升级期间射频全部让给 WiFi。 */
void bleSuspend(bool on);

// 提交一个控车任务（非阻塞）。cmd: BYD_CMD_UNLOCK / BYD_CMD_LOCK
bool bleSubmit(uint8_t cmd, uint32_t* jobIdOut);

// 预热接口已删除（v1.56：判定不再有外圈预警）。
/* 主动断开车机那条 BLE 链路。
   v1.99：返回 true = 这次真的断了一条；false = 本来就没连 / 正在发帧 /
   队列里还有任务 / 拿不到工作令牌。调用方靠它决定要不要进「判定保护窗」。 */
bool bleReleaseLink();

/* ★ v2.34：手动断开设备↔车机链路（让出车机连接名额给官方 App 挪车/泊车）。
   sec = 暂停秒数（10~3600），到期自动恢复；返回 true = 本来确实连着一条。
   bleLinkResume() 立刻清暂停并排一条建链+真认证。 */
bool bleLinkPause(uint32_t sec);
void bleLinkResume();
uint32_t bleLinkPauseLeft();

// 扫描 N 秒并返回发现的设备列表（JSON 数组字符串）
String bleScanDevices(uint32_t ms);

// 当前状态
bool bleBusy();
// 到车机的那条 BLE 长连接还在不在（预热/控车后会留着复用）
bool bleLinked();
/* ★ v2.96：连接即预热的状态。0=没备 1=正在备（排队/建链/握手） 2=已备好（热会话）。
   不开长连接时，手机链路一建好就排 cmd=0，把认证塞进解锁稳定计时里并行做掉。 */
uint8_t bleWarmState();
uint32_t bleWarmPhoneAt();

/* ★★★ 3.07：车机优先。
   用户定案：「手机检测到连接立马空出所有链路给车机，先确保车机连接」。
   bleCarPrio(ms) 把接下来 ms 内的扫描占空比拉到 100%（默认 12s，上限 30s）；
   bleWarmNow() 立刻排一条「先连车机」的预热作业。
   ★ 3.44：不再有「失败冷却到期就重排」的定时器 —— 预热只在事件（手机加密完成 /
   ARRIVE / 跌破上锁线）各做一次；同一事件链内两次至少隔 15 秒，每条手机链路
   最多撞 3 次，之后熔断到手机重连为止。
   两个调用点：手机链路加密完成、ARRIVE 判定。 */
void bleCarPrio(uint32_t ms);
bool bleWarmNow();
/* ★ 3.16：车机链路建链窗口的 30ms 快档。
   bleCarFastArm() 在 ACL 连上时记下 bda（服务发现马上开始）；
   bleCarFastDone() 在 notify 订阅完成（服务发现结束）时调，下一拍回 500ms。
   只从主循环发 GAP 请求，每窗口最多两笔；链路断了自动放弃。 */
void bleCarFastArm(const uint8_t* bda);
void bleCarFastDone();
uint32_t bleLastJobId();
uint8_t bleLastResult();
String bleStatusJson();

// 最近一条控车回执（0x24 帧）：res=0xFF 表示没收到过；cmd 是它对应的指令。
// 只给锁车复核用 —— 有 result=1 才说明车机真的执行了那一帧。
uint8_t bleLastAckRes();
uint8_t bleLastAckCmd();
// v1.26：回执帧 payload[1] 的指令回显（0 = 车机没填）
uint8_t bleLastAckEcho();
uint32_t bleLastAckMs();
/* ★ v2.42：锁车帧（0x07）收到过 res=1 的时刻。0 = 从没收到过。
   锁车复核用它，不再看「最后一条回执」—— 0x09/0x0C 的回执会把 0x07 冲掉。 */
uint32_t bleLockAckMs();

// 最近一次连接的设备地址（快照拷贝，跨任务安全）
// v1.38：写进调用方的定长缓冲，回调/主循环里用这个，别构造 String
void bleLastAddrInto(char* out, size_t cap);
void bleCarLiveAddrInto(char* dst, size_t cap);   // ★ v3.10：扫描认出的本车广播活地址（60s 有效）

// 最近一次任务的失败细节（如 t1/0、ks=0 k0、auth=96 k2）
String bleLastDetail();

/* v1.41：车况接口（bleKeyDoorBits / bleKeyDoorAgeMs / bleKeyBrake /
   bleKeyBrakeAgeMs / bleKeyPowerState）已全部删除 —— 状态帧不再解析，
   拉门上电、刹车上电、按车况确认锁车这三处一起下线。 */
