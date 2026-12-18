/*
 * tmstage —— 一次控车动作的「分段时刻表」
 *
 * 用户要求（2026-12-12）：不要一个笼统的「连上→开锁 15 秒」，
 * 要从 ESP32 感知到手机开始，每一步各花了多少毫秒都列出来。
 *
 * 做法：全设备共用一条时间轴，每个阶段只记「最近一次发生」的 millis。
 * 一次解锁/锁车动作发生在几十秒内，各阶段不会被别的动作插进来
 * （锁车后有冷静期、解锁有闸门），所以共用一条轴是安全的，也最省内存。
 *
 * 记录的是绝对时刻（millis），不是差值 —— 差值交给 App 算，
 * 这样界面改文案不用动固件，固件也不用知道「哪两步之间该减」。
 *
 * 设备没有 RTC，millis 重启归零；跨重启的历史一律无效。
 */
#pragma once
#include <stdint.h>

enum {
  TMS_PH_CONN = 0,   // 手机链路建立（GATTS CONNECT）
  TMS_PH_ENC,        // 手机链路加密完成（SMP AUTH_CMPL）
  TMS_TRUST,         // 主循环判定这条链路可信（enc 置真）
  TMS_ARRIVE,        // 判定「人到了」
  TMS_CAR_CONN,      // 车机链路（真正发帧那条）连上
  TMS_CAR_AUTH,      // 与车机握手认证通过
  TMS_TX,            // 控车帧写出
  TMS_ACK,           // 车机回执成功
  TMS_THR,           // RSSI 跌破上锁阈值（锁车链的最起点）
  TMS_AWAY,          // 判离成立
  TMS_N
};

void     tmsMark(uint8_t st);          // 记「现在」
uint32_t tmsAt(uint8_t st);            // 0 = 本次开机没发生过
void     tmsClear();                   // 清表（C:stat）
/* 阶段中文名（日志/诊断用，App 有自己的一份，两边不必一致） */
const char* tmsName(uint8_t st);

/* ★ 3.28：tmNote 在「提交」时抓快照，那时还没真正写帧，TX/ACK 必然缺席。
   控车帧写出/回执时各调一次，把这两个时刻补进「上一条」记录里。
   只认第一次（重发不刷新），且必须已经有记录。 */
void     tmMarkTx();
void     tmMarkAck();
