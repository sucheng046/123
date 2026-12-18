#pragma once

/* 固件版本的唯一出处。
   · 开机日志（main.cpp）
   · 状态接口 Q:status 的 "ver" 字段（blectl.cpp）
   两处都从这里取，发版只改这一行。 */
#if defined(CARKEY_BOARD_C3)
/* 3.54-c3：与 S3 3.54 同源对齐（断链隔离/设备页手动断开禁连等全部共享逻辑），
   仅 C3 专属差异：USB 发送侧=整条记录进环 + 64 字节分包（3.53-c3e），
   C3 板载灯按 GPIO8 低电平单色灯，启用板载 32.768kHz 晶振做 BLE modem sleep 时钟。 */
/* 3.55：发射功率档位核实 + 默认功率最大：
   · 全新/清 NVS 设备开机不再被 txpmig 误写成 0 档（-15dBm），默认 txp=8（+9dBm 最大档）
   · 9 档 0..8 = -15..+9 dBm 与控制器电平表一一对应，不减档
   （C3 与 S3 同源共享。） */
/* 3.56：待机功率跳变 + C3 功率档位回读：
   · 串口(USB)命令不再调 hidLinkTouch 把 BLE 链路钉在 30ms 快档（App 每 3s 一次
     Q:status over USB 曾让手机链路永久快档，待机 0.09W↔0.18W 跳）
   · C3：esp_ble_tx_power_get() 回读有库 bug（lbu 读 hw_target_code 当芯片类型），
     回读值错乱（设 +9 读成 -24）；C3 只认 set 返回码+目标档，不再打假回读
   · bt slp 统计改 1 分钟一条并带 adv 间隔/实际 conn 间隔/peer 数，便于对功率计 */
#define CARKEY_FW_VERSION "3.56-c3"
#else
#define CARKEY_FW_VERSION "3.56"
#endif
