#pragma once
#include <Arduino.h>

/* ★ v1.65：串口日志的出口。
   C3 SuperMini 只有原生 USB（GPIO18/19），没有 UART 引出脚。
   以前在 C3 上开 ARDUINO_USB_CDC_ON_BOOT=1 让 Serial 走 HWCDC，
   实测会 Illegal instruction（其他用户板上复现；HWCDC 与 BLE 中断共用一套
   USB-Serial-JTAG 资源）。改成关闭 CDC，日志直接走 ROM 的
   esp_rom_printf —— 它写的是 USB-Serial-JTAG，插上电脑照样能看到，
   不经过 Arduino 的 HWCDC 对象，也不会和蓝牙抢资源。
   S3 走 UART0（CP2102/CH340），行为与以前完全一致。 */

#if defined(CARKEY_BOARD_C3)
#include <esp_rom_sys.h>
/* ★ 3.53-c3：CKP/CKPL 改走 usbcdc.cpp 里的 ckPrintf。
   USB 就绪前直接 esp_rom_printf（写 USB-Serial-JTAG，开机那几行照样能看到）；
   就绪后进 usbcdc 的主循环队列，和 Q:/P: 响应共用同一个 FIFO 出口 ——
   以前别的任务直接 esp_rom_printf 会在响应写到一半时插进来，把 JSON 切坏。 */
#ifdef __cplusplus
extern "C" {
#endif
void ckPrintf(const char* fmt, ...);
#ifdef __cplusplus
}
#endif
#define CKP(...)   ckPrintf(__VA_ARGS__)
#define CKPL(s)    ckPrintf("%s\n", (s))
#else
#define CKP(...)   Serial.printf(__VA_ARGS__)
#define CKPL(s)    Serial.println(s)
#endif
