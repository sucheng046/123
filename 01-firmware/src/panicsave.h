#pragma once
#include <Arduino.h>

/* ★★★ v2.15：把「上一轮 panic 的现场」跨复位留下来。
   面包屑只能告诉你「崩之前最后做了什么」，答不了「崩在哪一行」。
   这里用链接期 --wrap 截住 esp_panic_handler，把异常 PC / 类型 / 任务名
   写进 RTC 慢内存，下次开机第一屏打出来 —— 拿 PC 回 firmware.elf 一查
   就是函数名和行号。 */
void panicSavePrint();

/* ★ 3.02：上一次有没有把非法队列句柄交出去（RTC 留存，开机打一行）。 */
void badqPrint();
