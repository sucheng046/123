/* ★★★ 3.02（2026-12-12 04:28 日志）：把「谁把句柄写成 0x18」变成证据
   ─────────────────────────────────────────────────────────────────────
   04:28 现场：`PANIC abort pc=40380A69 task=BTC_TASK queue.c:820 pxQueue`
   —— xQueueGenericSend 收到的队列句柄是非法值，FreeRTOS 直接断言。
   栈上留下的返回地址 0x4207C7C4 静态分析落在
   `l2cu_set_acl_priority → BTM_VendorSpecificCommand → btsnd_hcic_vendor_spec_cmd`
   （l2c_utils.c:2552，上层是 l2c_link_role_changed），也就是
   「链路建立/角色切换时给控制器发共存 ACL 优先级命令」这条标准路径。

   22:20 那次是 `vaddr=1D`：拿 0x18 当地址去写；
   这次是队列句柄非法。**同一个病：有个地方把 0x18（=24）写进了指针/句柄字段。**

   栈扫描在 Xtensa 上不可靠（窗口 ABI 的返回地址大多在寄存器里，不在栈上），
   所以这次不用扫栈，改用链接期 wrap：任何一次队列操作，只要句柄不可能是
   合法指针，就把它和**调用者返回地址**抄进 RTC，重启后打出来。
   热路径代价只有一次比较，不改任何行为。
   ───────────────────────────────────────────────────────────────────── */
#include <Arduino.h>
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "panicsave.h"
#include "logbuf.h"

#define BADQ_MAGIC 0x42414451u   // 'BADQ'

struct BadQRec {
  uint32_t magic;
  uint32_t n;      // 命中次数
  uint32_t op;     // 0=send 1=receive 2=semTake
  uint32_t q;      // 拿到的非法句柄
  uint32_t pc;     // 调用者返回地址（addr2line 用这个）
  uint32_t ms;     // 开机多久
  char     task[16];
};

RTC_NOINIT_ATTR static BadQRec g_badq;

/* 合法句柄只可能在内部 RAM/数据段。0x18、小整数、未对齐、空指针都不合法。 */
static inline bool qSane(const void* q) {
  uintptr_t v = (uintptr_t)q;
  return v >= 0x3E000000UL && v < 0x40000000UL && (v & 3) == 0;
}

static void badQ(uint32_t op, const void* q, const void* caller) {
  if (g_badq.magic != BADQ_MAGIC) {
    memset(&g_badq, 0, sizeof(g_badq));
    g_badq.magic = BADQ_MAGIC;
    g_badq.op  = op;
    g_badq.q   = (uint32_t)(uintptr_t)q;
    g_badq.pc  = (uint32_t)(uintptr_t)caller;
    g_badq.ms  = millis();
    const char* t = pcTaskGetName(NULL);
    if (t) {
      size_t i = 0;
      while (t[i] && i < sizeof(g_badq.task) - 1) { g_badq.task[i] = t[i]; i++; }
      g_badq.task[i] = 0;
    }
    /* ★ 合并自豆包 3.02 线（2026-12-12）：拦截生效后设备不再因此重启，
       BADQ 的开机打印要等下一次重启才看得到 —— 所以第一次命中当场打一行，
       caller 就是 addr2line 的输入。只打第一次，热路径不反复格式化。 */
    logf("BADQ live op=%u q=%08X caller=%08X task=%s ms=%u（已拦截，未交给 FreeRTOS）",
         (unsigned)op, (unsigned)(uintptr_t)q, (unsigned)(uintptr_t)caller,
         g_badq.task, (unsigned)g_badq.ms);
  }
  g_badq.n++;
}

/* ★ 合并自豆包 3.02 线（2026-12-12）：非法句柄**不再传给 FreeRTOS**。
   原 qguard 只记录不拦截，__real_* 拿着 0/0x18 进去照样 queue.c:820 断言重启
   （12-12 04:28 日志即如此）。现在记录后直接返回失败：
   send=errQUEUE_FULL、take/receive=pdFALSE，等价于「这次没给/没取到」。
   句柄本来就不合法，传进去必崩；返回失败是唯一不重启的选择。
   合法句柄路径一字不改。本文件是队列 wrap 的唯一归属（panicsave.cpp 不再定义 wrap）。 */
extern "C" BaseType_t __real_xQueueGenericSend(QueueHandle_t q, const void* item,
                                                TickType_t wait, BaseType_t copy);
extern "C" BaseType_t __wrap_xQueueGenericSend(QueueHandle_t q, const void* item,
                                                TickType_t wait, BaseType_t copy) {
  if (!qSane(q)) { badQ(0, q, __builtin_return_address(0)); return (BaseType_t)0; }
  return __real_xQueueGenericSend(q, item, wait, copy);
}

extern "C" BaseType_t __real_xQueueReceive(QueueHandle_t q, void* buf, TickType_t wait);
extern "C" BaseType_t __wrap_xQueueReceive(QueueHandle_t q, void* buf, TickType_t wait) {
  if (!qSane(q)) { badQ(1, q, __builtin_return_address(0)); return (BaseType_t)0; }
  return __real_xQueueReceive(q, buf, wait);
}

extern "C" BaseType_t __real_xQueueSemaphoreTake(QueueHandle_t q, TickType_t wait);
extern "C" BaseType_t __wrap_xQueueSemaphoreTake(QueueHandle_t q, TickType_t wait) {
  if (!qSane(q)) { badQ(2, q, __builtin_return_address(0)); return (BaseType_t)0; }
  return __real_xQueueSemaphoreTake(q, wait);
}


/* queue.c 内部有 3 处是「同文件直调」，--wrap 截不到：
   xQueueGiveMutexRecursive / xQueueTakeMutexRecursive / xQueueGenericSendFromISR。
   递归互斥量正是 2.81 那次「Semaphore::give 野句柄 0x18」的入口，必须包住。 */
extern "C" BaseType_t __real_xQueueGiveMutexRecursive(QueueHandle_t q);
extern "C" BaseType_t __wrap_xQueueGiveMutexRecursive(QueueHandle_t q) {
  if (!qSane(q)) { badQ(3, q, __builtin_return_address(0)); return (BaseType_t)0; }
  return __real_xQueueGiveMutexRecursive(q);
}

extern "C" BaseType_t __real_xQueueTakeMutexRecursive(QueueHandle_t q, TickType_t wait);
extern "C" BaseType_t __wrap_xQueueTakeMutexRecursive(QueueHandle_t q, TickType_t wait) {
  if (!qSane(q)) { badQ(4, q, __builtin_return_address(0)); return (BaseType_t)0; }
  return __real_xQueueTakeMutexRecursive(q, wait);
}

extern "C" BaseType_t __real_xQueueGenericSendFromISR(QueueHandle_t q, const void* item,
                                                      BaseType_t* hp, BaseType_t copy);
extern "C" BaseType_t __wrap_xQueueGenericSendFromISR(QueueHandle_t q, const void* item,
                                                      BaseType_t* hp, BaseType_t copy) {
  if (!qSane(q)) { badQ(5, q, __builtin_return_address(0)); return (BaseType_t)0; }
  return __real_xQueueGenericSendFromISR(q, item, hp, copy);
}

/* 开机打印上一次的非法句柄现场，然后清掉，只报一次。 */
void badqPrint() {
  if (g_badq.magic != BADQ_MAGIC) return;
  g_badq.magic = 0;
  logf("BADQ n=%u op=%u q=%08X caller=%08X task=%s ms=%u",
       (unsigned)g_badq.n, (unsigned)g_badq.op, (unsigned)g_badq.q,
       (unsigned)g_badq.pc, g_badq.task, (unsigned)g_badq.ms);
}
