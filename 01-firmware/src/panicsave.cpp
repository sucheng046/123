/* ★★★ v2.15（2026-12-07「自己重启的原因」）
   ─────────────────────────────────────────────────────────────────────
   问题：4:20 那份日志只给到 boot reason=4（panic）+ 最后几个 Mloop 面包屑，
   主循环把 16 格环冲得干干净净，btc_task 那边一笔都没留下 —— 于是
   「为什么重启」还是只能猜。用户明确不要猜。

   做法：链接期 --wrap=esp_panic_handler。
   · panic_handler.c 里填好 panic_info_t 再调用 esp_panic_handler(info)，
     这个引用跨 .o，--wrap 能截住；
   · 我们在真处理函数之前，把 PC / 异常类型 / 任务名 / 运行毫秒 抄进
     RTC 慢内存（panic 复位不清），然后原样交给真函数；
   · 下次开机 panicSavePrint() 打一行，PC 拿 firmware.elf 的 addr2line
     就能落到函数名 + 行号。
   ─────────────────────────────────────────────────────────────────────

   ★★★ v2.67（2026-12-09 19:02 日志「自己重启了」）
   ─────────────────────────────────────────────────────────────────────
   那份日志只给到 `PANIC pc=40376FAD exc=4 ... task=BTC_TASK
   why=StoreProhibited`，而 pc 拿 addr2line 一查落在 panic_abort 自己身上
   —— 这不是「出错的那条指令」，这是**第二次 fault**：第一次 panic 在打印
   途中把栈踩穿，又 fault 一次，把真正的原因整个覆盖掉了。
   同时 `HWM ... btc=680` / 历史注释「进这条回调只剩 284 字节」说明
   协议栈任务（3072 字节）本来就贴着底飞。

   所以这一版补三件事，把「只能猜」变成「下次一定能指到人」：
   ① **第一现场优先**：record 已经有 magic 就直接返回，后来的第二次 fault
      不许覆盖第一次的记录；
   ② **抄异常帧**：pc / ps / a0~a15 / exccause / excvaddr 全部进 RTC。
      a0 是返回地址，拿它 addr2line 就能落到「谁调用了出错函数」；
      抄之前先验证 frame 落在内部 RAM 且 frame->pc 与 info->addr 对得上，
      对不上就不抄（宁可少几条，不能抄出一堆假寄存器）；
   ③ **抄 abort 调用点**：--wrap=abort / --wrap=__assert_func。
      assert 触发时把 文件名:行号 + 断言表达式 一起存下来 ——
      ESP_ERROR_CHECK / heap_caps 的断言都有明确的表达式，一眼就能定位。
   ───────────────────────────────────────────────────────────────────── */
#include <Arduino.h>
#include <string.h>
#include <stdlib.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "esp_private/panic_internal.h"   // panic_info_t（与 IDF 4.4 同源）
#include "panicsave.h"
#include "logbuf.h"
#include "hid_phone.h"   // v2.91: hidPeerCount()

#define PS_MAGIC 0x504E4335u   // 'PNC5'（★合并豆包3.02线：bt 12->16、扫栈128->768字，布局变了旧记录不复用）
#define PS_EXC_ABORTWRAP 0xFFFFu

/* Xtensa 异常帧（ESP32/S3 通用布局，与 ESP32 Exception Decoder 一致）：
   pc, ps, a0..a15, sar, exccause, excvaddr，后面才是 lo/mac 寄存器。
   ★ 抄之前会用 frame->pc == info->addr 自校验，布局不对就整段丢弃。 */
struct XtFrameS3 {
  /* ★★★ 3.01（2026-12-11 23:45 日志）：**少了一个字，所有寄存器错位一格。**
     IDF 的 XtExcFrame 第一个字段是 `exit`（xtensa_context.h:106
     `STRUCT_FIELD (long, 4, XT_STK_EXIT, exit)`），我们以前从 pc 开始读，
     于是整份 dump 全部往前错 4 字节：
       · 打印的 "pc" 其实是 exit（栈值 3FCF3BF0）
       · 打印的 "ps" 才是真正的出错 PC（40056F90，和 info->addr 完全一致）
       · 打印的 "a0" 其实是 PS（00060730，PS 的形状）
       · 真正的 a0（返回地址）从来没被打出来 —— 这就是
         「addr2line 永远只能落到 ROM、指不到调用者」的全部原因。
     12-11 22:20 那份日志可以逐条对上，不是推测。 */
  uint32_t exit;      // .exit —— 这一行不能删
  uint32_t pc;
  uint32_t ps;
  uint32_t a[16];
  uint32_t sar;
  uint32_t exccause;
  uint32_t excvaddr;
};

/* ★ 3.53-c3：C3 是 RISC-V，IDF 的异常帧是 RvExcFrame（rvruntime-frames.h）：
   顺序 mepc, ra, sp, gp, tp, t0..t2, s0, s1, a0..a7, s2..s11, t3..t6,
   mstatus, mtvec, mcause, mtval, mhartid。以前这里直接按 XtFrameS3 读，
   C3 上 pc/ps/cause 全是错位垃圾。下面按真实布局取，映射到同一份 PanicRec：
     fpc=mepc, cause=mcause, vaddr=mtval, a[0]=ra, a[1]=sp, a[2]=gp, a[3]=tp,
     a[4..5]=s0..s1, a[6..13]=a0..a7, a[14..15]=s2..s3。 */
struct RvFrameC3 {
  uint32_t mepc, ra, sp, gp, tp;
  uint32_t t0, t1, t2;
  uint32_t s0, s1;
  uint32_t a0, a1, a2, a3, a4, a5, a6, a7;
  uint32_t s2, s3, s4, s5, s6, s7, s8, s9, s10, s11;
  uint32_t t3, t4, t5, t6;
  uint32_t mstatus, mtvec, mcause, mtval, mhartid;
};

#if defined(CONFIG_IDF_TARGET_ESP32C3)
#define PS_RAM_LO 0x3FC80000UL   /* C3 DRAM 0x3FC80000..0x3FCE0000 */
#define PS_RAM_HI 0x3FCE0000UL
#else
#define PS_RAM_LO 0x3E000000UL
#define PS_RAM_HI 0x3FE00000UL
#endif

struct PanicRec {
  uint32_t magic;
  uint32_t pc;       // info->addr：出错的那条指令
  uint32_t exc;      // panic_exception_t：0=debug 1=iwdt 2=twdt 3=abort 4=fault
  uint32_t core;     // 哪个核
  uint32_t ms;       // 崩的时候开机多久
  uint32_t frame;    // 异常帧指针（有它才能人工回溯）
  uint32_t fpc;      // 帧里的 pc（自校验用）
  uint32_t fps;
  uint32_t cause;    // EXCCAUSE：29 = StoreProhibited，28 = LoadProhibited
  uint32_t vaddr;    // EXCVADDR：出错访问的地址
  uint32_t a[16];    // a0 = 返回地址
  uint32_t fok;      // ★ v2.75：帧是否与 info->addr 对得上（1=可信 2=只作参考）
  uint32_t abortPc;  // abort() 的调用点
  uint32_t assertLine;
  char     task[16]; // 当前任务名
  char     why[48];  // info->reason / description 原文
  char     aFile[40];// assert 的文件
  char     aExpr[64];// assert 的表达式
  uint32_t hwm;      // ★ v2.91：assert 那一瞬当前任务还剩多少栈
  uint32_t heapAt;   // ★ v2.91：assert 那一瞬的空闲堆
  /* ★ 2.98：粗栈回溯。spinlock 的 assert 只给「锁函数自己」的地址 ——
     inline 展开后 __builtin_return_address(0) 落回 xPortEnterCriticalTimeout
     内部，addr2line 永远指不到「谁在拿这把锁」。这里把当前栈往上扫 3KB（768 字，
     ★合并豆包3.02线：原 512B 扫不到 Bluedroid 深层帧），
     把落在代码段的值抄下来，开机逐个 addr2line 就能看到调用链。 */
  uint32_t sp;       // assert 那一瞬的栈指针
  uint32_t btN;
  uint32_t bt[16];   // ★合并豆包3.02线：12->16
};

RTC_NOINIT_ATTR static PanicRec g_ps;

extern "C" void __real_esp_panic_handler(panic_info_t* info);
extern "C" void __real_abort(void) __attribute__((noreturn));

static void copyStr(char* dst, size_t cap, const char* src) {
  if (!dst || cap == 0) return;
  size_t n = 0;
  if (src) {
    while (src[n] && n < cap - 1) n++;
    if (n) memcpy(dst, src, n);
  }
  dst[n] = 0;
}

/* 只在 panic 路径上调用：不分配、不加锁、不格式化。 */
static void psTask() {
  const char* t = "";
  if (xTaskGetCurrentTaskHandle()) t = pcTaskGetName(NULL);
  copyStr(g_ps.task, sizeof(g_ps.task), t);
}

/* 帧只在内部 RAM 才敢读；越界就整段不要（panic 里再 fault 会连环崩）。
   ★★★ v2.75：以前 `f->pc != g_ps.pc` 就整段丢弃，于是 2026-12-10 17:40 那次
   只剩 pc=40056F0D（ROM，addr2line 查不到）—— 又一次「找不到人」。
   现在对不上也照抄，只是把 fok 标成 2：帧里的 pc / a0 才是第一现场，
   而 info->addr 经常是二次 fault 落在 panic_abort 里的地址。 */
static void psFrame(const void* fp) {
  uintptr_t p = (uintptr_t)fp;
  if (p < PS_RAM_LO || p > PS_RAM_HI || (p & 3)) return;
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  const RvFrameC3* f = (const RvFrameC3*)fp;
  g_ps.fok = (f->mepc == g_ps.pc) ? 1 : 2;
  g_ps.fpc = f->mepc;
  g_ps.fps = f->mstatus;
  g_ps.cause = f->mcause;
  g_ps.vaddr = f->mtval;
  g_ps.a[0] = f->ra;  g_ps.a[1] = f->sp;  g_ps.a[2] = f->gp;  g_ps.a[3] = f->tp;
  g_ps.a[4] = f->s0;  g_ps.a[5] = f->s1;
  g_ps.a[6] = f->a0;  g_ps.a[7] = f->a1;  g_ps.a[8] = f->a2;  g_ps.a[9] = f->a3;
  g_ps.a[10] = f->a4; g_ps.a[11] = f->a5; g_ps.a[12] = f->a6; g_ps.a[13] = f->a7;
  g_ps.a[14] = f->s2; g_ps.a[15] = f->s3;
  g_ps.sp = f->sp;            // 异常发生前的栈指针，回溯从这里往上扫
#else
  const XtFrameS3* f = (const XtFrameS3*)fp;
  g_ps.fok = (f->pc == g_ps.pc) ? 1 : 2;
  g_ps.fpc = f->pc;
  g_ps.fps = f->ps;
  g_ps.cause = f->exccause;
  g_ps.vaddr = f->excvaddr;
  for (int i = 0; i < 16; i++) g_ps.a[i] = f->a[i];
  g_ps.sp = f->a[1];          // 异常发生前的栈指针，回溯从这里往上扫
#endif
}

/* ★★★ 3.01：硬件异常也要有「调用链」。
   以前只有 assert 路径会扫栈（PANICBT），硬件 fault 只给一个 pc ——
   而这次 pc 落在 ROM 里一个未导出的 memcpy 分支上，没有 a0 就永远指不到人。
   这段只读内存、不分配：从 sp 起扫 768 个字（★合并豆包3.02线），把落在代码段的值收进 bt[]，
   开机后逐个 addr2line，就能看到「谁调了 memcpy」。
   越界立刻停 —— panic 里再 fault 一次会把第一现场整个冲掉。 */
static void psScanStack(uint32_t sp) {
  if (sp < PS_RAM_LO || sp > PS_RAM_HI) return;
  int k = 0;
  for (int i = 0; i < 768 && k < 16; i++) {
    uintptr_t p = (uintptr_t)sp + (uintptr_t)i * 4;
    if (p < PS_RAM_LO || p >= PS_RAM_HI) break;
    uint32_t v = *(volatile uint32_t*)p;
    if ((v >= 0x40000000UL && v < 0x40400000UL) ||
        (v >= 0x42000000UL && v < 0x44000000UL)) {
      if (k == 0 || g_ps.bt[k - 1] != v) g_ps.bt[k++] = v;
    }
  }
  g_ps.btN = (uint32_t)k;
}

extern "C" void __wrap_esp_panic_handler(panic_info_t* info) {
  /* ★ v2.67：第一现场优先。第二次 fault 的 pc 会落在 panic_abort 里，
     对定位毫无用处，却会把第一次的记录冲掉。 */
  if (g_ps.magic == PS_MAGIC) {
    __real_esp_panic_handler(info);
    return;
  }
  memset(&g_ps, 0, sizeof(g_ps));
  g_ps.magic = PS_MAGIC;
  g_ps.ms = millis();
  if (info) {
    g_ps.pc    = (uint32_t)(uintptr_t)info->addr;
    g_ps.exc   = (uint32_t)info->exception;
    g_ps.core  = (uint32_t)info->core;
    g_ps.frame = (uint32_t)(uintptr_t)info->frame;
    copyStr(g_ps.why, sizeof(g_ps.why),
            info->reason ? info->reason : info->description);
    if (info->exception == PANIC_EXCEPTION_FAULT && info->frame)
      psFrame(info->frame);
  }
  psTask();
  /* ★ 3.01：硬件 fault 也把调用链抄下来（sp 由 psFrame 从 a1 取出）。
     sp 不可信就跳过，宁可没有，也不要抄一堆假的返回地址。 */
  if (g_ps.exc == 4 && g_ps.sp) psScanStack(g_ps.sp);
  __real_esp_panic_handler(info);
}

/* ★ v2.67：assert 先记「谁断言了什么」，再走 abort。
   ★★★ v2.91（2026-12-11 13:21 日志）：上一版这里只记了 file:line+表达式，
   而 abortPc 是 __wrap_abort 里用 return_address(0) 取的 —— 那个返回地址指向
   **我们自己的 __wrap___assert_func**，addr2line 只能落到包装函数上，等于没记。
   于是 `spinlock.h:122` 这种断言永远只能停在「锁值被写坏」这一步，指不到人。

   现在在这里直接取 __builtin_return_address(0)：它就是 assert 展开处所在函数
   （例如 spinlock_acquire）**被谁调用**的那条返回地址，addr2line 一查就是
   「哪个函数在拿这把锁」。同时把当前任务剩余栈 / 空闲堆一起存下来 ——
   如果 hwm 已经贴地，那这次就是爆栈把相邻内存踩了。 */
extern "C" void __wrap___assert_func(const char* file, int line,
                                     const char* func, const char* expr) {
  (void)func;
  if (g_ps.magic != PS_MAGIC) {
    memset(&g_ps, 0, sizeof(g_ps));
    g_ps.magic = PS_MAGIC;
    g_ps.exc = PS_EXC_ABORTWRAP;
    g_ps.ms = millis();
    g_ps.assertLine = (uint32_t)line;
    copyStr(g_ps.aFile, sizeof(g_ps.aFile), file);
    copyStr(g_ps.aExpr, sizeof(g_ps.aExpr), expr);
    /* 真凶调用点。取不到就是 0，打印时会写 00000000，一眼能区分。 */
    g_ps.abortPc = (uint32_t)(uintptr_t)__builtin_return_address(0);
    g_ps.hwm     = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
    g_ps.heapAt  = (uint32_t)ESP.getFreeHeap();
    /* ★ 2.98：粗栈回溯。只读、不分配；上限 512 字节（一定还在本任务栈内）。
       收集所有落在代码段/IROM 的值 —— 函数返回地址就躺在栈上，扫出来
       再拿 addr2line 逐个查，就能看到「是哪个函数在拿这把锁」。
       spinlock 的 assert 本身给不出调用者：inline 展开后
       return_address(0) 又落回 xPortEnterCriticalTimeout 里。 */
    {
      uintptr_t sp = (uintptr_t)__builtin_frame_address(0);
      g_ps.sp = (uint32_t)sp;
      int k = 0;
      for (int i = 0; i < 768 && k < 16; i++) {
        uintptr_t p = sp + (uintptr_t)i * 4;
        if (p < PS_RAM_LO || p >= PS_RAM_HI) break;   // 出内部 RAM 立刻停
        uint32_t v = *(volatile uint32_t*)p;
        if ((v >= 0x40000000UL && v < 0x40400000UL) ||
            (v >= 0x42000000UL && v < 0x44000000UL)) {
          if (k == 0 || g_ps.bt[k - 1] != v) g_ps.bt[k++] = v;
        }
      }
      g_ps.btN = (uint32_t)k;
    }
    psTask();
  }
  abort();
}

/* ★ v2.67：abort() 的调用点。assert 路径会先命中上面的包装，这里只补 abortPc。 */
extern "C" void __wrap_abort(void) {
  if (g_ps.magic != PS_MAGIC) {
    memset(&g_ps, 0, sizeof(g_ps));
    g_ps.magic = PS_MAGIC;
    g_ps.exc = PS_EXC_ABORTWRAP;
    g_ps.ms = millis();
    psTask();
  }
  if (!g_ps.abortPc)
    g_ps.abortPc = (uint32_t)(uintptr_t)__builtin_return_address(0);
  __real_abort();
}

void panicSavePrint() {
  if (g_ps.magic != PS_MAGIC) {
    logAdd("PANIC none");
    return;
  }
  g_ps.magic = 0;   // 只报一次，别让下一次正常重启还带着旧现场

  if (g_ps.exc == PS_EXC_ABORTWRAP) {
    logf("PANIC abort pc=%08X task=%s %s:%u %s",
         (unsigned)g_ps.abortPc, g_ps.task,
         g_ps.aFile[0] ? g_ps.aFile : "?", (unsigned)g_ps.assertLine,
         g_ps.aExpr[0] ? g_ps.aExpr : "-");
    /* ★ v2.91：栈余量 + 空闲堆。hwm 贴近 0 就是爆栈踩坏邻居；
       还剩几百字节就说明不是栈，是越界写到了别的对象上。 */
    logf("PANICA hwm=%u heap=%u links=%u sp=%08X",
         (unsigned)g_ps.hwm, (unsigned)g_ps.heapAt, (unsigned)hidPeerCount(),
         (unsigned)g_ps.sp);
    /* ★ 2.98：栈上扫出来的候选返回地址，逐个 addr2line 定位调用链。 */
    if (g_ps.btN) {
      char line[160];
      int p = 0;
      p += snprintf(line + p, sizeof(line) - p, "PANICBT n=%u", (unsigned)g_ps.btN);
      for (uint32_t i = 0; i < g_ps.btN && p < (int)sizeof(line) - 12; i++)
        p += snprintf(line + p, sizeof(line) - p, " %08X", (unsigned)g_ps.bt[i]);
      logAdd(line);
    }
    return;
  }

  /* exc: 3=abort（assert/内存越界等主动 abort） 4=硬件异常（LoadProhibited 之类） */
  logf("PANIC pc=%08X exc=%u core=%u ms=%u frame=%08X task=%s why=%s",
       (unsigned)g_ps.pc, (unsigned)g_ps.exc, (unsigned)g_ps.core,
       (unsigned)g_ps.ms, (unsigned)g_ps.frame, g_ps.task, g_ps.why);
  if (g_ps.fpc || g_ps.sp) {
    logf("PANICF fpc=%08X ps=%08X cause=%u vaddr=%08X fok=%u sp=%08X",
         (unsigned)g_ps.fpc, (unsigned)g_ps.fps,
         (unsigned)g_ps.cause, (unsigned)g_ps.vaddr, (unsigned)g_ps.fok,
         (unsigned)g_ps.sp);
    logf("PANICR a0=%08X a1=%08X a2=%08X a3=%08X a4=%08X a5=%08X a6=%08X a7=%08X",
         (unsigned)g_ps.a[0], (unsigned)g_ps.a[1], (unsigned)g_ps.a[2],
         (unsigned)g_ps.a[3], (unsigned)g_ps.a[4], (unsigned)g_ps.a[5],
         (unsigned)g_ps.a[6], (unsigned)g_ps.a[7]);
    logf("PANICR a8=%08X a9=%08X a10=%08X a11=%08X a12=%08X a13=%08X a14=%08X a15=%08X",
         (unsigned)g_ps.a[8], (unsigned)g_ps.a[9], (unsigned)g_ps.a[10],
         (unsigned)g_ps.a[11], (unsigned)g_ps.a[12], (unsigned)g_ps.a[13],
         (unsigned)g_ps.a[14], (unsigned)g_ps.a[15]);
  }
  /* ★ 3.01：硬件 fault 的调用链候选（栈上扫出来的代码段地址）。 */
  if (g_ps.btN) {
    char line[160];
    int p = 0;
    p += snprintf(line + p, sizeof(line) - p, "PANICBT n=%u", (unsigned)g_ps.btN);
    for (uint32_t i = 0; i < g_ps.btN && p < (int)sizeof(line) - 12; i++)
      p += snprintf(line + p, sizeof(line) - p, " %08X", (unsigned)g_ps.bt[i]);
    logAdd(line);
  }
}
