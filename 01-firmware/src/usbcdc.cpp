#include "usbcdc.h"
#include "blectl.h"
#include "logbuf.h"
#include <string.h>

#if CONFIG_IDF_TARGET_ESP32S3

#define USBQ_N    96        // 日志行数（96 × 208 ≈ 20KB）
#define USBQ_COLS 208
#define USB_LINE  2048      // 串口命令最大一行（3.24：OTA 一块 1024 hex + 前缀）

static char g_q[USBQ_N][USBQ_COLS];
static volatile int g_qh = 0, g_qt = 0;
static portMUX_TYPE g_qmux = portMUX_INITIALIZER_UNLOCKED;

static char  g_rx[USB_LINE];
static int   g_rxn = 0;
static bool  g_ready = false;

static void qPush(const char* line, size_t n) {
  if (!line || n == 0) return;
  if (n > USBQ_COLS - 1) n = USBQ_COLS - 1;
  portENTER_CRITICAL(&g_qmux);
  int h = g_qh;
  memcpy(g_q[h], line, n);
  g_q[h][n] = 0;
  int nh = (h + 1) % USBQ_N;
  g_qh = nh;
  if (nh == g_qt) g_qt = (g_qt + 1) % USBQ_N;   // 满了丢最旧
  portEXIT_CRITICAL(&g_qmux);
}

void usbcdcLogLine(const char* line) {
  qPush(line, strlen(line));
}

bool usbcdcUp() {
  return g_ready && (bool)USBSerial;
}

/* ★ 3.25：双口。
   板子上那颗 CH343 接的是 UART0（GPIO43/44），数据线插它的时候 S3 原生 USB
   压根没枚举，以前只往 USBSerial 写 → 手机侧一个字节也收不到（「读不到状态、
   示波器没图」）。现在两个口同时喂，哪根线先插上都能通。 */
static bool g_u0 = false;

size_t usbcdcWrite(const char* s, size_t n) {
  if (!s || !n) return 0;
  if (!g_ready) return 0;
  size_t w = 0;
  if ((bool)USBSerial) w = USBSerial.write((const uint8_t*)s, n);
  if (g_u0) {
    Serial.write((const uint8_t*)s, n);
    if (w == 0) w = n;
  }
  return w;
}

void usbcdcBegin() {
  /* 3.24：OTA 是按行喂 1MB 的包，256B 默认接收缓冲会让主机侧走走停停。 */
  USBSerial.setRxBufferSize(4096);
  USBSerial.begin(921600);
  /* 3.25：UART0 同步开，波特率跟板载 CH343 对齐；关掉框架的调试输出，
     否则 log_e/log_d 会和命令流混在一起。 */
  Serial.begin(921600);
  Serial.setRxBufferSize(4096);
  Serial.setDebugOutput(false);
  g_u0 = true;
  g_ready = true;
  logAdd("usb 921600 ready (S3 native + uart0)");
}

/* 一行命令：交给 blectl 的同一套解析（connId = CTL_CONN_SERIAL 视为可信）。 */
static void runLine(const char* s) {
  if (!s || !*s) return;
  bctlSerialLine(s);
}

/* 从一条流里收命令。一行一条，\r 或 \n 都算结束。 */
template <typename T>
static void pumpRx(T& src) {
  uint8_t rb[512];
  while (src.available() > 0) {
    int n = src.read(rb, sizeof(rb));
    if (n <= 0) break;
    for (int i = 0; i < n; i++) {
      int c = rb[i];
      if (c == '\r' || c == '\n') {
        if (g_rxn > 0) {
          g_rx[g_rxn] = 0;
          runLine(g_rx);
          g_rxn = 0;
        }
        continue;
      }
      if (g_rxn < USB_LINE - 1) g_rx[g_rxn++] = (char)c;
      else g_rxn = 0;            // 超长行直接丢弃，宁可报错也不要截半条执行
    }
  }
}

void usbcdcLoop() {
  if (!g_ready) return;

  /* 1) 先把攒下的日志吐出去（两个口都没有就直接丢掉，不留内存垃圾）。
     ★ 3.25：只要 UART0 在，也算「有人在听」——CH343 那条线没有 USBSerial。 */
  if ((bool)USBSerial || g_u0) {
    int guard = 0;
    while (g_qt != g_qh && guard++ < 12) {
      int t = g_qt;
      char buf[USBQ_COLS + 2];
      portENTER_CRITICAL(&g_qmux);
      size_t n = strlen(g_q[t]);
      memcpy(buf, g_q[t], n);
      g_qt = (t + 1) % USBQ_N;
      portEXIT_CRITICAL(&g_qmux);
      buf[n++] = '\r';
      buf[n++] = '\n';
      usbcdcWrite(buf, n);
    }
  } else {
    /* 没插线：直接把读写指针并到一起，避免积压。 */
    portENTER_CRITICAL(&g_qmux);
    g_qt = g_qh;
    portEXIT_CRITICAL(&g_qmux);
  }

  /* 2) 收命令。
     ★ 3.24：按块读 —— OTA 一行 1KB 多，逐字节 available()/read() 在
     1MB 的包上要多绕 200 多万次循环，主循环被拖到没有空处理蓝牙事件。
     ★ 3.25：两个口都收（原生 USB + UART0/CH343）。 */
  pumpRx(USBSerial);
  pumpRx(Serial);
}

#elif defined(CARKEY_BOARD_C3)

/* ══════════════════════════════════════════════════════════════════════
   ★★★ 3.53-c3e：ESP32-C3 的 USB 配置/日志通道 —— 纯轮询 USB-Serial-JTAG。
   ──────────────────────────────────────────────────────────────────────
   背景：C3 SuperMini / C3-MINI-1 板上只有芯片原生的 USB-Serial-JTAG
   （GPIO18/19，303A:1001），没有 CH343。v1.65 打开 Arduino 的 HWCDC
   会 Illegal instruction，当时把 C3 的 USB 通道整个关掉了 —— 结果 C3 上
   Q:/P:/O: 一条都收不到：主机写进来的字节没人读，OUT FIFO 只有 64 字节，
   填满后主机侧写全部超时（App 报「写不进去（Q:status）」）。

   3.53-c3e 重写发送侧，修掉 3.53-c3d 的四个硬伤（现场表现：USB 读不到数据、
   像是卡住）：

   1) 一次 write_txfifo 不能超过 64 字节！TX FIFO 只有 64 深，以前直接传
      「剩余全长」（一条 100 多字节的日志、1024 字节的响应都这么传），
      超出部分被硬件丢掉，主机收到的每一行都是缺字/错位的。
      → 现在按 64 字节一包：写满一包就 wr_done，等 serial_in_ep_data_free
        重新变 1（主机取走）再续下一包。
   2) 以前主机慢一拍（noProgMs=10/30ms 内没进展）就把「这一行剩下的字节」
      丢掉，可记录已经被取走、再也补不回来：App 按 '\n' 断行，收到
      半行之后后面的内容全部拼到这一行上 —— 解析器从此错位，界面上就是
      「USB 卡住、读不到数据」。→ 现在所有输出都是「整条记录」进环形缓冲
      （[2 字节长度][内容]），记录只整条追加或整条丢弃；发了一半的记录
      留在环里，主机回来接着发完，永不吐半条。
   3) 以前每次调用都 delay(1) 死等，一条大响应把主循环堵住几百毫秒。
      → txPumpBurst() 每次最多占主循环 3ms，其余时间主循环照常跑蓝牙。
   4) 主机在线判据只有 SOF/写成功。→ 增加「上一包 FIFO 被取走」作为第二个
      证据；收到 USB 总线复位（主机重新枚举/重新打开）时清掉旧会话残包，
      并把收了一半的命令行清空。

   另外：开机横幅那几行以前走 esp_rom_printf → UART0（C3 没引出），USB 上
   看不到；现在 ckPrintf 一律进发送环，App 能直接看到 "=== CarKey v… ==="。
   ══════════════════════════════════════════════════════════════════════ */

#include "hal/usb_serial_jtag_ll.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define USB_LINE      2048      // 串口命令最大一行（OTA 一块 1024 hex + 前缀）
#define C3_TXCAP      24640     // 发送环容量：装得下最大一条响应（RESP_CAP 24576 + 余量）
#define C3_UP_MS      1500      // 多久没有主机活动证据就算主机不在
#define C3_TXWAIT_MS  400       // 响应进不了环时最多等多久（等主机取走旧数据）

/* 发送环：每条记录 = [2 字节长度][内容…]，记录之间首尾相接。
   · 记录只整条追加/整条丢弃 —— 不会出现发到一半的 JSON/日志行
   · g_txTail 先把记录头 2 字节吃掉，再逐段把内容装进 64 字节的 USB 包；
     主机不取（FIFO 不空）时游标停住，主机回来接着发，不丢字节。 */
static char     g_tx[C3_TXCAP];
static volatile uint32_t g_txHead = 0;    // 下一条记录的写入位置
static volatile uint32_t g_txTail = 0;    // 当前发送位置
static volatile uint32_t g_txUsed = 0;    // 环内未发字节数（含记录头）
static volatile uint32_t g_txRecLeft = 0; // 当前记录还没装包的字节数（0=在记录边界）
static portMUX_TYPE g_txMux = portMUX_INITIALIZER_UNLOCKED;
static bool g_txArmed = false;            // 刚写过一包、正在等主机取走

static char g_rx[USB_LINE];
static int  g_rxn = 0;
static bool g_ready = false;
static volatile bool g_hostSeen = false;
static volatile uint32_t g_hostAt = 0;
static uint32_t g_busResetN = 0;
static uint32_t g_txDropN = 0;

static void hostTouch() { g_hostSeen = true; g_hostAt = millis(); }

bool usbcdcUp() {
  return g_ready && g_hostSeen && (uint32_t)(millis() - g_hostAt) < C3_UP_MS;
}

/* 整条追加一条记录。放不下就返回 false（调用方决定等还是丢），绝不写半条。 */
static bool txPushRec(const char* s, size_t n) {
  if (!s || n == 0 || n > 0xFFF0) return false;
  portENTER_CRITICAL(&g_txMux);
  if (g_txUsed + 2 + n > C3_TXCAP) { portEXIT_CRITICAL(&g_txMux); return false; }
  uint32_t h = g_txHead;
  g_tx[h] = (uint8_t)(n & 0xFF);
  g_tx[(h + 1) % C3_TXCAP] = (uint8_t)((n >> 8) & 0xFF);
  uint32_t p = (h + 2) % C3_TXCAP;
  size_t first = C3_TXCAP - p;
  if (first > n) first = n;
  memcpy(g_tx + p, s, first);
  if (n > first) memcpy(g_tx + first, s + first, n - first);
  g_txHead = (uint32_t)((p + n) % C3_TXCAP);
  g_txUsed += (uint32_t)(2 + n);
  portEXIT_CRITICAL(&g_txMux);
  return true;
}

/* 日志行：一条记录里直接带上 "\r\n"，不用额外的栈缓冲。 */
static bool txPushLine(const char* s, size_t n) {
  if (!s || n == 0) return false;
  if (n > 0xFFF0) n = 0xFFF0;
  size_t total = n + 2;
  portENTER_CRITICAL(&g_txMux);
  if (g_txUsed + 2 + total > C3_TXCAP) { portEXIT_CRITICAL(&g_txMux); return false; }
  uint32_t h = g_txHead;
  g_tx[h] = (uint8_t)(total & 0xFF);
  g_tx[(h + 1) % C3_TXCAP] = (uint8_t)((total >> 8) & 0xFF);
  uint32_t p = (h + 2) % C3_TXCAP;
  size_t first = C3_TXCAP - p;
  if (first > n) first = n;
  memcpy(g_tx + p, s, first);
  if (n > first) memcpy(g_tx + first, s + first, n - first);
  uint32_t q = (uint32_t)((p + n) % C3_TXCAP);
  g_tx[q] = '\r';
  g_tx[(q + 1) % C3_TXCAP] = '\n';
  g_txHead = (uint32_t)((q + 2) % C3_TXCAP);
  g_txUsed += (uint32_t)(2 + total);
  portEXIT_CRITICAL(&g_txMux);
  return true;
}

/* 按「实际写进 FIFO 的字节数」推进发送游标。 */
static void txCommit(uint32_t n) {
  portENTER_CRITICAL(&g_txMux);
  uint32_t tt = g_txTail, tu = g_txUsed, tr = g_txRecLeft;
  while (n > 0 && tu > 0) {
    if (tr == 0) {
      uint32_t rl = (uint32_t)g_tx[tt] | ((uint32_t)g_tx[(tt + 1) % C3_TXCAP] << 8);
      tt = (tt + 2) % C3_TXCAP;
      tu -= 2;
      tr = rl;
      if (rl == 0) continue;
    }
    uint32_t take = (n < tr) ? n : tr;
    tt = (tt + take) % C3_TXCAP;
    tr -= take;
    tu -= take;
    n -= take;
  }
  g_txTail = tt; g_txUsed = tu; g_txRecLeft = tr;
  portEXIT_CRITICAL(&g_txMux);
}

/* 装一个 ≤64 字节的 USB 包并交给硬件（wr_done）。发完 serial_in_ep_data_free
   拉低，直到主机真的把这包取走才重新变高 —— 这是「主机在线」的第二个证据。 */
static size_t txPumpOne() {
  if (!usb_serial_jtag_ll_txfifo_writable()) return 0;
  uint8_t pkt[64];
  size_t k = 0;
  portENTER_CRITICAL(&g_txMux);
  uint32_t tt = g_txTail, tu = g_txUsed, tr = g_txRecLeft;
  while (k < 64 && tu > 0) {
    if (tr == 0) {
      uint32_t rl = (uint32_t)g_tx[tt] | ((uint32_t)g_tx[(tt + 1) % C3_TXCAP] << 8);
      tt = (tt + 2) % C3_TXCAP;
      tu -= 2;
      tr = rl;
      if (rl == 0) continue;
    }
    size_t take = 64 - k;
    if (take > tr) take = tr;
    size_t first = C3_TXCAP - tt;
    if (first > take) first = take;
    memcpy(pkt + k, g_tx + tt, first);
    if (take > first) memcpy(pkt + k + first, g_tx, take - first);
    tt = (uint32_t)((tt + take) % C3_TXCAP);
    tr -= (uint32_t)take;
    tu -= (uint32_t)take;
    k += take;
  }
  portEXIT_CRITICAL(&g_txMux);
  if (k == 0) return 0;
  int w = usb_serial_jtag_ll_write_txfifo(pkt, (uint32_t)k);
  if (w <= 0) return 0;
  txCommit((uint32_t)w);
  usb_serial_jtag_ll_txfifo_flush();
  g_txArmed = true;
  return (size_t)w;
}

/* 在 budgetMs 内尽量往外发（主机在取时约 64B/ms；主机不取时最多等 budgetMs） */
static size_t txPumpBurst(uint32_t budgetMs) {
  size_t tot = 0;
  uint32_t t0 = millis();
  for (;;) {
    size_t w = txPumpOne();
    if (w > 0) { tot += w; continue; }
    if (g_txUsed == 0) break;
    if (!usb_serial_jtag_ll_txfifo_writable()) {
      if ((uint32_t)(millis() - t0) >= budgetMs) break;
      delay(1);
    } else {
      break;
    }
  }
  return tot;
}

/* 主机不在：丢掉所有「还没开始发」的整条记录；已经发了一半的那条保留，
   主机回来接着发完（不然 App 那边就是半行 JSON + 后续内容全部错位）。 */
static void txDropQueued() {
  portENTER_CRITICAL(&g_txMux);
  if (g_txRecLeft == 0) {
    if (g_txUsed) g_txDropN++;
    g_txHead = g_txTail;
    g_txUsed = 0;
  } else if (g_txUsed > g_txRecLeft) {
    g_txDropN++;
    g_txHead = (uint32_t)((g_txTail + g_txRecLeft) % C3_TXCAP);
    g_txUsed = g_txRecLeft;
  }
  portEXIT_CRITICAL(&g_txMux);
}

static void txResetAll() {
  portENTER_CRITICAL(&g_txMux);
  g_txHead = g_txTail = g_txUsed = g_txRecLeft = 0;
  portEXIT_CRITICAL(&g_txMux);
  g_txArmed = false;
}

void usbcdcLogLine(const char* line) {
  if (!line || !g_ready) return;
  if (!usbcdcUp()) return;                  // 主机没在听：不留过期日志，直接丢
  if (!txPushLine(line, strlen(line))) g_txDropN++;   // 环满：整行丢，不写半行
}

/* logmac.h 里 C3 的 CKP/CKPL 出口。开机早期的几行（含版本横幅）也进同一条
   记录环 —— 以前就绪前直接 ROM 打印，C3 的 UART0 没引出来，横幅在 USB 上
   根本看不到。 */
extern "C" void ckPrintf(const char* fmt, ...) {
  char b[192];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n > (int)sizeof(b) - 1) n = (int)sizeof(b) - 1;
  while (n > 0 && (b[n - 1] == '\n' || b[n - 1] == '\r')) n--;
  if (n <= 0) return;
  b[n] = 0;
  if (!txPushLine(b, (size_t)n)) g_txDropN++;
}

/* 响应/OTA 回执整条进环。环满时等主机把旧数据取走（最多 C3_TXWAIT_MS）；
   等不到就整条丢弃返回 0 —— App 会重发/超时重试，不会收到半截 JSON。 */
size_t usbcdcWrite(const char* s, size_t n) {
  if (!s || !n || !g_ready) return 0;
  if (n > 0xFFF0) n = 0xFFF0;
  uint32_t t0 = millis();
  while (!txPushRec(s, n)) {
    txPumpBurst(2);
    if ((uint32_t)(millis() - t0) >= C3_TXWAIT_MS) { g_txDropN++; return 0; }
  }
  txPumpBurst(2);
  return n;
}

void usbcdcBegin() {
  g_ready = true;
  hostTouch();          // 给开机这一小段一个窗口：主机在的话 SOF/RX 会立刻续上
  logAdd("usb usb-jtag ready (C3 poll v2)");
}

/* 从 EP1 OUT FIFO 收命令：一行一条，\r 或 \n 都算结束。 */
static void pumpRxUsb() {
  uint8_t rb[128];
  for (int round = 0; round < 32; round++) {
    int n = usb_serial_jtag_ll_read_rxfifo(rb, sizeof(rb));
    if (n <= 0) break;
    hostTouch();
    for (int i = 0; i < n; i++) {
      uint8_t c = rb[i];
      if (c == '\r' || c == '\n') {
        if (g_rxn > 0) {
          g_rx[g_rxn] = 0;
          bctlSerialLine(g_rx);
          g_rxn = 0;
        }
        continue;
      }
      if (g_rxn < USB_LINE - 1) g_rx[g_rxn++] = (char)c;
      else g_rxn = 0;            // 超长行直接丢弃，宁可报错也不要截半条执行
    }
  }
}

void usbcdcLoop() {
  if (!g_ready) return;

  /* 1) 总线复位（主机重新枚举/重新打开串口）：旧会话的数据全部作废 */
  if (USB_SERIAL_JTAG.int_raw.usb_bus_reset_int_raw) {
    USB_SERIAL_JTAG.int_clr.usb_bus_reset_int_clr = 1;
    txResetAll();
    g_rxn = 0;
    g_busResetN++;
    logf("usb bus reset #%u", (unsigned)g_busResetN);
  }

  /* 2) 主机在线证据：SOF（主机在跑） / 上一包被取走（主机在读） / 收到命令 */
  if (USB_SERIAL_JTAG.int_raw.sof_int_raw) {
    USB_SERIAL_JTAG.int_clr.sof_int_clr = 1;
    hostTouch();
  }
  if (g_txArmed && usb_serial_jtag_ll_txfifo_writable()) {
    g_txArmed = false;
    hostTouch();
  }

  /* 3) 往外发 */
  if (!usbcdcUp()) {
    txDropQueued();
  } else if (g_txUsed > 0) {
    txPumpBurst(3);
  }

  /* 4) 收主机命令（响应经 usbcdcWrite 进环，下一拍继续发） */
  pumpRxUsb();
}

#else  /* 其它目标：USB 配置通道不启用 */

void usbcdcBegin() {}
void usbcdcLoop() {}
void usbcdcLogLine(const char*) {}
size_t usbcdcWrite(const char*, size_t) { return 0; }
bool usbcdcUp() { return false; }

#endif
