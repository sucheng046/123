#include "logbuf.h"
#include <stdarg.h>
#include <esp_attr.h>
#include <esp_partition.h>
#include <stdlib.h>
#include <string.h>
#include "usbcdc.h"

/* ★ v1.25（用户 2026-12-01「日志功能会不会特别耗电？不耗电就做日志记录和导出」）
   200 条 × 92 字节 ≈ 18.4 KB，全部在 RAM 里。写 RAM 不额外耗电（就是几条指令），
   也不会像写 flash 那样有擦写寿命问题、不会在写的时候拉高电流。
   只有用户主动点「导出」时才把这些字节读出来 —— 不导出就完全不产生任何射频或存储动作。
   200 条按实战频率（一次进出车 10~20 条）够回看最近十几次行程。 */
/* ★★★ v2.20（用户 2026-12-07「日志多一点也不影响耗电吧，内存够多」）：
   92 列 × 200 行。问题是**每行只有 70 个字的内容**：
     `[ 123.4] ` 前缀 9 字节 + `%.70s` 截断 ⇒ `HB p=.. far=.. sig=.. n=.. lt=.. rr=..`
   永远打在 `adv=1/0 cfg=1 ` 就断，心跳新加的列一次都没进过日志 ——
   这就是「看不到采样点」的真因（不是没采，是写不进去）。
   现在 200 列 / 180 字内容，160 行 = 32KB 静态 RAM（S3 有 320KB + 8MB PSRAM，
   写 RAM 不耗电、不磨损 flash）。一次进出车 10~20 条，够回看二十来次行程。 */
#define LOG_LINES 160
#define LOG_COLS  200

static char g_line[LOG_LINES][LOG_COLS];
static volatile int g_head = 0;    // 下一条写入位置
static volatile int g_count = 0;
/* ★ 3.47：每行的全局序号（跨掉电递增，见下面「持久日志」） */
static volatile uint32_t g_lineSeq[LOG_LINES];
static volatile uint32_t g_seq = 0;
/* ★ 3.21：上一条日志的时刻。主循环用它判断「已经安静了多久」，安静太久就打一行
   还活着的证据（beat）—— 1921 那份 7.8 秒日志的最后一行之后什么都没有，
   分不清是「主机卡死」还是「只是没人说话」。 */
static volatile uint32_t g_lastMs = 0;
uint32_t logIdleMs() {
  uint32_t now = millis();
  uint32_t last = g_lastMs;
  return last ? (uint32_t)(now - last) : 0xFFFFFFFFUL;
}
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
void logAdd(const char* s) {
  if (!s) return;
  portENTER_CRITICAL(&g_mux);
  int i = g_head;
  // [   123.4] 前缀，方便看"卡了几秒"
  uint32_t ms = millis();
  g_lastMs = ms;
  snprintf(g_line[i], LOG_COLS, "[%6lu.%01lu] %.180s",
           (unsigned long)(ms / 1000), (unsigned long)((ms % 1000) / 100), s);
  g_lineSeq[i] = ++g_seq;
  /* ★★★ 3.23：同一行同时镜像到 USB 串口（独立锁，不嵌套 IO；USB 没插时
     只进几 KB 的内存环，下一次 usbcdcLoop 直接丢掉）。插上数据线就能实时看。 */
  usbcdcLogLine(g_line[i]);
  g_head = (i + 1) % LOG_LINES;
  if (g_count < LOG_LINES) g_count++;
  portEXIT_CRITICAL(&g_mux);
}

void logf(const char* fmt, ...) {
  /* ★ v2.20：80 → 192。原来心跳行在 vsnprintf 这一步就被砍了，
     后面加多少列都没用。注意：**这个函数仍然不许在蓝牙回调里调用**，
     栈开销从 ~300 涨到 ~420 字节，btc_task 只剩 320。 */
  char b[192];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  logAdd(b);
}

/* ══════════════════════════════════════════════════════════════════════
   ★★★ v1.32：延迟日志（给蓝牙回调用）
   ─────────────────────────────────────────────────────────────────────
   写的一端：蓝牙协议栈任务，栈只剩 320 字节 —— 这里只做几次赋值和一次
   6 字节 memcpy，不调 printf、不碰 String、不取锁。
   读的一端：主循环，每拍 logDrain() 把记录格式化成正常日志行。
   两边是单写者单读者，用一个头尾下标就够；写满时丢最旧的一条，
   绝不阻塞回调（阻塞回调 = 蓝牙超时断开）。
   ══════════════════════════════════════════════════════════════════════ */
#define DQ_N 16
struct DRec {
  uint8_t  code;
  uint8_t  x;
  uint16_t aux;
  uint8_t  d[6];
};
static DRec g_dq[DQ_N];
static volatile uint8_t g_dqHead = 0;
static volatile uint8_t g_dqTail = 0;

void logDefer(uint8_t code, const uint8_t* bda, uint8_t x, uint16_t aux) {
  uint8_t h = g_dqHead;
  DRec* r = &g_dq[h];
  r->code = code;
  r->x = x;
  r->aux = aux;
  if (bda) memcpy(r->d, bda, 6);
  else memset(r->d, 0, 6);
  uint8_t nh = (uint8_t)((h + 1) % DQ_N);
  g_dqHead = nh;
  if (nh == g_dqTail) g_dqTail = (uint8_t)((g_dqTail + 1) % DQ_N);
}

/* 手写十六进制：不使用 snprintf（newlib 的格式化函数栈开销很大，
   而这段代码只会在主循环里跑，但保持简单也省得以后再被搬进回调）。 */
static void bda6(const uint8_t* b, char* out) {
  static const char* H = "0123456789ABCDEF";
  if (!b[0] && !b[1] && !b[2] && !b[3] && !b[4] && !b[5]) { out[0] = '-'; out[1] = 0; return; }
  int p = 0;
  for (int i = 0; i < 6; i++) {
    out[p++] = H[b[i] >> 4];
    out[p++] = H[b[i] & 0x0F];
    if (i != 5) out[p++] = ':';
  }
  out[p] = 0;
}

/* ★ 3.33：高频连接日志节流。
   18 秒重连一次就能刷 8 行（link itv / conn itv×3 / auth cmpl / auth ok×2），
   160 行环被吃光 —— 导出的日志只覆盖 45 秒，「上次锁车 35 秒」那段整段丢失，
   根本没法定位。这里只对**成功**的连接协商行做 5 秒节流（失败行一条不少）。 */
static uint32_t g_thrMs[2] = {0, 0};
static bool thrOk(uint8_t slot, uint32_t ms) {
  uint32_t now = millis();
  if (g_thrMs[slot] && (uint32_t)(now - g_thrMs[slot]) < ms) return false;
  g_thrMs[slot] = now;
  return true;
}

void logDrain() {
  while (g_dqTail != g_dqHead) {
    uint8_t t = g_dqTail;
    DRec r = g_dq[t];
    g_dqTail = (uint8_t)((t + 1) % DQ_N);
    char b[18];
    bda6(r.d, b);
    switch (r.code) {
      case DL_AUTH_OK:      if (thrOk(1, 5000)) logf("auth cmpl ok %s pair=%d", b, (int)r.x); break;
      case DL_AUTH_FAIL:    logf("auth fail %s 0x%02X -> kick", b, (unsigned)r.x); break;
      case DL_AUTH_NOENT:   logf("auth %s late ok=%d reason=0x%02X", b, (int)r.aux, (unsigned)r.x); break;
      case DL_KEY_MISS:     logf("auth key missing %s -> re-pair window", b); break;
      case DL_PEER_GONE:    logf("phone gone %s %lus r=0x%02X", b, (unsigned long)r.aux, (unsigned)r.x); break;
      case DL_PEER_LINK:    logf("phone link %s type=%u enc=0", b, (unsigned)r.x); break;
      case DL_PEER_FOREIGN: logf("peer foreign %s", b); break;
      case DL_ADV_FAIL:     logf("HID adv fail 0x%02X", (unsigned)r.x); break;
      /* ★ v2.04：配置客户端连上来先谈 MTU —— 这条日志是「App 到底连没连上」的唯一硬证据。 */
      case DL_MTU:          logf("cfg client mtu=%u conn=%u", (unsigned)r.aux, (unsigned)r.x); break;
      case DL_BLE_AP:       logAdd("BLE 请求开热点"); break;
      case DL_WIFI_JOIN:    logf("wifi join %02X:%02X:%02X%02X", r.d[0], r.d[1], r.d[3], r.d[5]); break;
      case DL_WIFI_LEFT:    logf("wifi left %02X:%02X:%02X%02X", r.d[0], r.d[1], r.d[3], r.d[5]); break;
      case DL_CONN_ITV:     if (thrOk(0, 5000)) logf("conn itv=%ums st=%d", (unsigned)(r.aux * 5 / 4), (int)r.x); break;
      case DL_SLOT_REUSE:   logf("peer slot reuse %u -> %u", (unsigned)r.x, (unsigned)r.aux); break;
      case DL_SLOT_EVICT:   logf("peer slot full -> evict conn=%u", (unsigned)r.aux); break;
      case DL_AWAY_SCAN:    logf("away scan %s %d", r.x ? "on ms" : "fail", (int)r.aux); break;
      case DL_AWAY_ST:      logf("away st mask=%02X at=%u", (unsigned)r.x, (unsigned)r.aux); break;
      case DL_AWAY_ADV:     logf("away adv seen len=%u", (unsigned)r.aux); break;
      default: break;
    }
  }
}

/* ══════════════════════════════════════════════════════════════════════
   ★★★ 3.47（用户 2026-12-15「肯定是断电也不丢呀 这样用户可以更好的调试」）
   ─────────────────────────────────────────────────────────────────────
   持久日志：RAM 环只管「实时看」，每条日志同时追加进 flash 环形账本。
   断电/复位重启后再上电，导出（Q:log）时先把账本里的旧会话日志接在
   本次 RAM 日志前面 —— 断电前的现场一条不丢。

   位置：分区表里现成的 spiffs 数据区（0xc90000 / 3.4MB，本项目从没用过）。
   · 不改分区表；OTA/整片升级只写 bootloader/分区表/otadata/app，不碰这里。
   · 每格 256B（magic + seq + len + crc16 + 最多 240 字），16 格 = 1 个 4KB 扇区，
     只用前 128 扇区 = 512KB = 2048 条（RAM 环 160 条的 12.8 倍）。
   · 写只在主循环 logPersistTick() 里做：有脏才写，一页 256B ≈ 0.7ms；
     一个扇区写满 16 条才擦一次（约 30ms，一趟车通常最多一次）。
   · 每格带 crc16：写一半掉电的格子读回校验不过 → 当无效跳过。
   · 顺序号 g_seq 跨重启续写（开机从 flash 里最大的 seq 继续）。
   ══════════════════════════════════════════════════════════════════════ */
#define PLOG_MAGIC 0x504C4F47UL    // 'PLOG'
#define PLOG_SLOT  256
#define PLOG_TEXT  240
#define PLOG_SECT  4096
#define PLOG_SPER  16              // 每扇区格数
#define PLOG_NSECT 128
#define PLOG_NSLOT (PLOG_SPER * PLOG_NSECT)   // 2048

struct PSlot {
  uint32_t magic;
  uint32_t seq;
  uint16_t len;
  uint16_t crc;
  char text[PLOG_TEXT];
  uint8_t pad[4];
};

static const esp_partition_t* g_ppart = nullptr;
static uint32_t g_pnext = 0;       // 下一个要写的格
static uint32_t g_pseq = 0;        // 已落 flash 的最大序号
static uint32_t g_pnewest = 0;     // g_pseq 所在格（g_pseq>0 时有效）

static uint16_t pcrc(uint32_t seq, const char* t, uint16_t n) {
  uint16_t c = 0xFFFF;
  const uint8_t* p = (const uint8_t*)&seq;
  for (int i = 0; i < 4; i++) {
    c ^= p[i];
    for (int k = 0; k < 8; k++) c = (c & 1) ? (uint16_t)((c >> 1) ^ 0x8408) : (uint16_t)(c >> 1);
  }
  for (uint16_t i = 0; i < n; i++) {
    c ^= (uint8_t)t[i];
    for (int k = 0; k < 8; k++) c = (c & 1) ? (uint16_t)((c >> 1) ^ 0x8408) : (uint16_t)(c >> 1);
  }
  return c;
}

static bool plogRead(uint32_t slot, PSlot* out) {
  if (!g_ppart || slot >= PLOG_NSLOT) return false;
  if (esp_partition_read(g_ppart, slot * PLOG_SLOT, out, PLOG_SLOT) != ESP_OK) return false;
  if (out->magic != PLOG_MAGIC || out->seq == 0 || out->len > PLOG_TEXT) return false;
  if (out->crc != pcrc(out->seq, out->text, out->len)) return false;
  return true;
}

static bool plogWriteSlot(const char* text, uint32_t seq) {
  if (!g_ppart) return false;
  PSlot chk;
  if (esp_partition_read(g_ppart, g_pnext * PLOG_SLOT, &chk, PLOG_SLOT) != ESP_OK) return false;
  bool erased = true;
  const uint8_t* cp = (const uint8_t*)&chk;
  for (size_t i = 0; i < PLOG_SLOT; i++) if (cp[i] != 0xFF) { erased = false; break; }
  if (!erased) {
    /* 这格不是空的（上一轮写满 / 写一半掉电）：整扇区擦掉再用 */
    if (esp_partition_erase_range(g_ppart, (g_pnext / PLOG_SPER) * PLOG_SECT, PLOG_SECT) != ESP_OK)
      return false;
  }
  PSlot s;
  memset(&s, 0xFF, sizeof(s));
  s.magic = PLOG_MAGIC;
  s.seq = seq;
  size_t n = strlen(text);
  if (n > PLOG_TEXT) n = PLOG_TEXT;
  s.len = (uint16_t)n;
  memcpy(s.text, text, n);
  s.crc = pcrc(seq, s.text, s.len);
  if (esp_partition_write(g_ppart, g_pnext * PLOG_SLOT, &s, PLOG_SLOT) != ESP_OK) return false;
  g_pnewest = g_pnext;
  g_pseq = seq;
  g_pnext = (g_pnext + 1) % PLOG_NSLOT;
  return true;
}

/* 开机调用一次（setup，在任何 logAdd 之前）：找到分区并扫出最后一条的序号/位置 */
void logPersistBegin() {
  g_ppart = esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                     ESP_PARTITION_SUBTYPE_DATA_SPIFFS, NULL);
  if (!g_ppart || g_ppart->size < (uint32_t)PLOG_NSECT * PLOG_SECT) { g_ppart = nullptr; return; }
  uint8_t* buf = (uint8_t*)malloc(PLOG_SECT);
  if (!buf) { g_ppart = nullptr; return; }
  uint32_t maxseq = 0, maxslot = 0;
  for (uint32_t sec = 0; sec < PLOG_NSECT; sec++) {
    if (esp_partition_read(g_ppart, sec * PLOG_SECT, buf, PLOG_SECT) != ESP_OK) continue;
    for (int k = 0; k < PLOG_SPER; k++) {
      PSlot* s = (PSlot*)(buf + (size_t)k * PLOG_SLOT);
      if (s->magic != PLOG_MAGIC || s->seq == 0 || s->len > PLOG_TEXT) continue;
      if (s->crc != pcrc(s->seq, s->text, s->len)) continue;
      if (s->seq > maxseq) { maxseq = s->seq; maxslot = sec * PLOG_SPER + (uint32_t)k; }
    }
  }
  free(buf);
  if (maxseq) {
    g_pseq = maxseq;
    g_pnewest = maxslot;
    g_pnext = (maxslot + 1) % PLOG_NSLOT;
    g_seq = maxseq;
  }
}

/* 主循环每拍调用：把 RAM 环里尚未落 flash 的行按序号顺序追加 */
void logPersistTick() {
  if (!g_ppart) return;
  uint32_t newest;
  portENTER_CRITICAL(&g_mux);
  newest = g_seq;
  portEXIT_CRITICAL(&g_mux);
  if (newest == g_pseq) return;
  uint32_t oldest = (newest >= LOG_LINES) ? (newest - LOG_LINES + 1) : 1;
  uint32_t s = g_pseq + 1;
  if (s < oldest) s = oldest;       // 中间那些已被 RAM 环覆盖：放弃
  for (; s <= newest; s++) {
    char b[LOG_COLS];
    bool ok = false;
    portENTER_CRITICAL(&g_mux);
    for (int k = 0; k < LOG_LINES; k++) {
      if (g_lineSeq[k] == s) {
        strncpy(b, g_line[k], LOG_COLS - 1);
        b[LOG_COLS - 1] = 0;
        ok = true;
        break;
      }
    }
    portEXIT_CRITICAL(&g_mux);
    if (!ok) { g_pseq = s; continue; }
    if (!plogWriteSlot(b, s)) break;
  }
}

size_t logDumpTo(char* dst, size_t cap) {
  if (!dst || cap < 8) return 0;
  size_t n = 0;

  /* 第一趟（只读 RAM，不碰 flash）：本次 RAM 环总字节数 + 最旧一行的序号 */
  size_t ramTotal = 0;
  uint32_t ramOldest = 0;
  portENTER_CRITICAL(&g_mux);
  int rc = g_count, rh = g_head;
  int rstart = (rh - rc + LOG_LINES) % LOG_LINES;
  for (int k = 0; k < rc; k++) ramTotal += strlen(g_line[(rstart + k) % LOG_LINES]) + 1;
  if (rc > 0) ramOldest = g_lineSeq[rstart];
  portEXIT_CRITICAL(&g_mux);

  /* 第二趟：flash 账本里比 RAM 更早的行，从新往旧攒到剩余预算 */
  if (g_ppart && g_pseq && ramOldest > 1 && ramTotal + 1 < cap) {
    size_t budget = cap - 1 - ramTotal;
    uint32_t histEnd = g_pseq;
    if (histEnd >= ramOldest) histEnd = ramOldest - 1;
    uint32_t hs = 0;
    size_t hbytes = 0;
    bool any = false;
    PSlot s;
    for (uint32_t q = histEnd; q >= 1; q--) {
      uint32_t d = g_pseq - q;
      if (d >= PLOG_NSLOT) break;
      uint32_t slot = (g_pnewest + PLOG_NSLOT - d) % PLOG_NSLOT;
      if (!plogRead(slot, &s) || s.seq != q) break;
      size_t l = (size_t)s.len + 1;
      if (hbytes + l > budget) break;
      hbytes += l;
      hs = q;
      any = true;
      if (q == 1) break;
    }
    if (any) {
      for (uint32_t q = hs; q <= histEnd; q++) {
        uint32_t d = g_pseq - q;
        if (d >= PLOG_NSLOT) break;
        uint32_t slot = (g_pnewest + PLOG_NSLOT - d) % PLOG_NSLOT;
        if (!plogRead(slot, &s) || s.seq != q) break;
        if (n + s.len + 2 >= cap) break;
        memcpy(dst + n, s.text, s.len);
        n += s.len;
        dst[n++] = '\n';
      }
    }
  }

  /* 第三趟：写本次 RAM 环（同样保住最新行） */
  portENTER_CRITICAL(&g_mux);
  int cnt = g_count, h = g_head;
  int start = (h - cnt + LOG_LINES) % LOG_LINES;
  /* ★★★ v2.20：导出必须保住**最新**的那些行。
     行宽 92→200 之后 160 行最多 32KB，而响应缓冲只有 32KB ——
     旧实现从最旧一条开始写、写满就 break，用户导出的日志正好把
     「崩溃前最后几分钟」切掉，等于又看了一次黑盒。
     现在第一趟先算出要丢掉多少条最旧的行，再从那条开始写。 */
  size_t total = 0;
  for (int k = 0; k < cnt; k++) total += strlen(g_line[(start + k) % LOG_LINES]) + 1;
  while (total + 1 > cap - n && cnt > 0) {
    total -= strlen(g_line[start]) + 1;
    start = (start + 1) % LOG_LINES;
    cnt--;
  }
  for (int k = 0; k < cnt; k++) {
    int i = (start + k) % LOG_LINES;
    size_t len = strlen(g_line[i]);
    if (n + len + 2 >= cap) break;
    memcpy(dst + n, g_line[i], len);
    n += len;
    dst[n++] = '\n';
  }
  portEXIT_CRITICAL(&g_mux);
  dst[n] = 0;
  return n;
}

/* ══════════════════════════════════════════════════════════════════════
   ★★★ v1.29：崩溃面包屑（RTC 保留内存）
   ─────────────────────────────────────────────────────────────────────
   为什么必须这么干：panic 是「当场复位」，RAM 里的环形日志一条都留不下，
   串口又被用户拔了。唯一能跨 panic 活下来的就是 RTC 慢内存（RTC_NOINIT_ATTR），
   它只在真正断电时丢。

   记的东西刻意很少（阶段号 + 堆 + 毫秒），保证写一次就是几条指令，
   不会因为记录本身拖慢蓝牙时序。
   ══════════════════════════════════════════════════════════════════════ */
#define BC_MAGIC 0x434B5231UL   // 'CKR1'
RTC_NOINIT_ATTR static uint32_t g_bcMagic;
RTC_NOINIT_ATTR static uint32_t g_bcStage;
RTC_NOINIT_ATTR static uint32_t g_bcHeap;
RTC_NOINIT_ATTR static uint32_t g_bcMs;
RTC_NOINIT_ATTR static uint32_t g_bcStreak;

static void bcInit() {
  if (g_bcMagic != BC_MAGIC) {      // 第一次上电 / 真断电：整块是随机值，先归零
    g_bcMagic = BC_MAGIC;
    g_bcStage = BC_NONE;
    g_bcHeap = 0;
    g_bcMs = 0;
    g_bcStreak = 0;
  }
}

void bcSet(uint8_t stage) {
  bcInit();
  g_bcStage = stage;
  g_bcHeap = ESP.getFreeHeap();
  g_bcMs = millis();
}

uint8_t  bcLastStage() { bcInit(); return (uint8_t)g_bcStage; }
uint32_t bcLastHeap()  { bcInit(); return g_bcHeap; }
uint32_t bcLastMs()    { bcInit(); return g_bcMs; }

/* 连续异常计数：开机先 +1，跑满 60 秒再清零。
   ⇒ 开机第一行如果看到 streak=3，说明已经连着三次没活过一分钟。 */
uint8_t bcCrashStreak() { bcInit(); return (uint8_t)(g_bcStreak > 255 ? 255 : g_bcStreak); }

void bcBootCount() { bcInit(); if (g_bcStreak < 255) g_bcStreak++; }

void bcCleanBoot() { bcInit(); g_bcStreak = 0; }

/* ══════════════════════════════════════════════════════════════════════
   ★★★ v1.30：动作环（跨复位保留，16 笔）
   ─────────────────────────────────────────────────────────────────────
   为什么还要再加一层：v1.29 的 stage 是「覆盖式」的，而且只有蓝牙任务在写，
   所以四次崩溃全都停在 stage=18，等于什么都没说。真正要回答的是
   「复位那一瞬间，哪个任务的哪一段代码还在跑」。

   这里每个动作写 8 字节（来源 2 + 动作 2 + 毫秒 4），16 笔共 128 字节，
   直接写 RTC 慢内存。不取锁、不分配内存、不加临界区 —— 在 3KB 栈的
   蓝牙回调里也绝对安全。
   ══════════════════════════════════════════════════════════════════════ */
#define BCR_MAGIC 0x434B5232UL   // 'CKR2'
#define BCR_N     32
RTC_NOINIT_ATTR static uint32_t g_bcrMagic;
RTC_NOINIT_ATTR static uint32_t g_bcrHead;
RTC_NOINIT_ATTR static uint16_t g_bcrSrc[BCR_N];
RTC_NOINIT_ATTR static uint16_t g_bcrCode[BCR_N];
RTC_NOINIT_ATTR static uint32_t g_bcrMs[BCR_N];

/* ★ v1.32：再加一张「每个来源最后一笔」的表。
   16 笔的环只够装 ~1.5 轮主循环（主循环每轮打 9 个点），上次崩的时候
   环里全是主循环自己的 mark，别的东西被冲掉了。这张表不受冲刷影响：
   主循环 / 蓝牙任务 / 协议栈回调 / 网络 各留一条，开机一起打。 */
#define BCS_N 4
RTC_NOINIT_ATTR static uint16_t g_srcCode[BCS_N];
RTC_NOINIT_ATTR static uint32_t g_srcMs[BCS_N];
RTC_NOINIT_ATTR static uint32_t g_srcMagic;

static void bcrInit() {
  if (g_bcrMagic != BCR_MAGIC) {
    g_bcrMagic = BCR_MAGIC;
    g_bcrHead = 0;
    for (int i = 0; i < BCR_N; i++) { g_bcrSrc[i] = 0; g_bcrCode[i] = 0; g_bcrMs[i] = 0; }
    for (int i = 0; i < BCS_N; i++) { g_srcCode[i] = 0; g_srcMs[i] = 0; }
    g_srcMagic = BCR_MAGIC;
  }
}

void bcMark(uint8_t src, uint8_t code) {
  if (g_bcrMagic != BCR_MAGIC) bcrInit();
  uint32_t now = millis();
  /* ★ v1.43：「每个来源最后一笔」这张表**先写**，不参与下面的限流。
     以前它写在限流之后，主循环每轮 9 个点里只有第一个（BCM_LOOP）能进表，
     崩溃后打出来的永远是 `main=loop@131439` —— 等于只知道「主循环里崩的」，
     和什么都没说差不多。现在这一行会精确到 loop 里具体哪一个子步骤。 */
  if (src < BCS_N) { g_srcCode[src] = code; g_srcMs[src] = now; }
  /* 主循环每轮打 9 个点，会把环冲成自己的。
     v1.32：限流到 40ms 一条；v2.15 再放到 250ms —— 4:20 那份日志里
     16 格被 Mloop 占满（每 40ms 一条，只覆盖 0.6 秒），其它任务一笔不剩。
     现在 32 格 × 250ms ≈ 8 秒，崩前几秒谁在跑都能看见。
     （「主循环最后一步」由 SRC main= 那张表精确记录，不吃这个限流。） */
  if (src == BC_SRC_MAIN) {
    static uint32_t lastMain = 0;
    if (lastMain && now - lastMain < 250) return;
    lastMain = now;
  }
  uint32_t h = g_bcrHead;
  if (h >= BCR_N) h = 0;
  g_bcrSrc[h] = src;
  g_bcrCode[h] = code;
  g_bcrMs[h] = now;
  g_bcrHead = (h + 1) % BCR_N;
}

static const char* bcToken(uint8_t code) {
  switch (code) {
    case BCM_LOOP: return "loop";
    case BCM_WIFI_LOOP: return "wifiLp";
    case BCM_WEB_LOOP: return "webLp";
    case BCM_BLE_LOOP: return "bleLp";
    case BCM_HID_LOOP: return "hidLp";
    case BCM_EVT_TAKE: return "evt";
    case BCM_DOOR_BRAKE: return "drBrk";
    case BCM_PLAN_TICK: return "plan";
    case BCM_HB: return "hb";
    case BCM_SLEEP: return "sleep";
    case BCM_BTN: return "btn";
    case BCM_RSSI: return "rssi>";
    case BCM_BOOT_START: return "set.up";
    case BCM_BOOT_CFG: return "set.cfg";
    case BCM_BOOT_BT: return "set.bt";
    case BCM_BOOT_HID: return "set.hid";
    case BCM_BOOT_READY: return "set.rdy";
    case BCB_JOB_IN: return "job.in";
    case BCB_SCAN_START: return "scan>|";
    case BCB_SCAN_DONE: return "scan<|";
    case BCB_CONN: return "conn";
    case BCB_SVC: return "svc";
    case BCB_NOTIFY: return "notify";
    case BCB_WAKE: return "wake";
    case BCB_WAIT_RAND: return "wrand";
    case BCB_RAND: return "rand";
    case BCB_AUTH_SENT: return "auth>";
    case BCB_AUTH_OK: return "authOK";
    case BCB_CMD_SENT: return "cmd>";
    case BCB_ACK_WAIT: return "ack?";
    case BCB_ACK_GOT: return "ack!";
    case BCB_DONE: return "done";
    case BCB_RET: return "ret";
    case BCT_NOTIFY: return "ntf";
    case BCT_SCAN_CB: return "scanCB";
    case BCT_GATTS_CONN: return "srvConn";
    case BCT_GATTS_DISC: return "srvDisc";
    case BCT_CFG_READ: return "cfgRd";
    case BCT_CFG_WRITE: return "cfgWr";
    case BCT_ADV: return "adv";
    case BCT_GATTS_MTU: return "mtu";
    case BCT_RSSI_GOT: return "rssi<";
    case BCW_REQ: return "http";
    case BCW_ROOT: return "/";
    case BCW_STATUS: return "/status";
    case BCW_LOG: return "/log";
    case BCW_SCAN: return "/scan";
    case BCW_ACTION: return "/action";
    case BCW_CONFIG: return "/config";
    case BCW_OTA: return "/ota";
    case BCW_WIFI_EVT: return "wifiEv";
    case BCW_AP_ON: return "apOn";
    case BCW_AP_OFF: return "apOff";
  }
  return "?";
}

void bcRingPrint() {
  bcrInit();
  uint32_t h = g_bcrHead;
  if (h >= BCR_N) h = 0;
  /* 从最旧的开始，按时间顺序打；两行，每行 8 笔。
     格式：<毫秒> <来源字母><动作>  —— M=主循环 B=蓝牙任务 T=协议栈回调 W=网络 */
  char line[LOG_COLS];
  int pos = 0;
  line[0] = 0;
  int inLine = 0;
  for (int k = 0; k < BCR_N; k++) {
    int i = (int)((h + k) % BCR_N);
    if (g_bcrCode[i] == 0) continue;
    const char* src = "?";
    switch (g_bcrSrc[i]) {
      case BC_SRC_MAIN: src = "M"; break;
      case BC_SRC_BLE: src = "B"; break;
      case BC_SRC_BTC: src = "T"; break;
      case BC_SRC_WEB: src = "W"; break;
    }
    int n = snprintf(line + pos, sizeof(line) - pos, "%s%lu %s%s",
                     pos ? " | " : "BC ", (unsigned long)g_bcrMs[i], src,
                     bcToken((uint8_t)g_bcrCode[i]));
    if (n <= 0) break;
    pos += n;
    inLine++;
    if (inLine == 8 || pos > (int)sizeof(line) - 40) {
      logAdd(line);
      pos = 0;
      line[0] = 0;
      inLine = 0;
    }
  }
  if (pos > 0) logAdd(line);
}

/* ★ v1.32：四个来源各打印「最后一笔」——这行不会被主循环刷掉。 */
void bcSrcPrint() {
  bcrInit();
  if (g_srcMagic != BCR_MAGIC) return;
  char line[LOG_COLS];
  int p = snprintf(line, sizeof(line), "SRC");
  static const char* nm[BCS_N] = {"main", "ble", "btc", "web"};
  for (int i = 0; i < BCS_N; i++) {
    if (!g_srcCode[i]) continue;
    p += snprintf(line + p, sizeof(line) - p, " %s=%s@%lu", nm[i],
                  bcToken((uint8_t)g_srcCode[i]), (unsigned long)g_srcMs[i]);
    if (p > (int)sizeof(line) - 30) break;
  }
  logAdd(line);
}


/* ══════════════════════════════════════════════════════════════════════
   ★ v1.31：栈溢出现场 + 最后一次 GAP 事件
   ─────────────────────────────────────────────────────────────────────
   FreeRTOS 的 vApplicationStackOverflowHook 是 **weak** 符号（libfreertos.a 里
   确实是 W），所以我们自己定义一个就能接管：先把任务名写进 RTC，再复位。
   这样「栈溢出」这一类崩溃下次开机就能直接看到是哪个任务，不用猜。
   ══════════════════════════════════════════════════════════════════════ */
RTC_NOINIT_ATTR static char     g_sofName[20];
RTC_NOINIT_ATTR static uint32_t g_sofFlag;
RTC_NOINIT_ATTR static uint32_t g_gapEvt;

void bcSofName(const char* name) {
  g_sofFlag = 0x534F4631UL;   // 'SOF1'
  int i = 0;
  if (name) {
    for (; i < 19 && name[i]; i++) g_sofName[i] = name[i];
  }
  g_sofName[i] = 0;
}

const char* bcSofGet() {
  if (g_sofFlag != 0x534F4631UL) return "";
  g_sofName[19] = 0;
  return g_sofName;
}

void bcSetGapEvt(uint32_t e) { g_gapEvt = e; }
uint32_t bcGapGet() { return g_gapEvt; }

/* ══════════════════════════════════════════════════════════════════════
   ★ v1.31：分任务栈水位（在回调里自量）
   ─────────────────────────────────────────────────────────────────────
   为什么要这么绕：`xTaskGetHandle("btc_task")` 在实机日志里回 0 —— 拿不到句柄，
   就量不到蓝牙协议栈任务的栈。但 **每条回调里 `uxTaskGetStackHighWaterMark(NULL)`
   量到的就是「调用者自己这条任务」**，不需要名字、不需要句柄。
   于是每类回调进来自报一次，取历史最小值，开机一起打出来。
   只要某一格掉到几百字节以内，下次崩就基本可以锁定是它。
   ══════════════════════════════════════════════════════════════════════ */
#define HWM_SLOTS 8
RTC_NOINIT_ATTR static uint16_t g_hwm[HWM_SLOTS];
RTC_NOINIT_ATTR static uint32_t g_hwmMagic;

static const char* bcHwmName(int i) {
  switch (i) {
    case 0: return "main";
    case 1: return "gap";
    case 2: return "cfgRd";
    case 3: return "ntf";
    case 4: return "scan";
    case 5: return "conn";
    case 6: return "wifi";
    case 7: return "job";
  }
  return "?";
}

void bcHwm(uint8_t slot, uint32_t hwm) {
  if (slot >= HWM_SLOTS) return;
  if (g_hwmMagic != 0x48574D31UL) {          // 'HWM1'
    for (int i = 0; i < HWM_SLOTS; i++) g_hwm[i] = 0xFFFF;
    g_hwmMagic = 0x48574D31UL;
  }
  uint16_t v = (hwm > 0xFFFF) ? 0xFFFF : (uint16_t)hwm;
  if (v < g_hwm[slot]) g_hwm[slot] = v;
}

static uint32_t g_hwmLast[HWM_SLOTS];

void bcHwmAuto(uint8_t slot) {
  if (slot >= HWM_SLOTS) return;
  uint32_t now = millis();
  if (g_hwmLast[slot] && now - g_hwmLast[slot] < 1000) return;
  g_hwmLast[slot] = now;
  bcHwm(slot, uxTaskGetStackHighWaterMark(nullptr));
}

/* ★ v3.00：不节流版本，专给「回调返回前」用。 */
void bcHwmNow(uint8_t slot) {
  if (slot >= HWM_SLOTS) return;
  bcHwm(slot, uxTaskGetStackHighWaterMark(nullptr));
}

String bcHwmLine() {
  if (g_hwmMagic != 0x48574D31UL) return String("HWM -");
  String s = "HWM";
  for (int i = 0; i < HWM_SLOTS; i++) {
    if (g_hwm[i] == 0xFFFF) continue;
    s += " ";
    s += bcHwmName(i);
    s += "=";
    s += String((unsigned)g_hwm[i]);
  }
  return s;
}

/* ══════════════════════════════════════════════════════════════════════
   ★★★ v1.33：卡死检测（不是崩溃检测）
   ─────────────────────────────────────────────────────────────────────
   现象（用户 21:22 日志）：`boot reason=7` = 看门狗复位，但 38 秒里
   **一个任务的面包屑都没留下**。这说明机器不是"崩在某个回调里"，
   而是某个任务堵住不返回，把整机拖到看门狗。
   崩溃有现场可查，卡死什么都没有 —— 所以这里自己造一个现场：
     · 主循环、蓝牙任务各有一个心跳计数（bcLiveTick）
     · 一条高优先级小任务每秒看一次，谁 10 秒没动就记名
     · 记名后 20 秒还没恢复 ⇒ 主动重启（比等看门狗快，而且带原因）
   全部只在 RAM 里累加计数，没有锁、没有分配，主循环里只是一条 ++。
   ══════════════════════════════════════════════════════════════════════ */
static volatile uint32_t g_live[2] = {0, 0};

void bcLiveTick(uint8_t slot) {
  if (slot < 2) g_live[slot] = g_live[slot] + 1;
}

uint32_t bcLiveGet(uint8_t slot) {
  return (slot < 2) ? g_live[slot] : 0;
}

#define HANG_MAGIC 0x484E4731UL   /* 'HNG1' */
RTC_NOINIT_ATTR static uint32_t g_hangMagic;
RTC_NOINIT_ATTR static uint32_t g_hangWho;
RTC_NOINIT_ATTR static uint32_t g_hangA, g_hangB, g_hangC;

void bcHangSet(uint8_t who, uint32_t a, uint32_t b, uint32_t c) {
  g_hangWho = who;
  g_hangA = a;
  g_hangB = b;
  g_hangC = c;
  g_hangMagic = HANG_MAGIC;
}

String bcHangLine() {
  if (g_hangMagic != HANG_MAGIC) return String("HANG=-");
  g_hangMagic = 0;                 // 只报一次：下一次开机不带旧账
  String s = "HANG=";
  s += (g_hangWho == 0) ? "main" : (g_hangWho == 1 ? "job" : "btc");
  s += " a=";
  s += String((unsigned long)g_hangA);
  s += " b=";
  s += String((unsigned long)g_hangB);
  s += " c=";
  s += String((unsigned long)g_hangC);
  return s;
}

/* ★ v1.93：框架 BLE 库的 canary 闸会引用这两个符号（v2.25 引入的诊断钩子）。
   本版不装坏值/堆诊断，给空实现即可 —— 闸本身照常工作，只是不写日志。 */
extern "C" void carkBadVal(uint32_t valptr, uint8_t tag) { (void)valptr; (void)tag; }
extern "C" void carkHeapProbe(uint8_t tag) { (void)tag; }
