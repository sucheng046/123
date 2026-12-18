#include "fwota.h"
#include "usbcdc.h"
#include "logbuf.h"
#include "logmac.h"

#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_system.h>
#include <mbedtls/md5.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#define OTA_CHUNK   512          // 每块原始字节数（hex 线上 1024 字符 + 前缀）
/* ★ 3.29：流控靠「每擦完一个 4KB 扇区回一条 O:k」。
   擦扇区时 CPU 有 ~55ms 不读 USB，主机若继续灌就整帧丢。
   让主机在这里停住等回执，就不会丢 —— 不用再把波特率降下来。 */
#define OTA_ACK_EVERY 4096

static const esp_partition_t* g_p = nullptr;
static esp_ota_handle_t g_h = 0;
static bool     g_run = false;
static size_t   g_total = 0, g_got = 0;
static uint32_t g_lastReport = 0;
static uint32_t g_lastAck = 0;
static char     g_md5hex[33];
static mbedtls_md5_context g_ctx;

/* 串口直写：不经过 g_resp（那是「一条命令一份响应」的模型，
   OTA 是一问一答几千次的流，走 g_resp 会把主循环别的响应冲掉）。 */
static void out(const char* s) {
  if (!s) return;
  usbcdcWrite(s, strlen(s));
  usbcdcWrite("\r\n", 2);
}

static void outErr(const char* code) {
  char b[48];
  snprintf(b, sizeof(b), "O:err %s", code ? code : "?");
  out(b);
  logf("ota %s", code ? code : "?");
}

static int hexv(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

bool fwOtaBusy() { return g_run; }

static void otaReset() {
  if (g_run) {
    esp_ota_abort(g_h);          // 不提交：下次开机还是老分区
    g_run = false;
  }
  mbedtls_md5_free(&g_ctx);
  g_p = nullptr;
  g_total = g_got = 0;
  g_lastReport = 0;
  g_lastAck = 0;
}

/* O:begin=<size>,<md5> */
static void otaBegin(const char* a) {
  otaReset();
  long sz = atol(a);
  const char* c = strchr(a, ',');
  if (sz <= 0 || !c) { outErr("badsize"); return; }
  const char* m = c + 1;
  if (strlen(m) < 32) { outErr("badsize"); return; }

  const esp_partition_t* p = esp_ota_get_next_update_partition(NULL);
  if (!p) { outErr("noent"); return; }
  if ((size_t)sz > p->size) { outErr("badsize"); return; }

  esp_ota_handle_t h = 0;
  esp_err_t e = esp_ota_begin(p, (size_t)sz, &h);
  if (e != ESP_OK) {
    char b[48];
    snprintf(b, sizeof(b), "O:err begin-%d", (int)e);
    out(b);
    return;
  }
  g_p = p;
  g_h = h;
  g_run = true;
  g_total = (size_t)sz;
  g_got = 0;
  g_lastReport = 0;
  g_lastAck = 0;
  for (int i = 0; i < 32; i++) g_md5hex[i] = m[i];
  g_md5hex[32] = 0;
  mbedtls_md5_init(&g_ctx);
  mbedtls_md5_starts_ret(&g_ctx);

  char b[80];
  snprintf(b, sizeof(b), "O:ready %u %d", (unsigned)g_total, OTA_CHUNK);
  out(b);
  logf("ota begin size=%u part=%s", (unsigned)g_total, p->label);
}

/* O:<offset>:<hex> */
static void otaChunk(const char* a) {
  if (!g_run) { outErr("noent"); return; }
  char* endp = nullptr;
  unsigned long off = strtoul(a, &endp, 10);
  if (!endp || *endp != ':') { outErr("off"); return; }
  if ((size_t)off != g_got) {
    char b[48];
    snprintf(b, sizeof(b), "O:err off-%u", (unsigned)g_got);
    out(b);
    return;
  }
  const char* h = endp + 1;
  size_t hn = strlen(h);
  if (hn & 1) {
    /* 3.26：带上 g_got，主机侧不用再花一帧试探真实位置（921600 无流控时会截行） */
    char b[48];
    snprintf(b, sizeof(b), "O:err hex-%u", (unsigned)g_got);
    out(b);
    logAdd(b);
    return;
  }
  size_t n = hn / 2;
  if (n == 0 || n > OTA_CHUNK) { outErr("hex"); return; }
  if (g_got + n > g_total) { outErr("badsize"); return; }

  uint8_t buf[OTA_CHUNK];
  for (size_t i = 0; i < n; i++) {
    int hi = hexv(h[i * 2]), lo = hexv(h[i * 2 + 1]);
    if (hi < 0 || lo < 0) { outErr("hex"); return; }
    buf[i] = (uint8_t)((hi << 4) | lo);
  }

  esp_err_t e = esp_ota_write(g_h, buf, n);
  if (e != ESP_OK) {
    char b[48];
    snprintf(b, sizeof(b), "O:err write-%d", (int)e);
    out(b);
    otaReset();
    return;
  }
  mbedtls_md5_update_ret(&g_ctx, buf, n);
  g_got += n;

  /* ★ 3.29 流控回执：每满一个 4KB 扇区（含最后一次）回 O:k。
     这条是在 esp_ota_write 返回之后才发的，所以主机收到它时，
     扇区已经擦完、写进去了 —— 主机再发下一批就不会被擦除卡掉。 */
  if (g_got - g_lastAck >= OTA_ACK_EVERY || g_got == g_total) {
    g_lastAck = g_got;
    char b[32];
    snprintf(b, sizeof(b), "O:k %u", (unsigned)g_got);
    out(b);
  }

  /* 进度不要每块都发：512B 一块 = 3000 多条回包，会把日志淹掉。
     3.26 起 16KB 报一次（原来是 64KB），断点位置更准，续传白跑的块更少。 */
  if (g_got - g_lastReport >= 16384 || g_got == g_total) {
    g_lastReport = g_got;
    char b[64];
    snprintf(b, sizeof(b), "O:p %u %u", (unsigned)g_got, (unsigned)g_total);
    out(b);
  }
}

static void otaEnd() {
  if (!g_run) { outErr("noent"); return; }
  if (g_got != g_total) { outErr("badsize"); otaReset(); return; }

  uint8_t dig[16];
  mbedtls_md5_finish_ret(&g_ctx, dig);
  char got[33];
  for (int i = 0; i < 16; i++) snprintf(got + i * 2, 3, "%02x", dig[i]);
  got[32] = 0;

  bool same = true;
  for (int i = 0; i < 32; i++) {
    char a = g_md5hex[i], b = got[i];
    if (a >= 'A' && a <= 'F') a = (char)(a - 'A' + 'a');
    if (b >= 'A' && b <= 'F') b = (char)(b - 'A' + 'a');
    if (a != b) { same = false; break; }
  }
  if (!same) {
    logf("ota md5 bad want=%s got=%s", g_md5hex, got);
    outErr("md5");
    otaReset();
    return;
  }

  esp_err_t e = esp_ota_end(g_h);
  if (e != ESP_OK) {
    char b[48];
    snprintf(b, sizeof(b), "O:err img-%d", (int)e);
    out(b);
    otaReset();
    return;
  }
  e = esp_ota_set_boot_partition(g_p);
  if (e != ESP_OK) {
    char b[48];
    snprintf(b, sizeof(b), "O:err boot-%d", (int)e);
    out(b);
    otaReset();
    return;
  }

  g_run = false;              // 已经提交，abort 不能再来一遍
  mbedtls_md5_free(&g_ctx);
  char b[64];
  snprintf(b, sizeof(b), "O:done %s", got);
  out(b);
  logf("ota ok md5=%s size=%u -> reboot", got, (unsigned)g_total);

  /* 让 App 先把 O:done 和最后几条日志收完，再重启。 */
  delay(1200);
  esp_restart();
}

/* ★ 3.24：不做「App 里擦掉自己再进下载模式」。
   实测路径不通且有代价：S3 的 ROM 引导器在找不到可启动镜像时是**重启循环**，
   不是停在下载模式 —— 一旦擦掉，设备就只能靠按住 BOOT 上电救回来。
   整片线刷改成「App 等设备以 303A:1001 出现（用户按 BOOT 上电）再写」，
   设备侧不需要任何命令，也不会把自己写死。这里保留 F: 前缀回一个明确错误。 */
static void romPrepare() {
  outErr("boot-pin");
}

bool fwOtaLine(const char* line) {
  if (!line) return false;
  if (line[0] == 'F' && line[1] == ':') {
    const char* a = line + 2;
    while (*a == ':') a++;
    if (strncmp(a, "rom", 3) == 0) { romPrepare(); return true; }
    outErr("cmd");
    return true;
  }
  if (line[0] != 'O' || line[1] != ':') return false;

  const char* a = line + 2;
  if (strncmp(a, "begin=", 6) == 0) { otaBegin(a + 6); return true; }
  if (strcmp(a, "end") == 0)        { otaEnd();        return true; }
  if (strcmp(a, "abort") == 0)      { otaReset(); out("O:abort"); return true; }
  if (a[0] >= '0' && a[0] <= '9')   { otaChunk(a);     return true; }
  outErr("cmd");
  return true;
}
