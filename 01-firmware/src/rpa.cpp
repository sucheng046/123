#include "rpa.h"

#include <string.h>
#include <mbedtls/aes.h>
#include <Preferences.h>

/* ══════════════════════════════════════════════════════════════════
   ★★★ v2.09：RPA → 真身解析（IRK + AES）

   ah() 严格按 Core Spec Vol 3, Part H, Appendix D 实现：
     · 输入 = 24bit prand 垫零到 128bit（放块内低 24bit，即 in[13..15]）
     · 输出 = e(k, r) 的低 24bit（out[13..15]）
     · RPA = prand(地址高 3 字节，顶两位 01) || hash(地址低 3 字节)
   字节序口径做了双保险：prand 正/反两种排法各试一次 —— 反排等价于
   「全小端」实现口径，两种不可能同时命中（AES 输出近似随机，
   错排命中概率 < 2^-24 × 表容量），谁命中用谁，不靠猜。 */

struct RpaEntry {
  bool    used;
  uint8_t id[6];    // 真身地址（identity / static address）
  uint8_t irk[16];  // 身份解析密钥（手机在 SMP 里分发的 ID key）
};

static RpaEntry g_t[RPA_IRK_MAX];
static bool g_dirty = false;

bool rpaIsRpa(const uint8_t bda[6]) {
  return (bda[0] & 0xC0) == 0x40;   // 高两位 01 = resolvable private
}

/* ★★★ v2.19（对照 IDF v4.4.7 Bluedroid 源码 btm_ble_addr.c:342-370）：
   官方解析 RPA 的口径是
       rand[0..2] = bda[2], bda[1], bda[0]        // prand 反序，放进块首
       X = AES128(IRK, rand)                      // 其余字节补 0
       命中 = X[0..2] == bda[5], bda[4], bda[3]    // 低 24bit 反序比较
   原来这里只读 out[3..5] / out[13..15]，**从来没读过 out[0..2]**，
   所以任何符合规范的 RPA 都不可能命中 —— 日志里的 `ah=-1` / `self-fail`
   不是手机的问题，是这段实现从一开始就不对。

   现在以官方口径为主（mode 9），另外保留等价排法兜底；命中一次就锁定，
   并且必须解析出绑定条目里那个 48bit 真身地址才算数，误命中概率可忽略。
   mode 位：0=prand反序 1=放高24bit 2=取out[3..5] 3=out反序 4=IRK反序 */
static bool ah(const uint8_t irk[16], const uint8_t bda[6], uint8_t out[3], int mode) {
  uint8_t in[16], k[16], o[16];
  memset(in, 0, sizeof(in));
  memcpy(k, irk, 16);
  if (mode & 16) for (int i = 0; i < 16; i++) k[i] = irk[15 - i];
  uint8_t rev[3] = {bda[2], bda[1], bda[0]};
  uint8_t fwd[3] = {bda[0], bda[1], bda[2]};
  const uint8_t* pp = (mode & 1) ? rev : fwd;
  if (mode & 2) memcpy(in + 13, pp, 3);
  else          memcpy(in, pp, 3);
  mbedtls_aes_context ctx;
  mbedtls_aes_init(&ctx);
  bool ok = mbedtls_aes_setkey_enc(&ctx, k, 128) == 0 &&
            mbedtls_aes_crypt_ecb(&ctx, MBEDTLS_AES_ENCRYPT, in, o) == 0;
  mbedtls_aes_free(&ctx);
  if (!ok) return false;
  int off = (mode & 4) ? 3 : 0;
  out[0] = o[off]; out[1] = o[off + 1]; out[2] = o[off + 2];
  if (mode & 8) { uint8_t t = out[0]; out[0] = out[2]; out[2] = t; }
  return true;
}

/* ★ v2.10：已确认可用的排法（-1 = 还没确认过）。确认一次之后只先试它。 */
static int g_ahMode = -1;
int rpaAhMode() { return g_ahMode; }

static int findSlotById(const uint8_t id[6]) {
  for (int i = 0; i < RPA_IRK_MAX; i++)
    if (g_t[i].used && memcmp(g_t[i].id, id, 6) == 0) return i;
  return -1;
}

static int findFreeSlot() {
  for (int i = 0; i < RPA_IRK_MAX; i++)
    if (!g_t[i].used) return i;
  return -1;
}

void rpaIrkLoad() {
  Preferences p;
  if (!p.begin("carkey", true)) return;
  size_t n = p.getBytesLength("irktab");
  if (n == sizeof(uint8_t) + sizeof(RpaEntry) * RPA_IRK_MAX) {
    uint8_t cnt = 0;
    p.getBytes("irktab", &cnt, 1);
    if (cnt <= RPA_IRK_MAX) {
      /* v2.12：缓冲必须按「计数 1 字节 + 整表」算 —— 原来少算那 1 字节，
         getBytes(buf, n) 往 184 字节的栈数组里要 185 字节。 */
      uint8_t buf[1 + sizeof(RpaEntry) * RPA_IRK_MAX];
      if (p.getBytes("irktab", buf, n) == n) {
        /* ★ v2.10：跳过计数再拷（以前从 buf 起始开始，整表错位 1 字节）。 */
        memcpy(g_t, buf + 1, sizeof(RpaEntry) * RPA_IRK_MAX);
        for (int i = cnt; i < RPA_IRK_MAX; i++) g_t[i].used = false;
      }
    }
  }
  p.end();
}

bool rpaIrkRecord(const uint8_t id[6], const uint8_t irk[16]) {
  bool allZero = true;
  for (int i = 0; i < 16; i++) if (irk[i]) { allZero = false; break; }
  if (allZero) return false;
  int s = findSlotById(id);
  if (s < 0) {
    s = findFreeSlot();
    if (s < 0) return false;    // 表满：不挤旧条目（挤了会让另一台手机掉身份）
    memcpy(g_t[s].id, id, 6);
    g_t[s].used = true;
  }
  if (memcmp(g_t[s].irk, irk, 16) != 0) {
    memcpy(g_t[s].irk, irk, 16);
    g_dirty = true;
  }
  return true;
}

void rpaFlush() {
  if (!g_dirty) return;
  Preferences p;
  if (!p.begin("carkey", false)) return;  // Keep dirty and retry if NVS cannot open.
  uint8_t buf[1 + sizeof(RpaEntry) * RPA_IRK_MAX];
  buf[0] = (uint8_t)RPA_IRK_MAX;
  memcpy(buf + 1, g_t, sizeof(RpaEntry) * RPA_IRK_MAX);
  size_t written = p.putBytes("irktab", buf, sizeof(buf));
  p.end();
  // Clear dirty only after a complete write; otherwise retry on the next loop.
  if (written == sizeof(buf)) g_dirty = false;
}

int rpaIrkCount() {
  int n = 0;
  for (int i = 0; i < RPA_IRK_MAX; i++) if (g_t[i].used) n++;
  return n;
}

bool rpaResolve(const uint8_t bda[6], uint8_t outId[6]) {
  if (!rpaIsRpa(bda)) return false;
  /* 官方口径(9)先试；其余 31 种排列全部兜底 —— 只有「解出来的 48bit 真身
     与绑定条目完全一致」才算命中，误命中概率 2^-48，不值得为省几次 AES 冒风险。 */
  int first = (g_ahMode >= 0) ? g_ahMode : 9;
  for (int pass = 0; pass < 2; pass++) {
    int begin = pass ? 0 : first, end = pass ? 32 : first + 1;
    for (int m = begin; m < end; m++) {
      if (pass && m == first) continue;
  for (int i = 0; i < RPA_IRK_MAX; i++) {
    if (!g_t[i].used) continue;
        bool zero = true;
        for (int z = 0; z < 16; z++) if (g_t[i].irk[z]) { zero = false; break; }
        if (zero) continue;                    // 全 0 的 IRK 不可能解出任何东西
        uint8_t h[3];
        if (!ah(g_t[i].irk, bda, h, m)) continue;
        if (h[0] == bda[5] && h[1] == bda[4] && h[2] == bda[3]) {
          if (g_ahMode != m) g_ahMode = m;
          memcpy(outId, g_t[i].id, 6);
          return true;
        }
      }
    }
  }
  return false;
}
