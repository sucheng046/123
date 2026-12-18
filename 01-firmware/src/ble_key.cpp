#include "ble_key.h"
#include "logmac.h"
#include "cfg.h"
#include "byd_frame.h"
#include "crypto_util.h"
#include "logbuf.h"
#include "hid_phone.h"
#include "rssi.h"
#include "rssitrace.h"
#include "legacy_crypto.h"
#include "away.h"
#include "tmstage.h"
#include "prox.h"

#include <BLEDevice.h>
#include <BLEClient.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLERemoteService.h>
#include <BLERemoteCharacteristic.h>

/* ★ v2.10（2026-12-06 22:00 日志）：表容量 20 → 40。
   那份日志里 8 次扫描**全部** found=20 —— 正好卡在旧上限，说明表在几百毫秒内
   就被周围的手机/耳机填满，车机广播来得晚就再也进不来，之后一律「no target」。
   容量翻倍只是让「车排得进去」概率变大；真正的保险是下面的「真身槽」：
   命中本车的广播无论表满不满都单独记一份。 */
#define MAX_FOUND 40

/* ★ 2026-11-30：队列里带上任务 id。
   原来只排队一个 uint8_t cmd，完成时 `g_lastId = g_jobSeq` 取的是**全局当前值**——
   队列里若有两笔任务（例如 App 的锁车链 + 网页测试按钮插队），先跑完那笔记下的
   id 会变成后一笔的 id，调用方按 id 等结果就永远等不到。现在 id 随任务入队。 */
struct BleJob {
  uint8_t cmd;
  uint32_t id;
  /* ★ 3.33：入队时刻。用于把「提交 → 真正开始跑」的排队时长单独打出来 ——
     上次锁车 35 秒，判定只占 5 秒，剩下 30 秒到底是排队等射频还是建链慢，
     以前日志里分不出来。 */
  uint32_t atMs;
};

static QueueHandle_t g_q = nullptr;
static volatile bool g_busy = false;
/* ★ 3.07：优先窗（定义在下方，扫描三处分都用它选窗口）。 */
static bool carPrioActive();
static uint16_t scanWin();
/* WiFi 升级挂起：升级期间车机链路整条停掉（断开 + 不再扫描/连接），
   把射频全部让给手机那条 BLE 链路。 */
static volatile bool g_suspend = false;
static uint32_t g_jobSeq = 0;
static uint32_t g_lastId = 0;
static uint8_t g_lastCmd = 0;
static uint8_t g_lastRes = 0;
static uint32_t g_lastMs = 0;

// 最近一条控车回执（0x24）。res=0xFF 表示还没收到过。
// 只给「锁车复核」用：有 result=1 就说明车机确实执行了这一帧。
static volatile uint8_t g_ackRes = 0xFF;
static volatile uint8_t g_ackCmd = 0;
// ★ v1.26：回执帧里的**指令回显**（payload[1]）。g_ackCmd 是我们自己填的，
//   回显才是车机说「我回的是哪条」。两者不一致就是串了帧（见 drainAcks 的坑）。
static volatile uint8_t g_ackEcho = 0;
static volatile uint32_t g_ackMs = 0;
/* ★ v2.42（用户 12-08 00:17 日志）：锁车回执必须单独锁存。
   0x24 回执槽只有一个，链里 0x07 的 res=1 会被后面的 0x09/0x0C 回执覆盖掉，
   planTick 链跑完再去看「最后一条回执」时已经是关窗那条，判成「没锁车回执」，
   白等 3 秒再补发一次锁车。这里在回执到达时就记下「锁车帧 + res=1」的时刻，
   之后无论再来多少条别的回执都冲不掉它。 */
static volatile uint32_t g_lockAckMs = 0;
static String g_gattDump;      // 只给 blejob 自己用的暂存，对外一律走 g_pubGatt
static String g_lastAddr;

/* ════ v1.38：跨任务只发「定长快照」，不发 String ════════════════════
   用户 2026-12-01：「我怀疑是我们的代码逻辑上面有冲突，导致他运行的时候可能会卡死」——
   猜对了。这几个字段是 blejob 任务在写、主循环/网页在读：
       g_detail / g_lastAddr / g_rxHex / g_rxNote / g_gattDump
   String 不是线程安全的。读方拿到 buffer 指针之后，写方只要一次 realloc
   （连车机时这几个字段全在重写），读方 memcpy 的来源就成了已释放的块 ——
   堆被踩坏，真正的 panic 往往要等到下一次 malloc/free 才爆出来，
   现场就成了「莫名其妙、偶发、但一连车机就容易犯」。
   现在：写方只写定长 buffer，读方在同一把自旋锁下拷走，谁也不碰谁。 */
/* ★ v1.42：这把锁从「关中断」改成互斥量。
   原来 pubSet 在 taskENTER_CRITICAL 里做最多 768 字节的 strncpy ——
   关中断期间蓝牙/WiFi 的收发都会被压住，g_gattDump 一次要连调好几回，
   是「偶发丢包、偶尔读不到回执」的一个来源。这些调用全在任务上下文
   （btc_task / blejob / 主循环 / 网页），用互斥量足够，也不怕关中断太久。 */
static SemaphoreHandle_t g_pubMux = nullptr;
static char g_pubAddr[20]   = "";
static char g_pubDetail[64] = "";
static char g_pubRx[128]    = "";
static char g_pubGatt[768]  = "";
/* ★ v2.73（用户 2026-12-10「他们都是有名称的，你为什么不把名称写出来」）：
   车的 BLE 用随机静态地址（每次轮换），界面只报后四位的话，用户永远认不出
   哪个是车上蓝牙。这里存一份目标的广播名给 App 显示；取不到就留空，
   App 侧回落到「车上蓝牙 + 后四位」，绝不拿别的设备名顶上。 */
static char g_pubCarName[28] = "";

static void pubSet(char* dst, size_t cap, const char* src) {
  if (!src) src = "";
  if (g_pubMux) xSemaphoreTake(g_pubMux, portMAX_DELAY);
  strncpy(dst, src, cap - 1);
  dst[cap - 1] = 0;
  if (g_pubMux) xSemaphoreGive(g_pubMux);
}

static void pubGet(char* dst, size_t cap, const char* src) {
  if (!dst || !cap) return;
  if (g_pubMux) xSemaphoreTake(g_pubMux, portMAX_DELAY);
  strncpy(dst, src, cap - 1);
  dst[cap - 1] = 0;
  if (g_pubMux) xSemaphoreGive(g_pubMux);
}

/* g_lastAddr 只有 blejob 能写；对外一律用 g_pubAddr 这份快照 */
static void lastAddrSet(const String& v) {
  g_lastAddr = v;
  pubSet(g_pubAddr, sizeof(g_pubAddr), v.c_str());
}

// 接收字节流（notify 分片/粘包统一在这里重组）
static uint8_t g_stream[512];
static size_t g_streamLen = 0;
static SemaphoreHandle_t g_streamMux = nullptr;

/* ★ v1.35：扫描回调里不许出现 String。
   回调跑在 btc_task（栈 3072，实测只剩 316 字节），而扫描时广播包 10~20ms 一个：
   `String a(ab)` + `String(dev.getName())` + `indexOf` 每包一次，栈和堆一起抖，
   日志 22:55 那次就是 TscanCB 连打 8 条后 panic（boot reason=4, stage=10）。
   改成定长 char，比较用 strcmp，拷贝用 strncpy —— 零分配。 */
static char g_foundAddr[MAX_FOUND][18];
static int g_foundRssi[MAX_FOUND];
static char g_foundName[MAX_FOUND][24];
static uint8_t g_foundType[MAX_FOUND];
static bool g_foundByd[MAX_FOUND];   // 广播里带车机 service UUID 或名字带 BYD
/* ★ v2.09：厂商数据真身（搬主线 3.15.67）。BLE5 车机广播**地址**是随机会变的，
   但它把自己 6 字节真身写进厂商数据：AD 0xFF 记录 = companyId(2B,小端) + 身份(4B)，
   拼回 6 字节 = 真身 MAC，也就是云端 bluetoothMacAddress 配下来的那个值。
   广播地址变多少次都认得出本车（主线 BleScanService 「认出本车（真身匹配）」同款）。 */
static char g_foundId[MAX_FOUND][18];
static volatile bool g_foundIdHit = false;   // 真身 == cfg.carMac 命中（本轮扫描）
static int g_foundCount = 0;

/* ★★★ v2.10：**本车专用槽**（不受 MAX_FOUND 上限影响）。
   22:00 日志的病：扫描表被 20 台陌生设备填满（8 次扫描 found 恒等于 20），
   车机广播来得晚一格都进不去 → 解锁/锁车全部 res=2 no-target。
   这里在「表满就 return」之前先判本车：地址等于 cfg.carMac，或厂商数据真身
   等于 cfg.carMac，命中就记进这组变量，与表是否满彻底解耦。
   顺带解决另一个隐患：以前真身命中后连接用的是 want（真身地址），
   而真身不是广播地址，连过去必然失败 —— 现在把**广播活地址**一起记下来。 */
static char g_wantAddr[18] = {0};
static uint8_t g_wantType = 0;
static int g_wantRssi = 0;
static volatile bool g_wantSeen = false;
static uint32_t g_wantSeenMs = 0;   // ★ v3.10：真身/地址命中时刻，给 hid_phone 认车机入链用
/* 诊断计数：这一轮扫描到底看到了什么（下一份日志直接能判「车没广播」还是「过滤错」） */
static int g_scanMfrN = 0;      // 带厂商数据(0xFF)的广播条数
static int g_scanBydN = 0;      // 带 BYD service UUID / 名字带 BYD 的条数

// 车机(BYD BLE3)广播的 service UUID —— 比名字可靠，名字谁都能叫 "BYD BLE3"
static const char* BYD_SVC = "42594420-4155-544F-E0A9-E50E24DCCA9E";

/* ★ v3.10（豆包线，2026-12-12）：把「扫描认出的本车广播活地址」借给 hid_phone。
   车机用随机会轮换的 RPA 主动连进来时，bda 既不等于 cfg 里的真身、也不等于
   上一次我们连出去的地址 —— isCarBda 认不出 → 被当陌生手机：加密门全关
   （App 读不到）、宽限一到就踢（车机反复断连重连）、链路沿抖动又触发
   反复解锁。扫描侧靠厂商数据真身早就认出它了，这里把活地址快照借出去，
   60 秒内有效；定长 buffer、无堆分配，回调里也能用。 */
void bleCarLiveAddrInto(char* dst, size_t cap) {
  if (!dst || !cap) return;
  dst[0] = 0;
  if (!g_wantSeen || !g_wantSeenMs) return;
  if ((uint32_t)(millis() - g_wantSeenMs) > 60000UL) return;
  strncpy(dst, g_wantAddr, cap - 1);
  dst[cap - 1] = 0;
}

// 最近一次任务的失败细节（给页面显示，别让用户只能看到"连接失败"三个字）
static String g_detail;

static volatile uint32_t g_rxDropCnt = 0;   // v1.37：回调抢不到锁丢掉的帧数（给诊断页看）

static void onNotify(BLERemoteCharacteristic* ch, uint8_t* data, size_t len, bool isNotify) {
  bcMark(BC_SRC_BTC, BCT_NOTIFY);
  bcHwmAuto(3);
  if (!data || len == 0 || !g_streamMux) return;
  /* ★★★ v1.37：**回调里永远不许阻塞**。
     这个回调跑在 btc_task（协议栈任务，栈 3072、实测只剩 300 多字节）。
     以前这里用 portMAX_DELAY 抢 g_streamMux，而持锁方（blejob 的 extractFrame）
     在锁内调用 rxNote()，那里 `g_rxHex = b` 要走堆分配 ——
     于是形成反向等待：
         btc_task  持堆锁做 String，等 g_streamMux
         blejob    持 g_streamMux，等堆锁
     两边互锁，整机卡死（boot reason=7，任务看门狗 40s 到点）。
     这正是「偶发卡死」的来源：只有车机刚好 5Hz 推帧、App 又恰好在读状态时才会撞上。
     现在：抢不到锁就丢掉这一帧（5Hz 的 0x23 丢一帧毫无影响），绝不在链路层等待。 */
  /* v1.42：给 2ms 而不是直接丢。持锁方现在只做 crc8 + memcpy（格式化早已移出
     临界区），2ms 足够，也不会形成互锁。0x24 回执丢一帧的代价是「误判无回执
     → 重发一次」，能不错过就别错过。 */
  if (xSemaphoreTake(g_streamMux, pdMS_TO_TICKS(2)) != pdTRUE) {
    g_rxDropCnt++;
    return;
  }
  if (g_streamLen + len > sizeof(g_stream)) {
    size_t drop = g_streamLen + len - sizeof(g_stream);
    if (drop >= g_streamLen) {
      g_streamLen = 0;
    } else {
      memmove(g_stream, g_stream + drop, g_streamLen - drop);
      g_streamLen -= drop;
    }
  }
  memcpy(g_stream + g_streamLen, data, len);
  g_streamLen += len;
  xSemaphoreGive(g_streamMux);
}

static void clearRx() {
  if (!g_streamMux) return;
  xSemaphoreTake(g_streamMux, portMAX_DELAY);
  g_streamLen = 0;
  xSemaphoreGive(g_streamMux);
}

// 最近一次收到车机帧的原始 20 字节（给页面做证据：到底有没有回帧、CRC 是哪种口径）
static String g_rxHex;
static String g_rxNote;
static uint32_t g_rxMs = 0;

static void rxNote(const char* note, const uint8_t* f) {
  // 车机在未认证时也会 5Hz 推 0x23/0x26 状态帧，这里限流，别把堆打碎
  uint32_t now = millis();
  if (g_rxMs && now - g_rxMs < 500 && g_rxNote == note) return;
  g_rxMs = now;
  g_rxNote = note;
  char b[64];
  snprintf(b, sizeof(b), "%02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X",
           f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8], f[9],
           f[10], f[11], f[12], f[13], f[14], f[15], f[16], f[17], f[18], f[19]);
  g_rxHex = b;
  /* v1.38：同一份内容再发一份定长快照给网页读，别让它去碰 g_rxHex 这个 String */
  char combo[128];
  snprintf(combo, sizeof(combo), "%s %s", note, b);
  pubSet(g_pubRx, sizeof(g_pubRx), combo);
}

// 从字节流中提取一个合法 20 字节帧，输出 16 字节 payload（frame[2..17]）
static bool extractFrame(uint8_t payload[16]) {
  bool found = false;
  size_t consumed = 0;

  /* ★ v1.37：证据帧先拷到栈上，出了临界区再格式化。
     rxNote() 里有一句 `g_rxHex = b`（String 赋值 → 堆分配），
     在持 g_streamMux 时做堆操作就是上面那条互锁的另一半。 */
  uint8_t noteRaw[20];
  uint8_t noteKind = 0;        // 1=crc17 2=crc16 3=bad-crc 0=无

  xSemaphoreTake(g_streamMux, portMAX_DELAY);
  size_t i = 0;
  while (i + 20 <= g_streamLen) {
    // ★ 收帧头是 A5 5A / B5 5B（车端→手机方向），不是发出方向的 5A A5。
    //   写成 5A A5 会把车机每一帧都当噪声丢掉，表现就是"连上了但一直握手失败"。
    uint16_t h = (uint16_t)((g_stream[i] << 8) | g_stream[i + 1]);
    bool headerOk = (h == 0xA55A || h == 0xB55B || h == 0x5AA5 || h == 0x5BB5);
    bool tailOk = (g_stream[i + 18] == 0xF5 && g_stream[i + 19] == 0xFA);
    if (headerOk && tailOk) {
      // ★ 车机帧 CRC 覆盖 [0..16] 共 17 字节（真车采集实证）。
      //   只按 16 字节算会把车机每一帧都判成坏帧 —— 表现就是"车明明回了，却报 no-rand"。
      uint8_t want17 = crc8(g_stream + i, 17);
      uint8_t want16 = crc8(g_stream + i, 16);
      if (want17 == g_stream[i + 17] || want16 == g_stream[i + 17]) {
        memcpy(payload, g_stream + i + 2, 16);
        memcpy(noteRaw, g_stream + i, 20);
        noteKind = (want17 == g_stream[i + 17]) ? 1 : 2;
        found = true;
        consumed = i + 20;
        break;
      }
      // 头尾都对但 CRC 不符：留证据，别当成没收到
      if (!noteKind) { memcpy(noteRaw, g_stream + i, 20); noteKind = 3; }
    }
    i++;
  }
  if (found) {
    if (consumed < g_streamLen)
      memmove(g_stream, g_stream + consumed, g_streamLen - consumed);
    g_streamLen -= consumed;
  } else if (g_streamLen > 40) {
    size_t keep = 19;
    memmove(g_stream, g_stream + g_streamLen - keep, keep);
    g_streamLen = keep;
  }
  xSemaphoreGive(g_streamMux);

  if (noteKind) {
    rxNote(noteKind == 1 ? "crc17" : (noteKind == 2 ? "crc16" : "bad-crc"), noteRaw);
  }
  return found;
}

static bool waitFrame(uint8_t payload[16], uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (extractFrame(payload)) return true;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return false;
}

/* ★★★ v1.30：扫描回调瘦身（第二个崩溃嫌疑点）
   这个 onResult 跑在**蓝牙协议栈任务**里，栈只有 3072 字节，而且开着
   wantDuplicates 时每秒会被调上百次。原来每次进来都要：
     · dev.getAddress().toString()  —— new 一个 std::string
     · BLEUUID(BYD_SVC)             —— 现场解析 36 字符 UUID，栈上开销不小
   两下一叠加，扫描期间偶发栈溢出 → PANIC（就是那次「死在 scan 阶段」）。
   现在改成：地址用固定缓冲区直接格式化，UUID 只解析一次留成静态对象。 */
static BLEUUID* bydSvcUuid() {
  static BLEUUID u(BYD_SVC);   // 整个运行期只构造一次
  return &u;
}

/* ★ v2.09：从原始广播 payload 里剥厂商数据真身。
   只走定长 char 缓冲，零分配 —— 本回调跑在 btc_task（栈 3072），v1.30 的教训。 */
static void mfrIdentity(BLEAdvertisedDevice& dev, char out[18]) {
  out[0] = 0;
  uint8_t* pp = dev.getPayload();
  size_t pl = dev.getPayloadLength();
  if (!pp || pl < 8) return;
  for (size_t o = 0; o + 1 < pl; ) {
    uint8_t l = pp[o];
    if (l == 0 || o + 1 + l > pl) break;          // AD 结构长度异常，停
    if (pp[o + 1] == 0xFF && l == 7) {            // companyId(2B) + 身份(4B)
      static const char HX[] = "0123456789ABCDEF";
      int p = 0;
      for (int i = 0; i < 6; i++) {
        uint8_t v = pp[o + 2 + i];
        out[p++] = HX[v >> 4]; out[p++] = HX[v & 0x0F];
        if (i != 5) out[p++] = ':';
      }
      out[p] = 0;
      return;
    }
    o += 1 + (size_t)l;
  }
}

/* 真身 == 配置的车机 MAC（不区分大小写，都是 XX:XX:… 格式） */
static bool idIsWant(const char* id) {
  if (id[0] == 0) return false;
  char w[18];
  strncpy(w, g_cfg.carMac, sizeof(w) - 1);
  w[sizeof(w) - 1] = 0;
  return strcasecmp(id, w) == 0;
}

/* ★ v2.10：广播地址本身 == 配置的车机 MAC（BLE3 静态地址的车走这条） */
static bool addrIsWant(const char* ab) {
  char w[18];
  strncpy(w, g_cfg.carMac, sizeof(w) - 1);
  w[sizeof(w) - 1] = 0;
  if (w[0] == 0) return false;
  return strcasecmp(ab, w) == 0;
}

/* ★ v3.00：从广播包里直接取名字（AD type 0x09 完整名 / 0x08 短名）。
   原来用 dev.getName()，按值返回 std::string —— 这条回调在 btc_task，
   每个新设备都要 malloc 一次再 free。这里只写定长缓冲，零分配。 */
static void advName(BLEAdvertisedDevice& dev, char* out, size_t cap) {
  out[0] = 0;
  uint8_t* pp = dev.getPayload();
  size_t pl = dev.getPayloadLength();
  if (!pp || cap < 2) return;
  for (size_t o = 0; o + 1 < pl; ) {
    uint8_t l = pp[o];
    if (l == 0 || o + 1 + l > pl) break;
    uint8_t t = pp[o + 1];
    if (t == 0x09 || t == 0x08) {
      size_t n = (size_t)l - 1;
      if (n > cap - 1) n = cap - 1;
      memcpy(out, pp + o + 2, n);
      out[n] = 0;
      return;
    }
    o += 1 + (size_t)l;
  }
}

class ScanCb : public BLEAdvertisedDeviceCallbacks {
public:
  /* ★ v3.00：库侧改成按引用回调（原来按值传，每条广播在 3KB 栈上深拷一份
     BLEAdvertisedDevice：payload/name 两个 std::string + UUID 向量 + 服务数据表，
     10~20ms 一条的堆抖动就是这里来的）。 */
  void onResult(BLEAdvertisedDevice& dev) {
    bcMark(BC_SRC_BTC, BCT_SCAN_CB);
    bcHwmAuto(4);
    /* v1.38：这里每 10~20ms 就跑一次（一条任务只剩 300 多字节栈），
       原来用的 snprintf 光 newlib 自己就要吃掉一百多字节栈 —— 换成查表拼串，
       一个临时对象都不产生。同时把「是不是车机」的判断挪到确认是新设备之后，
       重复包（占 90% 以上）不再走 UUID 比较。 */
    char ab[18];
    uint8_t nb[6];
    memcpy(nb, dev.getAddress().getNative(), 6);
    {
      static const char HX[] = "0123456789ABCDEF";
      int p = 0;
      for (int i = 0; i < 6; i++) {
        ab[p++] = HX[nb[i] >> 4];
        ab[p++] = HX[nb[i] & 0x0F];
        if (i != 5) ab[p++] = ':';
      }
      ab[p] = 0;
    }
    /* ★ v2.09：真身解析放最前面（重复包也要跟，身份可能只在 scanRsp 里出现） */
    char ib[18];
    mfrIdentity(dev, ib);
    /* ★★★ v2.10：**先认本车，再看表满没满**。
       表满时以前直接 return，本车广播恰好晚到就被永久漏掉（22:00 日志 8 次扫描全 20）。
       本车专用槽与表容量无关：地址命中或真身命中都记下来，
       后面连接用的是这里记的「广播活地址」，不是真身地址。 */
    bool wantById = idIsWant(ib);
    if (wantById || addrIsWant(ab)) {
      strncpy(g_wantAddr, ab, sizeof(g_wantAddr) - 1);
      g_wantAddr[sizeof(g_wantAddr) - 1] = 0;
      g_wantType = (uint8_t)dev.getAddressType();
      g_wantRssi = dev.getRSSI();
      g_wantSeen = true;
      g_wantSeenMs = millis();
      if (wantById) g_foundIdHit = true;
    }
    if (g_foundCount >= MAX_FOUND) return;
    for (int i = 0; i < g_foundCount; i++)
      if (strcmp(g_foundAddr[i], ab) == 0) {
        g_foundRssi[i] = dev.getRSSI();
        g_foundType[i] = (uint8_t)dev.getAddressType();
        if (!g_foundByd[i] && dev.haveServiceUUID() &&
            dev.isAdvertisingService(*bydSvcUuid()))
          g_foundByd[i] = true;
        if (g_foundId[i][0] == 0 && ib[0]) {
          /* v2.12：strncpy 只拷 17 个字符，终止符要自己补 ——
             漏了就是一条没结尾的字符串，后面 strcasecmp 会读到数组外面。 */
          strncpy(g_foundId[i], ib, sizeof(g_foundId[0]) - 1);
          g_foundId[i][sizeof(g_foundId[0]) - 1] = 0;
        }
        if (wantById) { g_foundByd[i] = true; }
        bcHwmNow(4);              // v3.00：重复包这条路也测（它占 90% 以上）
        return;
      }
    bool byd = dev.haveServiceUUID() && dev.isAdvertisingService(*bydSvcUuid());
    strncpy(g_foundAddr[g_foundCount], ab, sizeof(g_foundAddr[0]) - 1);
    g_foundAddr[g_foundCount][sizeof(g_foundAddr[0]) - 1] = 0;
    g_foundRssi[g_foundCount] = dev.getRSSI();
    /* ★★★ v3.00：dev.getName() 是按值返回的 std::string（一次 malloc），
       换成就地从广播包解析进固定缓冲。 */
    advName(dev, g_foundName[g_foundCount], sizeof(g_foundName[0]));
    // ★ 地址类型必须原样记住：车机的 BLE3 用随机静态地址（首字节高两位 = 11），
    //   拿 PUBLIC 去连永远连不上（能扫到、连不上就是这个原因）。
    g_foundType[g_foundCount] = (uint8_t)dev.getAddressType();
    if (ib[0]) {
      strncpy(g_foundId[g_foundCount], ib, sizeof(g_foundId[0]) - 1);
      g_foundId[g_foundCount][sizeof(g_foundId[0]) - 1] = 0;
      g_scanMfrN++;                  // v2.10 诊断：这一轮见到几条带厂商数据的广播
    } else {
      g_foundId[g_foundCount][0] = 0;
    }
    if (wantById) byd = true;        // 真身命中 ⇒ 本车
    g_foundByd[g_foundCount] = byd || (strstr(g_foundName[g_foundCount], "BYD") != nullptr);
    if (g_foundByd[g_foundCount]) g_scanBydN++;
    g_foundCount++;
    bcHwmNow(4);                  // v3.00：返回前测最深点
  }
};

static ScanCb g_scanCb;

static bool uuidFromStr(const char* s, BLEUUID& out) {
  if (!s || !*s) return false;
  String t(s);
  t.trim();
  t.toUpperCase();
  if (t.length() == 4) {
    uint16_t v = (uint16_t)strtol(t.c_str(), nullptr, 16);
    out = BLEUUID(v);
    return true;
  }
  if (t.length() == 36) {
    out = BLEUUID(t.c_str());
    return true;
  }
  return false;
}

static String upper(String s) {
  s.toUpperCase();
  return s;
}

/* ═══════════════════════════════════════════════════════════════════════
   ★★★ v1.38 —— 「一连车机就重启」的真正原因，就在这里。

   用户 2026-12-01：「为什么会在连接车辆的时候出现这种问题」「我怀疑是代码逻辑上有冲突」。

   原来的写法是三步走完立刻删对象：

       cli->disconnect();          // 只是**发起**关闭，立即返回
       esp_ble_gap_disconnect();   // 又发一次，同样立即返回
       delete cli;                 // ← 对象在这里就没了

   而 Arduino BLE 内部有一张 peerDevices 表（conn_id → BLEClient*），
   这张表里的指针**只有**在 btc_task 收到 ESP_GATTC_DISCONNECT_EVT 时才会被摘掉
   （BLEClient.cpp 的 gattClientEventHandler，removePeerDevice 就在那个分支里）。
   所以 delete 之后留下的是一条**悬空指针**，而它会在下一次任意 GATTC 事件时被遍历：

       BLEDevice::gattClientEventHandler
         → for (auto& p : getPeerDevices(true))
             → ((BLEClient*)p.peer_device)->getGattcIf()      ← 对已释放内存取字段

   新连一台车机要发 REG → OPEN → MTU → SEARCH → 订阅 → NOTIFY，事件一个接一个；
   中间只要有一次堆分配把这 200 多字节复用掉，读出来的 gattc_if 就是垃圾，
   一旦等于 0xFF（ESP_GATT_IF_NONE）就会被当成「自己的客户端」继续走进去，
   往 m_isConnected 写、给野信号量 give ⇒ 当场 panic（boot reason=4）。

   两个后果完全对得上现场：
     · 只在「连车机」的时候犯 —— 因为只有 GATTC 事件会遍历这张表；
     · 偶发但很常见 —— 取决于那块内存有没有被 String 及时复用；
     · 越用越勤 —— 见下面 keepDrop 的说明，收不干净的连接会累积成多条悬空项。

   修法：挂 onDisconnect 回调，等事件真的回来再删；等不到就**宁可漏一个客户端**，
   也绝不留下悬空指针。 */
static BLEClient* volatile g_discWho = nullptr;

class DiscWatch : public BLEClientCallbacks {
public:
  void onConnect(BLEClient*) override {}
  void onDisconnect(BLEClient* c) override { g_discWho = c; }
};
static DiscWatch g_discWatch;

/* ★★★ v2.81（12-11 00:04「自己故障重启」）
   ─────────────────────────────────────────────────────────────────────
   现场：`PANIC pc=40376FE3 task=BTC_TASK why=LoadProhibited`，反查落点
   `pthread_mutex_unlock` 里 `l32i a2,a3,4`，而 a3（互斥量里的队列句柄）
   已经被写成 0x18 —— 典型的「对象已经 free、堆头覆盖了第一个字段」。
   出事前 0.87 秒正好是 `TsrvDisc×3 → TsrvConn → Bjob.in`（三条链路一起掉、
   一条回连、作业线开始跑）；12-09 19:02 那次形状完全一样，pc 落在隔壁
   `pthread_mutex_lock_internal`。
   链条就是：作业线把 BLEClient 释放掉，蓝牙任务手上那份「peer 表快照」
   还留着这个指针，下一个客户端事件投过去 → `Semaphore::give()` 对已释放
   对象里的野句柄解锁 → panic。

   两处一起改（库那侧已改成按 key 回查活表 + 分发计数，见 BLEDevice.cpp）：
   这里在 free 之前等分发计数归零。最多等 1 秒，超时照样删 —— 宁可冒一次
   极小的窗口，也不能把作业线程卡在这里。 */
/* ★★★ v2.82（选 B：把客户端的销毁整个搬进蓝牙任务）
   ─────────────────────────────────────────────────────────────────────
   12-06 到 12-11 一共 8 次 PANIC，pc 只有三个落点（40056F0D/40056F90 写、
   40376FAD/40376FE3 读），task 全部是 BTC_TASK。根子是同一个：
   `m_connectedClientsMap` 里存的是裸指针，而它的**遍历**在蓝牙任务、
   **delete** 在作业线程 —— 两个线程对同一个对象没有任何所有权约定。

   v1.38~v2.81 的所有修法都是在「删之前等一会儿」（800ms/1500ms/40ms/1s），
   只能缩小窗口，消不掉窗口：车机链路挂死时压根等不到断开事件，代码里那条
   `close: no DISC evt, leak client` 就是承认等不到。

   现在彻底反过来：**作业线程永远不 delete**，只调用
   `BLEDevice::retireClientDeferred(cli)` 投进退休队列；
   真正的 delete 只在 `BLEDevice::drainRetireQueue()` 里发生，而它只在
   GATTC / GATTS / GAP 回调的开头被调用 —— 那是蓝牙任务自己，和事件分发
   严格串行；并且只删「已经不在 peer 表里」的对象，还在表里就留到下一次。

   于是「已释放对象的指针留在表里」这个状态在物理上不可能出现，
   不再是概率问题。 */
static void retireClient(BLEClient* cli) {
  if (!cli) return;
  BLEDevice::retireClientDeferred(cli);
}

static void closeClient(BLEClient* cli) {
  if (!cli) return;

  /* 已经处于「未注册」状态：库内部在注册失败 / open 失败 / 断开事件里
     都自己 removePeerDevice 过了，这时对象不在表里，直接删是安全的。 */
  if (cli->getGattcIf() == ESP_GATT_IF_NONE) {
    retireClient(cli);
    return;
  }
  /* ★ 3.54（用户「所有的连接断开事件各断各的，不要影响到其他的手机端」）：
     链路已经不在（对端先断 / 建链没成）—— 断开事件早已走过，直接退休，
     不用再发断开命令、也不用空等。 */
  if (!cli->isConnected()) {
    retireClient(cli);
    return;
  }

  // ★ 按对端地址断，而不是只靠 conn_id：conn_id 在 client / server 两侧
  //   共用一套编号，回收车机链路时曾把手机的 HID 链路一起带走（20 秒整断一次）。
  BLEAddress a = cli->getPeerAddress();
  esp_bd_addr_t bda;
  memcpy(bda, a.getNative(), 6);

  g_discWho = nullptr;
  cli->setClientCallbacks(&g_discWatch);   // 静态对象，库不会删它

  /* ★★★ 3.54（断链隔离）：这里**不再调 cli->disconnect()**。
     BLEClient::disconnect() 走 esp_ble_gattc_close → btc_transfer_context 只带
     conn_id、不校验 gattc_if → BTA_GATTC_Close 按 conn_id 全局关；conn_id 回收后
     立刻被新链路复用，关车机这一刀会落到同时连着的那几条手机链路（GATTS 配置通道 /
     PAUSE 等）上 —— 日志里车机与手机同一毫秒 gone（r=0x16）。
     现在只调 esp_ble_gap_disconnect(bda)：按对端地址断 ACL，天然只断这一条，
     手机链路各断各的。断开事件照旧经 BLEClient 回调回来（g_discWho）。 */
  esp_err_t der = esp_ble_gap_disconnect(bda);
  char sb[20];
  snprintf(sb, sizeof(sb), "%02X:%02X:%02X:%02X:%02X:%02X",
           bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
  logf("gap disc %s er=%d", sb, (int)der);

  uint32_t t0 = millis();
  while (g_discWho != cli && millis() - t0 < 1500) vTaskDelay(pdMS_TO_TICKS(20));

  if (g_discWho != cli) {
    /* 1.5 秒都没等到断开事件（链路被对端挂死、射频被车机独占是常态）。
       ★ v2.82：以前这里是 return 漏掉对象（泄漏），或者超时照样 delete（悬空指针）。
       现在投递退休：它还在 peer 表里就一直留着，等这条链路真被摘掉的那次
       回调再由蓝牙任务回收。漏几百字节，比整机重启便宜。 */
    logf("close: no DISC evt, defer retire");
    retireClient(cli);
    return;
  }

  /* 事件已回来：BLEDevice 在调 onDisconnect **之前**就 removePeerDevice 过了，
     此时对象已经不在 peerDevices 表里。再等 40ms 让事件处理函数整条退栈，
     之后删就干净了（不在回调里 delete 自己，避免外层循环还拿着这份指针）。 */
  vTaskDelay(pdMS_TO_TICKS(40));
  retireClient(cli);
}

/* ★ 3.54：解析 "AA:BB:CC:DD:EE:FF"（大小写、冒号/短横线都认）。 */
static bool parseMac6(const String& s, uint8_t out[6]) {
  const char* p = s.c_str();
  int n = 0;
  while (*p && n < 6) {
    if (*p == ':' || *p == '-' || *p == '.') { p++; continue; }
    int v = 0;
    for (int i = 0; i < 2; i++) {
      char c = *p;
      if (!c) return false;
      p++;
      int d;
      if (c >= '0' && c <= '9') d = c - '0';
      else if (c >= 'a' && c <= 'f') d = c - 'a' + 10;
      else if (c >= 'A' && c <= 'F') d = c - 'A' + 10;
      else return false;
      v = (v << 4) | d;
    }
    out[n++] = (uint8_t)v;
  }
  return n == 6;
}

/* ★ 3.54：车机目标是否在「设备页手动断开」的禁连名单里。
   缓存地址 / 配置 MAC / 上次连上的地址，任一命中都算 —— 名单在
   hid_phone.cpp，由下一条控制指令（A:/W:/P:/H: 非 kick）解除。 */
static bool carTargetBlocked() {
  uint8_t b[6];
  String ca = cfgCachedAddr();
  if (ca.length() >= 17 && parseMac6(ca, b) && hidConnBlocked(b)) return true;
  String cm(g_cfg.carMac);
  cm.trim();
  if (cm.length() >= 17 && parseMac6(cm, b) && hidConnBlocked(b)) return true;
  char la[20];
  bleLastAddrInto(la, sizeof(la));
  if (la[0]) {
    String ls(la);
    if (ls.length() >= 17 && parseMac6(ls, b) && hidConnBlocked(b)) return true;
  }
  return false;
}

static BLEClient* connectOne(const String& addr, esp_ble_addr_type_t type) {
  /* ★ 3.54：手动断开名单里的地址不再主动连（车机方向）。 */
  uint8_t blk[6];
  if (parseMac6(addr, blk) && hidConnBlocked(blk)) {
    logf("conn blocked %s", addr.c_str());
    return nullptr;
  }
  BLEClient* cli = BLEDevice::createClient();
  if (!cli) return nullptr;
  BLEAddress a(addr.c_str());
  if (!cli->connect(a, type)) {
    /* ★ v2.81：connect() 返回失败之后，协议栈那条链路的 OPEN/DISCONNECT 事件
       往往还在路上；以前直接 delete，事件一到就是 use-after-free。现在走
       retireClient：等这一轮事件分发走完再 free。 */
    retireClient(cli);
    return nullptr;
  }
  /* ★ 3.05：车机链路（真正发控车帧那条）建起来了 —— 分步耗时。 */
  tmsMark(TMS_CAR_CONN);
  /* ★ 3.16：接下来的服务发现要几十次往返 —— 先把间隔提到 30ms，
     notify 订阅完成时再放回 500ms。请求由主循环发（carItvTick）。 */
  bleCarFastArm(*a.getNative());
  return cli;
}

/* ★ v2.03（2026-12-06 15:29 实车事故）：连接前先用广播确认「这个地址在不在、
   它到底是什么地址类型」。
   实测：缓存里 ctype=0(PUBLIC)，车机是随机静态地址（首字节高两位 = 11），
   第一次 connect 没有任何应答，控制器只能等满 30 秒建链超时；
   换 RANDOM 后 1.04 秒就连上了（日志 fast ok 31094ms = 30.0 + 1.04）。
   而 fast 分支连上后写回的是**旧类型**，错一次就永久错 —— 之后每条指令都要
   先白等 30 秒，正好撞上上层 30 秒在途超时，于是永远「解锁没反应」。
   现在：扫 1 秒，拿到车机当前的广播地址类型再连；扫不到就不盲连。 */
/* ★ v2.38：本次 probeAddr 的扫描没真正跑起来（start 失败/被探针抢）。
   为真时调用方不能用这份结果顶替正式扫描。 */
static bool g_probeTrunc = false;

static bool probeAddr(const String& mac, esp_ble_addr_type_t& type, uint8_t sec) {
  if (sec == 0) sec = 1;
  g_probeTrunc = false;
  /* ★ v2.38：先把临时下车探针的扫描停掉，否则 BLEScan::start 必失败。 */
  awayScanYield();
  g_foundCount = 0;
  g_foundIdHit = false;    // ★ v2.09：真身命中状态随新一轮扫描重置
  g_wantSeen = false;      // ★ v2.10：本车专用槽同步重置
  g_scanMfrN = 0;
  g_scanBydN = 0;
  BLEScan* scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(&g_scanCb, true);
  scan->setActiveScan(true);
  /* ★ 3.06：建链窗口 3 秒 + 占空比 70%。
     0534 日志：2 秒窗口、30% 占空比，本来只听了 600ms；手机链路在 15ms
     间隔上又吃掉大半，车机那种十几秒才建一次链的稀疏广播两轮都没听到。
     窗口拉到 3 秒、窗口/间隔 70/100，3 秒里实际监听 2.1 秒。
     ★ 3.07：优先窗内改成 100%（连续扫）。这是「先确保车机连接」的第一条：
     控车/人到车边这几秒，射频不允许再留空隙给手机链路。 */
  scan->setInterval(100);
  scan->setWindow(scanWin());
  /* ★ v2.05（2026-12-06 17:06 日志）：扫描到就直接连，不再空等满窗口。
     旧写法 scan->start(sec, false) 是阻塞到「窗口时间用完」，于是
       · 稳态：每条新指令固定白等 1 秒（车机 100ms 广播间隔、30% 占空比，
         平均 300ms 内就听到了，剩下 700ms 纯等）；
       · 车机当时没广播：1 秒 miss 之后又整轮重扫 2 秒，3 秒才发起连接
         （17:06 实测 5.79 秒到发帧，其中 3 秒花在这两步）。
     现在改成非阻塞启动 + 每 10ms 查一次，命中立刻 stop 去连；结果留在
     g_found* 里，扫不到时调用方可以复用这份结果，不必再扫第二轮。 */
  if (!scan->start((uint32_t)sec * 3, nullptr, false)) {   // 上限给足，正常命中就自己停
    /* ★ v2.38：扫描压根没起来（被探针/上一轮占着，或 controller 拒绝）。
       这时 g_found* 里顶多几条零星广播，绝不能当「完整扫描结果」交给下面复用 ——
       22:02 日志里 fast probe miss 96ms → scan no target found=2 就是这么来的。 */
    g_probeTrunc = true;
    return false;
  }
  uint32_t t0 = millis();
  bool hit = false;
  bool winLow = false;
  while (millis() - t0 < (uint32_t)sec * 1000UL) {
    /* ★ 3.08（0719 日志）：优先窗把扫描拉到 100% 之后，只要有一条链路正在
       加密（车机首连就是），100% 占空比会把 SMP 握手饿死 —— enc 永远落不了地，
       于是白等宽限、踢了重连、再饿死，解锁能拖到 12.6 秒、锁车 34.4 秒。
       这里做一件事：发现「有人要加密」就立刻把扫描降到 30% 让路，
       剩余时间照跑（已经扫到的结果都在 g_found*，不会丢）。 */
    if (!winLow && hidAnyUnenc() && !rssiAway()) {
      winLow = true;
      scan->stop();
      vTaskDelay(pdMS_TO_TICKS(10));
      scan->setWindow(30);
      uint32_t left = (uint32_t)sec * 1000UL - (millis() - t0);
      if (left < 400) left = 400;
      scan->start(left * 3, nullptr, false);
      logf("scan yield 30%% (unenc)");
    }
    /* ★ v2.09：真身命中也提前收工 —— BLE5 车机换广播地址后，等旧地址必然空等；
       直接交回调用方，扫描分支按真身认车连活地址。 */
    if (g_foundIdHit) break;
  for (int i = 0; i < g_foundCount; i++) {
    if (mac.equalsIgnoreCase(g_foundAddr[i])) {
      type = (esp_ble_addr_type_t)g_foundType[i];
        hit = true;
        break;
    }
  }
    if (hit) break;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  scan->stop();
  vTaskDelay(pdMS_TO_TICKS(30));    // 等控制器真的停下扫描再建链
  return hit;
}

// 先按扫描到的地址类型连；失败再换另一种类型试一次（手填 MAC 时不知道类型，靠这一步兜住）。
// allowAlt=false：类型是刚从广播里读出来的，不要再拿另一种类型去撞第二个建链超时。
static BLEClient* connectAddr(const String& addr, esp_ble_addr_type_t type, String& detail,
                              bool allowAlt = true) {
  BLEClient* cli = connectOne(addr, type);
  if (cli) return cli;
  detail = "t" + String((int)type);
  if (!allowAlt) return nullptr;
  esp_ble_addr_type_t alt =
      (type == BLE_ADDR_TYPE_PUBLIC) ? BLE_ADDR_TYPE_RANDOM : BLE_ADDR_TYPE_PUBLIC;
  cli = connectOne(addr, alt);
  if (cli) return cli;
  detail += "/" + String((int)alt);
  return nullptr;
}

// 写帧：优先「无应答写」。
// 原厂/手表链路（真机验证过的实现）写特征就是 WRITE_TYPE_NO_RESPONSE；
// 「有应答写」要等 ATT 确认，车机固件有的不回确认，会把整轮握手卡住。
static void writeFrame(BLERemoteCharacteristic* ch, const uint8_t* d, size_t n) {
  if (!ch) return;
  // 这个 core 的 writeValue 不返回结果，能判断的只有特征支持哪种写
  if (ch->canWriteNoResponse()) ch->writeValue((uint8_t*)d, n, false);
  else ch->writeValue((uint8_t*)d, n, true);
}

// ════════════════════════════════════════════════════════════════════
// 老钥匙（legacy）认证 —— TEA/DH 路线
//
// 与 DK 的 D6/D8 + SHA256/AES-CMAC 完全不同：老钥匙车云端不下发 dkey，
// 只给「蓝牙密码 shared_bt_password + 授权手机号」，走
//   唤醒帧 → 版本帧 → KA 帧(16 位 DH) → 推会话密钥
//   → TEA 密文 UserId → TEA 密文 Pwd → 车回 0x21E2 code=1
// 车控走 TEA 密文 Ctrl → 车回 0x24E5 code=1。
//
// 帧收发复用 DK 那套（writeFrame / extractFrame 对 20 字节帧通用，
// extractFrame 已认 A55A/B55B/5AA5/5BB5 四种帧头）。下行帧头是 A5 5A：
//   · 版本应答 0x22     → payload[0]==0x22
//   · KA   应答 0x20     → payload[0]==0x20, g2 = payload[3..4]
//   · 认证应答 0x21 E2   → payload[0]==0x21, payload[1]==0xE2, code=payload[2]
//   · 执行应答 0x24 E5   → payload[0]==0x24, payload[1]==0xE5, code=payload[3]
// ════════════════════════════════════════════════════════════════════

// 在 ms 内等到首字节 == c 的帧（老钥匙应答只看 cmd 字节），命中把 payload 拷出。
static bool waitCmd(uint8_t c, uint8_t payload[16], uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    uint8_t pl[16];
    if (waitFrame(pl, 40)) {
      if (pl[0] == c) { if (payload) memcpy(payload, pl, 16); return true; }
    }
  }
  return false;
}

// 等 0x21E2（认证应答），返回 code；-1 = 超时没匹配到。
static int waitLegacyAuthCode(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    uint8_t pl[16];
    if (waitFrame(pl, 40)) {
      if (pl[0] == 0x21 && pl[1] == 0xE2) return pl[2];
    }
  }
  return -1;
}

/** 老钥匙完整认证。成功把会话密钥写入 key_out。调用前连接已建立、notify 已订阅。 */
static bool legacyAuthenticate(BLERemoteCharacteristic* w, uint32_t key_out[4], String& detail) {
  uint8_t pwd14[14];
  String pwdHex = cfgLegacyPwd();
  pwdHex.trim();
  if (lf_hex_to_bytes(pwdHex.c_str(), pwd14, 14) != 14) {
    detail = "legacy-pwd";
    return false;
  }
  char uid11[12];
  if (lf_norm_mobile(cfgLegacyPhone().c_str(), uid11) != 1) {
    detail = "legacy-phone";
    return false;
  }

  // 唤醒 → 版本 → 等 0x22
  clearRx();
  writeFrame(w, LEGACY_WAKE_FRAME, 7);
  vTaskDelay(pdMS_TO_TICKS(400));
  clearRx();
  writeFrame(w, LEGACY_VER_FRAME, 20);
  if (!waitCmd(0x22, nullptr, 1600)) {
    detail = "legacy-no-ver";
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(60));

  // KA 帧（一次，不能双发）→ 0x20 取 g2
  clearRx();
  lc_ka_t ka;
  lc_make_ka(&ka);
  writeFrame(w, ka.frame, 20);
  uint8_t kaPl[16];
  if (!waitCmd(0x20, kaPl, 1600)) {
    detail = "legacy-no-ka";
    return false;
  }
  // g2 在整帧字节 5-6 = payload[3..4]
  uint16_t g2 = (uint16_t)((kaPl[3] << 8) | kaPl[4]);
  lc_derive_key(&ka, g2, key_out);
  logf("legacy KA g2=%04X", (unsigned)g2);
  vTaskDelay(pdMS_TO_TICKS(60));

  // UserId 密文 → Pwd 密文 → 0x21E2 code=1
  uint8_t fr[20];
  lc_enc_user_id(uid11, key_out, fr);
  clearRx();
  writeFrame(w, fr, 20);
  vTaskDelay(pdMS_TO_TICKS(45));
  lc_enc_pwd(pwd14, key_out, fr);
  writeFrame(w, fr, 20);
  int code = waitLegacyAuthCode(1500);
  if (code != 1) {
    detail = "legacy-auth=" + String(code);
    logf("legacy auth code=%d", code);
    return false;
  }
  logf("legacy auth ok g2=%04X", (unsigned)g2);
  return true;
}

/**
 * 老钥匙发一条控车帧并等 0x24E5。
 * @return true 成功；res 回执码经 resOut 返回（-1 未收到）
 *
 * ★ cmd 必须原样透传。老钥匙车与 DK 车共用同一张码表：
 *   锁 0x07 / 解 0x05 / 开空调 0x03 / 关空调 0x08 / 关窗 0x0C。
 *   老实现写成「非 0x05 一律 0x07」，等于把空调和车窗全发成了锁车。
 *   seq 固定 1（原厂帧如此，不自增）。
 */
static bool legacyControl(uint8_t cmd, BLERemoteCharacteristic* w,
                          const uint32_t key[4], int* resOut) {
  uint8_t pwd14[14];
  lf_hex_to_bytes(cfgLegacyPwd().c_str(), pwd14, 14);
  char uid11[12];
  lf_norm_mobile(cfgLegacyPhone().c_str(), uid11);

  uint8_t fr[20];
  lc_enc_ctrl(cmd, 1, uid11, pwd14, key, fr);
  clearRx();
  writeFrame(w, fr, 20);
  tmsMark(TMS_TX);             // ★ 3.05：老钥匙控车帧写出
  tmMarkTx();                  // ★ 3.28：补进上一条耗时记录

  uint32_t t0 = millis();
  while (millis() - t0 < 2000) {
    uint8_t pl[16];
    if (waitFrame(pl, 60)) {
      if (pl[0] == 0x24 && pl[1] == 0xE5) {
        // 整帧字节 5 = payload[3]
        int r = pl[3];
        tmsMark(TMS_ACK);      // ★ 3.05：车机回执
        tmMarkAck();           // ★ 3.28：补进上一条耗时记录
        if (resOut) *resOut = r;
        return r == 1;
      }
    }
  }
  if (resOut) *resOut = -1;
  return false;
}

static BLERemoteCharacteristic* pickChar(std::map<std::string, BLERemoteService*>* svcs,
                                          bool wantWrite, const char* cfgUuid) {
  if (!svcs) return nullptr;
  BLEUUID want;
  bool hasWant = uuidFromStr(cfgUuid, want);

  if (hasWant) {
    for (auto& kv : *svcs) {
      BLERemoteCharacteristic* c = kv.second->getCharacteristic(want);
      if (c) {
        if (wantWrite && (c->canWrite() || c->canWriteNoResponse())) return c;
        if (!wantWrite && c->canNotify()) return c;
      }
    }
  }

  for (auto& kv : *svcs) {
    std::map<std::string, BLERemoteCharacteristic*>* chars = kv.second->getCharacteristics();
    if (!chars) continue;
    for (auto& c : *chars) {
      BLERemoteCharacteristic* ch = c.second;
      if (wantWrite && (ch->canWrite() || ch->canWriteNoResponse())) return ch;
      if (!wantWrite && ch->canNotify()) return ch;
    }
  }
  return nullptr;
}

static void dumpGatt(std::map<std::string, BLERemoteService*>* svcs) {
  String d;
  if (!svcs) return;
  for (auto& kv : *svcs) {
    d += "S ";
    d += kv.first.c_str();
    d += "\n";
    std::map<std::string, BLERemoteCharacteristic*>* chars = kv.second->getCharacteristics();
    if (!chars) continue;
    for (auto& c : *chars) {
      BLERemoteCharacteristic* ch = c.second;
      d += "  C ";
      d += c.first.c_str();
      if (ch->canWrite() || ch->canWriteNoResponse()) d += " W";
      if (ch->canNotify()) d += " N";
      if (ch->canRead()) d += " R";
      d += "\n";
    }
  }
  g_gattDump = d;
  pubSet(g_pubGatt, sizeof(g_pubGatt), d.c_str());   // v1.38：对外只发快照
}

// ── 连接保持：一条指令发完不断链，下一条直接复用 ────────────────
//  真车实测（v1.4 日志）：连接 + 服务发现 1.29s，占快速路径 55%。
//  车机做 peripheral，连接间隔由它定（一次 GATT 往返 30~50ms），
//  服务发现要几十次往返 —— 这段没有别的办法能省，只有别重复做。
/* ★ v1.56：车机链路改成「操作时连、操作完断」。
   一条动作链（闪灯→解锁→上电、或锁车→熄火→关窗）内部的几步共用一条连接，
   所以这里保留复用窗：只要链还没结束，下一步直接复用。

   ★★★ v2.06（强制要求）：主路径已由 main.cpp 在「链结束 / 单发结束 + 400ms」
   主动断开。这里只是双保险 —— 万一那条路径没触发（plan 卡住、job 编号没变），
   车机链路最多多占这么久也一定被收掉。
   180 秒 → 8 秒：8 秒 > 锁车链最长步间（2000ms×2）+ 复核窗（3s），链内复用不受影响；
   链外则从「最多 3 分钟」降到「最多 8 秒」。

   ★★★ 3.34（用户指定 15 秒）：8 秒太短 —— 18:11 日志里蓝牙钥匙这条链路
   每 9~11 秒就被 keep idle close 掐一次，判离成立要发锁车时链路刚被自己断掉，
   只能重新扫（它平时不广播）→ scan no target → 30 秒建链超时。
   15 秒后：锁车链（判离 5 秒 + 发帧 + 回执）整段都落在保活窗内，不用重连。 */
#define KEEP_CHAIN_MS 15000
static uint32_t keepIdleMs() { return KEEP_CHAIN_MS; }
#define KEEP_HOT_MS   8000   // 8 秒内刚认证过：直接拿旧会话发货，跳过握手

static BLEClient* g_kCli = nullptr;
static BLERemoteCharacteristic* g_kW = nullptr;
static BLERemoteCharacteristic* g_kN = nullptr;
static String g_kAddr;
static String g_kId;      // ★ v2.09：这条长连接认证通过时的车机真身（= 当时的 want）
static BydSession g_kSess;
static bool g_kSessOk = false;
static uint32_t g_kAuthMs = 0;
/* ★ v2.39（用户 2026-12-07 22:23 日志）：这条记录「会话是几秒前建立的」。
   以前界面显示的是 g_kAuthMs 的年龄 —— 而轻量续期每 5.5 秒就刷一次 g_kAuthMs，
   于是界面上的「会话 N 秒」在 0~5 之间循环，看着就像每 4~5 秒断一次。
   链路其实一秒都没断（HB 的 car=1 与 lk 连续增长可以作证）。
   现在独立记建立时刻，只在会话真建立（首次认证 / 链路重建后重新认证）时写，
   所以它只会一直变大，界面照它显示「已保持」就是真实值。 */
static uint32_t g_kSessSince = 0;
static uint32_t g_kLast = 0;

/* 老钥匙（legacy）会话：TEA 四字密钥 + 是否已认证。
   与 DK 的 BydSession 完全独立 —— 两套状态机不共享任何字段，
   否则一条链走完另一条会拿到上一套的残余会话。 */
static uint32_t g_legacyKey[4];
static bool g_legacyKeyOk = false;
static uint32_t g_warmFailMs = 0;          // 最近一次预热失败的时刻（只用于诊断/长连接重认证门）
static volatile bool g_warmPend = false;   // 已有一条预热在队列里，别重复排
/* ★★★ 3.44（12-14 现场「ESP32 在车上 3 秒连不上，反复撞，钥匙进防盗」）：
   3.40 把失败冷却从 15 秒改成 3 秒，本意是别让一次撞空吃掉整个人走过来的
   8~10 秒。代价是：只要事件重入（NOAWAY 清 weakSince、判离窗反复重建、
   ARRIVE 重复成立），预热就变成每 3 秒一轮空撞，永久循环 —— 车机钥匙模块
   是「十几秒才建一次链」的稀疏广播，3 秒窗口本身也听不全，于是一轮轮全空，
   反复连/断被车机当成异常，钥匙进防盗。
   改法定案（用户 12-14）：**不做定时重排**，预热只在两个事件各做一次
   （手机加密完成 / ARRIVE）；这里只留「同一事件链内的重入保护」：
     · 两次尝试至少隔 WARM_GAP_MS（不是定时重排，是防止同一秒内几个事件
       叠在一起把队列塞满）；
     · 每条手机链路最多撞 WARM_MAX_TRIES 次，超了熔断到手机重连为止；
     · 有链路在走 SMP 一律不让路（3.08 教训：扫描把加密饿死）。 */
#define WARM_GAP_MS 15000UL
#define WARM_MAX_TRIES 3
static uint8_t g_warmTries = 0;            // 本条手机链路已经撞了几次
static uint32_t g_warmTryAt = 0;           // 最近一次真正排队的时刻
static bool warmRetryOk() {
  if (hidAnyUnenc()) return false;             // 有链路在加密：射频让路
  if (g_warmTries == 0) return true;           // 本条链路还没撞过
  if (g_warmTries >= WARM_MAX_TRIES) return false;   // 熔断：等手机链路重建再武装
  return (uint32_t)(millis() - g_warmTryAt) > WARM_GAP_MS;
}
/* ★★★ v2.96（用户 2026-12-11）：不开长连接时，手机链路一建好就先备车机会话。
   ——「为什么非要等稳定时间」的答案：以前认证排在 ARRIVE 之后，2 秒稳定期
   完全空转，人站在门口才开始建链+握手（1.3s + 1.5~5s）。现在把这一整段
   搬到「手机刚连上、稳定计时还在跑」的这两秒里并行做掉；ARRIVE 一到就是
   热会话，直接发帧（0.4s），不再罚站。
   每条手机链路只预一次（g_warmPhoneArmed），手机一断立刻重新武装；
   失败走 15 秒冷却，不反复撞射频。 */
static volatile bool g_warmPhoneArmed = true;
static volatile uint32_t g_warmPhoneAt = 0;   // 最近一次「连接即预热」的排队时刻

/* ★★★ 3.07：车机优先窗。
   用户 2026-12-12：「手机检测到连接立马空出所有链路给车机，先确保车机连接；
   车机都不连接，再谈其他的连接有什么意义」。
   语义：只要「人已经到了」（手机链路加密完成 / ARRIVE），或有一条真控车指令在跑，
   扫描就不再是「顺手扫一下」——占空比拉满 100%，窗口给足，所有能省的射频动作
   都让位。窗口到期自动放开，不需要谁去关。 */
static volatile uint32_t g_carPrioUntil = 0;
static bool carPrioActive() {
  return g_carPrioUntil && (int32_t)(millis() - g_carPrioUntil) < 0;
}
void bleCarPrio(uint32_t ms) {
  if (!ms) ms = 12000;
  if (ms > 30000) ms = 30000;
  g_carPrioUntil = millis() + ms;
}
/* 扫描窗口：优先窗内 100%（连续扫），平时 70%（留 30% 给手机链路）。
   ★ 3.08（0719 日志）：只要有链路还在走 SMP，就必须让路。
   以前这里无条件按 carPrio 给 100%，正好把「车机刚连上、正在加密」那几秒的
   握手包饿死 → 车机 enc 永远落不下来 → 白等 10 秒宽限才踢了重连，
   解锁要 12.6 秒、锁车要 34.4 秒。加密没完成之前，扫描只留 30%。 */
static uint16_t scanWin() {
  if (hidAnyUnenc() && !rssiAway()) return 30;
  return carPrioActive() ? 100 : 70;
}
/* ★ v2.33：本次任务强制真认证（续期用）。跳过 session hot 分支，
   目的是让车机侧会话真正刷新，而不只是本地时间戳。 */
static volatile bool g_authForce = false;

static volatile bool g_kLinked = false;   // v1.38：主循环只读这个，不去解引用可能已被删的指针

/* ★★★ v1.42：这条长连接只允许**一个任务**碰。
   以前的写法是「谁想清谁就清」：bleLoop（主循环）调 keepDrop、网页扫描调 keepDrop、
   blejob 自己失败时也调 keepDrop。三边都能 delete g_kCli，而主循环/lbleLoop
   还会直接 g_kCli->isConnected() —— 只要 blejob 刚删完、主循环那一拍正好进来，
   就是 use-after-free（和 v1.38 修的悬空 peerDevice 是同一类，只是这条路径没堵）。
   现在：
     · g_workOwn 是一次性工作令牌，控车任务和网页扫描都靠它互斥；
     · 连接的建立/回收只在**持有令牌**的任务里做；
     · keepDrop 先把指针置空再删，重入也不会双重释放。 */
static portMUX_TYPE g_workMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool g_workOwn = false;

static bool workTake(uint32_t waitMs) {
  uint32_t t0 = millis();
  for (;;) {
    bool got = false;
    taskENTER_CRITICAL(&g_workMux);
    if (!g_workOwn) { g_workOwn = true; got = true; }
    taskEXIT_CRITICAL(&g_workMux);
    if (got) return true;
    if (millis() - t0 >= waitMs) return false;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
static void workGive() {
  taskENTER_CRITICAL(&g_workMux);
  g_workOwn = false;
  taskEXIT_CRITICAL(&g_workMux);
}

/* ══ 3.16：车机链路建链窗口的 30ms 快档 ══════════════════════════════════════
   1212-1607 日志实量（一次解锁 17.1 秒）：
     conn EE:F6 14035ms   ← 服务发现 26 次 GATT 往返，每次等一个 500ms 连接事件
     auth 1153..1183      ← SMP 加密 8.4 秒，中间还要 retry 一次
     rand k0 879ms + k0 1889ms
   车机是 peripheral，它自己永远给 30~50ms 的默认档 —— 是**我们**（central）
   在连上之后主动要了 500ms，把服务发现和加密一起压慢了。
   所以这条链路的间隔只有固件能提。做法：连上就提 30ms，notify 订阅完成
   （服务发现结束）就回 500ms。每个建链窗口最多两笔，且只在主循环里发 ——
   和 linkReqItv 走同一条路（先 awayScanYield 停扫描，避开 v2.98 那个
   「扫描与 UPDATE_CONN_PARAMS 抢锁 → BTC_TASK spinlock assert」）。
   被车机拒绝/超时都不影响功能，只是继续按 500ms 走，日志里看 `car itv`。 */
/* ★★★ 3.19：状态机重写 —— 3.16 那版只活在纸面上。
   1212-1729 日志实量：
     [2.7] car itv 30ms rc=0      ← 提快档，stage 1→2
     [2.7] car itv 500ms rc=0     ← 同一拍（<100ms）又打回慢档
     [3.3] conn itv=30ms st=0
     [4.0] conn itv=500ms st=0    ← 实际只快 0.7 秒
   原因：tick 里 `stage==2` 被当成「该回慢档」，根本没等 notify 订阅完成。
   而服务发现 11.9s、notify 13.0s、SMP 还因间隔来回切而重试一次 —— 全是它。
   现在：stage 2 = 死等 bleCarFastDone()；快档一直保持到整笔 job 结束
   （由 bleTask 在 doJob 返回后调 Done），中间的服务发现 + 加密 + 随机数 +
   认证 + 发帧 + 等回执全部跑在 30ms 上。
   窗口 15s 是兜底：job 卡住（连续换槽位失败那种）就按时打回慢档，别一直烧电。 */
#define CAR_ITV_WIN_MS      15000UL   // 整个建链窗口上限
#define CAR_ITV_MIN_FAST_MS  1200UL   // 快档至少停留（防刚提就被打回）
#define CAR_ITV_UNIT_FAST  24      // 24 × 1.25ms = 30ms
#define CAR_ITV_UNIT_SLOW 400      // 400 × 1.25ms = 500ms
static uint8_t  g_carBda[6] = {0};
static uint8_t  g_carItvStage = 0;   // 0 空闲 / 1 待提快档 / 2 快档已提、等 job 结束 / 3 待回慢档
static uint32_t g_carItvAt = 0;      // 窗口起点（超时保护）
static uint32_t g_carItvFastAt = 0;  // 提快档的时刻（最短停留用）

void bleCarFastArm(const uint8_t* bda) {
  if (!bda) return;
  memcpy(g_carBda, bda, 6);
  g_carItvStage = 1;
  g_carItvAt = millis();
  if (!g_carItvAt) g_carItvAt = 1;
}

void bleCarFastDone() {
  if (g_carItvStage == 2) g_carItvStage = 3;
}

static void carItvSend(uint16_t unit, const char* why) {
  awayScanYield();      // 必须：扫描正在跑时改参数会抢 BTC 的锁
  esp_ble_conn_update_params_t cp;
  memset(&cp, 0, sizeof(cp));
  memcpy(cp.bda, g_carBda, 6);
  cp.min_int = unit;
  cp.max_int = unit;
  cp.latency = 0;
  cp.timeout = 600;     // 600 × 10ms = 6s（规范要求 > 2×interval）
  esp_err_t rc = esp_ble_gap_update_conn_params(&cp);
  logf("car itv %ums rc=%d %s", (unsigned)(unit * 5 / 4), (int)rc, why);
}

static void carItvTick() {
  if (!g_carItvStage) return;
  uint32_t now = millis();

  if (now - g_carItvAt > CAR_ITV_WIN_MS) {
    if (g_carItvStage == 2) carItvSend(CAR_ITV_UNIT_SLOW, "win timeout");
    g_carItvStage = 0;
    return;
  }
  if (g_carItvStage == 1) {
    carItvSend(CAR_ITV_UNIT_FAST, "discover");
    g_carItvStage = 2;
    g_carItvFastAt = now;
    return;
  }
  if (g_carItvStage == 2) return;   // 等 job 结束（bleCarFastDone）
  if (g_carItvStage == 3) {
    if (now - g_carItvFastAt < CAR_ITV_MIN_FAST_MS) return;
    carItvSend(CAR_ITV_UNIT_SLOW, "done");
    g_carItvStage = 0;
  }
}

static void keepDrop() {
  g_kLinked = false;
  /* ★ 3.39：本地关车机链路会把手机的 GATTS 链路一起带走（见 proxNoteSelfDrop）。
     这一拍必须告诉判定层「这次断开是我们自己制造的」，否则 2 秒后就当成
     「人走了」去锁车，回连 1 秒又解锁 —— 每 15 秒一轮。 */
  proxNoteSelfDrop();
  /* ★ 3.16：链路没了，建链窗口跟着作废 —— 别再往一个死地址发 GAP 请求。 */
  g_carItvStage = 0;
  BLEClient* c = g_kCli;
  g_kCli = nullptr;          // 先摘指针，再关 —— 重入也拿不到第二次
  g_kW = nullptr;
  g_kN = nullptr;
  g_kAddr = "";
  g_kId = "";
  g_kSessOk = false;
  g_kSessSince = 0;
  g_legacyKeyOk = false;     // 连接没了，TEA 会话跟着作废（密钥只对这条链路有效）
  if (c) closeClient(c);
}

static bool keepUsable(const String& want) {
  if (!g_kCli || !g_kW) return false;
  if (!g_kCli->isConnected()) { keepDrop(); return false; }
  // ★ v1.22：按用户设的窗口回收（不再用「手机还连着就不回收」那条）。
  //   实测服务发现 1.29s，是快速路径 55% 的开销 —— 保持窗口越长解锁越快，
  //   但也越费电、越占车机。这个取舍交给用户，界面上的秒数现在真的生效。
  /* ★ v2.30：保持长连接时不做空闲回收 —— 车机链路一直热着，
     否则 8 秒一到断开，解锁/锁车又得重新扫+连+认证。 */
  if (!cfgLinkHold() && !hidPhoneConnected() && millis() - g_kLast > keepIdleMs()) {
    keepDrop(); return false;
  }
  if (want.length() >= 17 && g_kAddr != want && !g_kId.equalsIgnoreCase(want))
    return false;   // ★ v2.09：BLE5 车活地址≠真身，真身对上就算本车
  return true;
}

/* ★ 3.42：暂停/让位状态挪到 doJob 之前 —— doJob 要拿它挡预热。
   （原定义在 keepTick 上方，只在后台维护里用，doJob 看不到。） */
static volatile uint32_t g_linkPauseUntil = 0;
static volatile bool g_pauseDropped = false;

static bool pauseActive() {
  if (!g_linkPauseUntil) return false;
  return (int32_t)(millis() - g_linkPauseUntil) < 0;
}

static uint8_t doJob(uint8_t cmd) {
  /* 老钥匙车没有 dkey（云端只给蓝牙密码），不能拿 dkey 当唯一闸门 ——
     否则老钥匙车永远停在 NO_KEY，一条帧都发不出去。 */
  if (!cfgLegacy() && !cfgHasKey()) return BLE_JOB_NO_KEY;

  /* ★★★ 3.42（用户 12-14「让位给官方 App 一分钟」）：
     暂停期内**绝不允许预热把车机链路重新拉起来**。
     现场路径：新 App 连上 → 认证成功 → auth ok 顺手 bleWarmNow() 排了一条 cmd=0
     → 用户紧接着发 A:unlink=60 → 链路被放掉 → 那条已排队的预热照旧跑，
     又把车机连回去，官方 App 那一分钟白等。
     只挡 cmd=0（后台预热/续期）；控车帧（0x07 等）不受影响，人主动点解锁照旧能发。 */
  if (cmd == 0 && pauseActive()) {
    logAdd("pause skip warm");
    return BLE_JOB_NONE;
  }
  /* ★ 3.54：设备页手动断开后的禁连期 —— 后台预热/续期一律不跑，
     直到下一条控制指令（blectl 收到 A:/W:/P:/H: 时解除名单）。 */
  if (cmd == 0 && carTargetBlocked()) {
    logAdd("block skip warm");
    return BLE_JOB_NONE;
  }

  /* ★ v2.33：cmd=0 的续期任务每 6 秒跑一次，常规日志会让 300 条环形缓冲
     只留下半小时 —— 这里静默，只留真认证那一笔（hold reauth）。 */
  bool forceAuth = g_authForce;   // ★ v2.33：续期请求：不许走 session hot
  g_authForce = false;
  if (cmd || forceAuth) logf("start cmd=0x%02X", cmd);
  /* ★ 3.07：控车指令一到，整条作业期间都按「车机优先」跑：扫描 100% 占空比。
     预热（cmd=0）同样进窗 —— 它存在的意义就是「先把车机连上」。 */
  if (cmd) bleCarPrio(15000);
  bcSet(BC_JOB_IN);
  bcHwmAuto(7);
  bcMark(BC_SRC_BLE, BCB_JOB_IN);
  g_detail = "";
  String want = upper(String(g_cfg.carMac));
  want.trim();
  uint32_t tJob = millis();
  bool fastOk = false, reused = false;
  bool authOk = false;
  bool probeMiss = false;      // ★ v2.05：探测已扫过但没扫到 → 扫描分支复用这份结果

  BLEClient* cli = nullptr;
  BLERemoteCharacteristic* w = nullptr;
  BLERemoteCharacteristic* n = nullptr;
  std::map<std::string, BLERemoteService*>* svcs = nullptr;
  bool anyConn = false;
  esp_ble_addr_type_t usedType = BLE_ADDR_TYPE_PUBLIC;

  // ── 0) 复用上一条指令留下的连接（最快路径，0 成本）──
  if (keepUsable(want)) {
    cli = g_kCli;
    w = g_kW;
    n = g_kN;
    lastAddrSet(g_kAddr);
    reused = true;
    if (cmd || forceAuth) logf("reuse %s hot=%d", g_kAddr.c_str(), (int)g_kSessOk);
  }

  // ── 1) 快速路径：上次连过的车机地址直接用，跳过广播扫描 ──
  if (!reused) {
    String ca = cfgCachedAddr();
    uint8_t ct = cfgCachedType();
    // 缓存地址必须和配置的车机 MAC 一致才走快速路径，
    // 不然某些情况下缓存里是"同场另一台车机"，直接连过去就是把指令发错车。
    // ★ v2.09：BLE5 车活地址≠真身 —— 缓存真身对上配置 MAC 也放行。
    if (want.length() >= 17 && ca != want &&
        !want.equalsIgnoreCase(cfgCachedIdentity()))
      ca = "";

    /* ★ v2.01（2026-12-06 实车事故）：缓存里如果存的是**手机**（HID 信任地址），
       说明以前某次兜底连错了对端，而且连上后把手机地址写进了缓存。
       之后每一条指令都走 fast 盲连手机 → 老钥匙唤醒帧写进手机 → 手机不回 0x22
       → legacy-no-ver → 认证失败 → 锁车/解锁全废，7 秒一轮死循环。
       这里直接作废这条缓存，并丢掉本次的快速路径，强制改走扫描（扫描也会排除手机）。 */
    String ta = cfgTrustAddr();
    if (ca.length() >= 17 && ta.length() >= 17 && ca.equalsIgnoreCase(ta)) {
      cfgClearCachedAddr();
      ca = "";
      logf("fast cache=phone(%s) dropped -> rescan", ta.c_str());
    }
    /* ★ 3.54：缓存地址在手动断开禁连名单里 → 不走快速路径（别去撞它）。 */
    if (ca.length() >= 17) {
      uint8_t cb[6];
      if (parseMac6(ca, cb) && hidConnBlocked(cb)) {
        logf("fast blocked %s", ca.c_str());
        ca = "";
      }
    }
    /* ★ v2.03：不再拿缓存类型盲连。
       先用广播确认车机在场并取它当前的地址类型，再拿这个类型连；
       扫不到就不连，落到下面的扫描分支 —— 绝不把 30 秒建链超时扔在
       「人已经站在车门口」的那几秒里（15:29 日志就是这么丢的解锁）。
       ★ v2.05：窗口从 1 秒放宽到 2 秒，但命中即停；同时把结果留给扫描分支复用，
       不再出现「先空扫 3 秒、再整轮重扫 2 秒」的 3 秒浪费（17:06 日志）。 */
    if (ca.length() >= 17) {
      esp_ble_addr_type_t ft = (esp_ble_addr_type_t)ct;
      uint32_t tp = millis();
      /* ★ 3.06：控车快探针窗口 2 → 3 秒（占空比已提到 70%，实际监听 2.1 秒）。
         ★ 3.07：控车 4 秒 + 100% 占空比；预热从 1 秒提到 3 秒 100% ——
         「手机一连上先把车机连上」的那一次必须真的能听到车机广播。 */
      bool seen = probeAddr(ca, ft, (cmd == 0) ? 3 : 4);
      logf("fast probe %s %s %lums", ca.c_str(), seen ? "seen" : "miss",
           (unsigned long)(millis() - tp));
      if (seen) {
        String d;
        BLEClient* c = connectAddr(ca, ft, d, false);
        if (c) {
          std::map<std::string, BLERemoteService*>* sm = c->getServices();
          BLERemoteCharacteristic* ww = pickChar(sm, true, g_cfg.writeUuid);
          if (ww) {
            cli = c;
            svcs = sm;
            w = ww;
            n = pickChar(sm, false, g_cfg.notifyUuid);
            lastAddrSet(ca);
            anyConn = true;
            fastOk = true;
            usedType = ft;
          } else {
            closeClient(c);
            g_detail = "no-write";
          }
        } else if (g_detail.length() == 0) {
          g_detail = d;
        }
        logf("fast %s %s %lums", ca.c_str(), fastOk ? "ok" : "fail",
             (unsigned long)(millis() - tJob));
      } else {
        g_detail = "not-adv";
        ca = "";                   // 不盲连
        /* ★ v2.38：只有 probe 真的扫满了窗口，这份结果才能给扫描分支复用。
           start 失败（g_probeTrunc）时结果是残的，必须老老实实重扫。 */
        probeMiss = !g_probeTrunc;
        if (g_probeTrunc) logf("probe truncated -> full scan");
      }
    }
  }

  // ── 2) 没有缓存地址 / 快速路径失败：扫广播找车机 ──
  if (!reused && !fastOk) {
    String addr[3];
    esp_ble_addr_type_t atyp[3];
    int nc = 0;
    /* ★ v2.01：扫描挑目标时一律排掉手机（HID 信任地址）。
       手机就在设备旁边，RSSI 永远最强，不排除它就一定会被当"车机"连上。 */
    String ta = cfgTrustAddr();

    /* ★ v2.05：快速路径刚扫过 2 秒且结果还在 g_found* 里 → 直接拿来挑候选，
       一次扫描同时完成「确认目标在不在」和「收齐兜底候选」，不再扫第二轮。 */
    int scanSec = (cmd == 0) ? 3 : 4;   // 预热 3 秒先铺路；控车 4 秒 ★ 3.07 全 100% 占空比
    if (!probeMiss) {
    g_foundCount = 0;
      g_foundIdHit = false;    // ★ v2.09：新一轮扫描重置真身命中
      g_wantSeen = false;      // ★ v2.10：本车专用槽同步重置
      g_scanMfrN = 0;
      g_scanBydN = 0;
    /* ★ v2.38：控车扫描优先，把临时下车探针的扫描先停掉（同一个 GAP 实例）。 */
    awayScanYield();
    BLEScan* scan = BLEDevice::getScan();
    scan->setAdvertisedDeviceCallbacks(&g_scanCb, true);
    /* ★ v1.45：占空比 80% -> 30%（稳态采样优先）。
       ★ 3.06：控车扫描改 70% —— 0534 日志里 30% × 2 秒只有 600ms 有效
       监听，手机链路在 15ms 间隔上再吃掉大半，两轮都没听到车机。
       控车只有这几秒，优先「把车找到」，RSSI 采样变粗可以接受。 */
    scan->setActiveScan(true);
    scan->setInterval(100);
    scan->setWindow(scanWin());
    bcMark(BC_SRC_BLE, BCB_SCAN_START);
      /* ★ v2.05：扫到就立刻连 —— 以前扫满整个窗口才看结果，
         车机 300ms 内就听到了却还要干等 1.7 秒（17:06 的 5.79 秒里就有这一截）。 */
      bool scanStarted = scan->start((uint32_t)scanSec * 3, nullptr, false);
      if (!scanStarted) logf("scan start fail -> found=%d", g_foundCount);
      uint32_t tScan = millis();
      bool winLow = false;
      while (scanStarted && millis() - tScan < (uint32_t)scanSec * 1000UL) {
        /* ★ 3.08：同上 —— 有人在加密就让路，别让 100% 占空比把 SMP 饿死。
           ★ 3.41：已判离就不再让路 —— 那时候锁车才是唯一任务。 */
        if (!winLow && hidAnyUnenc() && !rssiAway()) {
          winLow = true;
          scan->stop();
          vTaskDelay(pdMS_TO_TICKS(10));
          scan->setWindow(30);
          uint32_t left = (uint32_t)scanSec * 1000UL - (millis() - tScan);
          if (left < 400) left = 400;
          scan->start(left * 3, nullptr, false);
          logf("scan yield 30%% (unenc)");
        }
        if (want.length() >= 17) {
          /* ★ v2.09：地址命中 或 真身命中 都算本车（BLE5 车广播地址随机） */
          bool hitNow = g_foundIdHit;
          for (int k = 0; k < g_foundCount && !hitNow; k++)
            if (want.equalsIgnoreCase(g_foundAddr[k])) hitNow = true;
          if (hitNow) break;
        } else if (g_foundCount > 0) {
          break;                     // 没配 MAC：有候选就停，下面按 RSSI 挑
        }
        vTaskDelay(pdMS_TO_TICKS(10));
      }
      scan->stop();
      vTaskDelay(pdMS_TO_TICKS(30));
    }
    if (probeMiss) logf("scan reuse probe found=%d", g_foundCount);
    else logf("scan %ds found=%d mfr=%d byd=%d%s", scanSec, g_foundCount,
              g_scanMfrN, g_scanBydN,
              (g_foundCount >= MAX_FOUND) ? " full" : "");
    bcSet(BC_SCANNED);
  bcMark(BC_SRC_BLE, BCB_SCAN_DONE);

    // 目标候选：MAC 命中就只认它（并补上同名的 BYD 设备做兜底），
    // 没配 / 没扫到就优先名字带 BYD 的，按信号从强到弱。
    bool hitFromWantSlot = false;
    int hit = -1;
    if (want.length() >= 17 && !(ta.length() >= 17 && want.equalsIgnoreCase(ta))) {
      for (int k = 0; k < g_foundCount; k++)
        if (want.equals(g_foundAddr[k])) { hit = k; break; }
      /* ★ v2.09：地址没命中但真身命中 —— BLE5 车机广播地址随机，按主线
         「认出本车（真身匹配）→ 跟随更新」办：连的就是这条广播的活地址。 */
      if (hit < 0) {
        for (int k = 0; k < g_foundCount; k++)
          if (want.equalsIgnoreCase(g_foundId[k])) { hit = k; break; }
        if (hit >= 0)
          logf("car identity %s -> live addr %s (rssi %d)",
               want.c_str(), g_foundAddr[hit], g_foundRssi[hit]);
      }
      /* ★ v2.10：表被陌生设备填满时本车根本进不了表 —— 用专用槽补上。 */
      if (hit < 0 && g_wantSeen) {
        hitFromWantSlot = true;
        logf("car slot %s -> live addr %s (rssi %d)",
             want.c_str(), g_wantAddr, g_wantRssi);
      }
    }
    if (hit >= 0) {
      /* ★ v2.10 修正 v2.09 的连接目标：真身命中时连的是**广播活地址**。
         v2.09 这里写的是 want（真身地址），真身 ≠ 广播地址，连过去必然超时。 */
      addr[nc] = String(g_foundAddr[hit]);
      atyp[nc] = (esp_ble_addr_type_t)g_foundType[hit];
      nc++;
    } else if (hitFromWantSlot) {
      addr[nc] = String(g_wantAddr);
      atyp[nc] = (esp_ble_addr_type_t)g_wantType;
      nc++;
    }
    bool used[MAX_FOUND] = {false};
    for (int k = 0; k < g_foundCount; k++) used[k] = (k == hit);
    while (nc < 3) {
      int best = -999, bi = -1;
      for (int k = 0; k < g_foundCount; k++) {
        if (used[k]) continue;
        if (!g_foundByd[k]) continue;   // 广播带车机 service UUID 或名字带 BYD
        if (ta.length() >= 17 && String(g_foundAddr[k]).equalsIgnoreCase(ta)) continue;
        if (g_foundRssi[k] > best) { best = g_foundRssi[k]; bi = k; }
      }
      if (bi < 0) break;
      used[bi] = true;
      addr[nc] = String(g_foundAddr[bi]);
      atyp[nc] = (esp_ble_addr_type_t)g_foundType[bi];
      nc++;
    }
    bool macMiss = (want.length() >= 17 && hit < 0);
    if (macMiss && nc > 0) g_detail = "mac-miss";
    if (nc == 0 && want.length() >= 17) {
      /* ★ v2.38（22:02 日志）：一次 2 秒窗口没挑到目标，很多时候不是车机不在，
         而是这一轮扫描被探针/controller 搅了（fast probe miss 1070ms → found=2
         → no target，接着 App 重发一条又要 2~3 秒）。控车指令补扫一轮，
         命中就只连这一台，不再走候选表。
         ★ 3.44：预热（cmd==0）同样补扫一次 —— 3.40 之后预热成了「3 秒一轮
         空撞」，撞空全是因为这一轮没听到，而控车路径有补扫、预热没有。
         预热只给 2 秒（控车 4 秒）：它必须给控车指令让出窗口。 */
      logf("no-target -> rescan%s", (cmd == 0) ? " (warm)" : "");
      esp_ble_addr_type_t rt = BLE_ADDR_TYPE_PUBLIC;
      /* ★ 3.06：兜底补扫同样 3 秒窗口（原来 2 秒）。
         ★ 3.07：4 秒 + 100% 占空比 —— 这是最后一次「把车找回来」的机会。
         ★ 3.44：预热 2 秒（顺带把地址类型从广播里重新读一遍，手填 MAC 的类型错
         也能在这一步自愈）。 */
      if (probeAddr(want, rt, (cmd == 0) ? 2 : 4)) {
        addr[0] = want;
        atyp[0] = rt;
        nc = 1;
      } else if (g_wantSeen) {
        addr[0] = String(g_wantAddr);   // 真身命中：连广播活地址
        atyp[0] = (esp_ble_addr_type_t)g_wantType;
        nc = 1;
      }
    }
    /* ★ v2.73：目标定下来之后把它的广播名记下来（只看广播表，不当场再扫）。
       下次重连地址变了也不要紧 —— 名字跟着新地址重记一次。 */
    if (nc > 0) {
      for (int k = 0; k < g_foundCount; k++) {
        if (!addr[0].equalsIgnoreCase(g_foundAddr[k])) continue;
        if (g_foundName[k][0]) pubSet(g_pubCarName, sizeof(g_pubCarName), g_foundName[k]);
        break;
      }
    }

    if (nc == 0) {
      /* ★ v2.09：删掉 v2.01 的「没配 carMac 时挑有名字的最强设备去连」兜底。
         2026-12-06 1954 日志（其他用户车钥匙）：全量刷机擦了 NVS，carMac 为空，
         扫描没认出车机，这条兜底先后抓了旁边两台陌生设备（乱码中文名手机 /
         PTX_F1SW），legacy-no-ver 两连败，删 bond 时还把已认证的真手机踹下线两次。
         第一次认车改由 App 自动补推 carMac（3.26.178 连接即补推）+ 真身识别解决，
         固件不再赌「信号最强的带名字设备就是车机」。 */
      g_detail = (want.length() >= 17) ? "no-target" : "no-carmac";
      logf("scan no target: want=%s found=%d", want.c_str(), g_foundCount);
        return BLE_JOB_NO_DEVICE;
      }

    uint32_t tAll = millis();
    for (int ci = 0; ci < nc && !cli; ci++) {
      // 连错设备时单次可能要等 30 秒，总时长封顶，别让页面看起来像死了
      if (ci > 0 && millis() - tAll > 40000) { g_detail += " timeout"; break; }
      /* ★ 3.44：预热允许试第二台候选（以前固定只试第一台，而第一台往往就是
         刚扫到的陌生设备/媒体蓝牙，一次撞空这条预热就整条作废）。
         上限两台 + 6 秒：候选都是刚扫到的，正常情况下 1 秒内就该连上。 */
      if (cmd == 0 && ci > 0) {
        if (ci > 1) break;
        if (millis() - tAll > 6000) break;
      }
      String d;
      BLEClient* c;
      if (cmd == 0) {
        /* 预热只按扫描到的地址类型连（不换类型再去撞 30 秒）；
           失败就换下一台候选，不再整条作废。 */
        c = connectOne(addr[ci], atyp[ci]);
        if (!c) {
          g_detail = "warm-conn";
          logf("warm conn miss %s t%d", addr[ci].c_str(), (int)atyp[ci]);
          continue;
        }
      } else {
        /* v2.03：类型是刚扫描出来的，只按它连一次。换另一种类型再撞 30 秒
           只会把「人在车门口」的几秒继续烧掉。 */
        c = connectAddr(addr[ci], atyp[ci], d, false);
        if (!c) { if (g_detail.length()) g_detail += " "; g_detail += d; continue; }
      }
      anyConn = true;
      // ★ getServices() 每次调用都会清空并重建服务对象，所以一台设备只取一次，
      //   特征与 GATT 导出都从这一份里拿；取两次会让先拿到的指针变成野指针。
      std::map<std::string, BLERemoteService*>* sm = c->getServices();
      BLERemoteCharacteristic* ww = pickChar(sm, true, g_cfg.writeUuid);
      if (!ww) { if (g_detail.length()) g_detail += " "; g_detail += "no-write"; closeClient(c); continue; }
      cli = c;
      svcs = sm;
      w = ww;
      n = pickChar(sm, false, g_cfg.notifyUuid);
      lastAddrSet(addr[ci]);
      usedType = atyp[ci];
    }

    if (!cli) {
      if (g_detail.length() == 0) g_detail = "no-dev";
      return anyConn ? BLE_JOB_NO_CHAR : BLE_JOB_CONNECT_FAIL;
    }

    /* ★ v2.01：缓存**不再在「连上」时写**，只在认证成功后写。
       实测事故：carMac 为空时扫描兜底连了手机，连上立刻把手机地址写进 caddr，
       之后每条指令都 fast 盲连手机，老钥匙认证永远 legacy-no-ver。
       认证成功 = 对端确实是车，这时候写才可信。 */
    logf("conn %s %lums", g_lastAddr.c_str(), (unsigned long)(millis() - tJob));
    bcSet(BC_CONNECTED);
  bcMark(BC_SRC_BLE, BCB_CONN);

    dumpGatt(svcs);
  }

  // ★ 新建立的连接必须订阅 notify —— 车机的随机数、认证应答、控车回执全走 notify。
  //   v1.5 把这段放进了「扫描分支」，走缓存地址直连（fast）时没订阅，
  //   表现就是四个槽位全部 no-rand（车机其实回了，只是我们没在听）。
  //   复用的连接已经订阅过，重复注册会收到重复回调，所以只在 !reused 时做。
  if (!reused) {
    if (!n) {
      g_detail = "no-notify";
      closeClient(cli);      // 这条是新连的，得关；keep 里那条跟它无关
      return BLE_JOB_NO_CHAR;
    }
    n->registerForNotify(onNotify);
    vTaskDelay(pdMS_TO_TICKS(120));
    logf("notify %s %lums", g_lastAddr.c_str(), (unsigned long)(millis() - tJob));
    /* ★ 3.19：不在这里放慢。后面的随机数/认证/发帧/等回执才是最容易
       被 500ms 拖死的一段（1729 日志里认证帧两次都没等到回音）——
       快档一直保持到整笔 job 结束，由 bleTask 调 bleCarFastDone()。 */
    bcSet(BC_NOTIFY);
  bcMark(BC_SRC_BLE, BCB_NOTIFY);
  }

  // ══════════════════════════════════════════════════════════════
  // 老钥匙分流（TEA/DH）—— 与下方 DK 的 D6/D8 + AES-CMAC 完全独立。
  // 整段处理后提前返回，DK 路径一行不动，避免两套状态机互相污染。
  // ══════════════════════════════════════════════════════════════
  if (cfgLegacy()) {
    if (!cfgHasLegacyCred()) {
      keepDrop();
      if (!reused) closeClient(cli);
      g_detail = "legacy-no-cred";
      logf("legacy no-cred");
      return BLE_JOB_NO_KEY;
    }
    uint32_t tL = millis();
    // 8 秒内同一条连接：复用已认证的 TEA 会话密钥，跳过整轮握手
    if (forceAuth || !(reused && g_legacyKeyOk && (millis() - g_kAuthMs < KEEP_HOT_MS))) {
      g_legacyKeyOk = false;
      if (!legacyAuthenticate(w, g_legacyKey, g_detail)) {
        keepDrop();
        if (!reused) closeClient(cli);
        return BLE_JOB_AUTH_FAIL;
      }
      cfgSetCachedAddr(g_lastAddr, (uint8_t)usedType);
      /* ★ v2.09：认证成功 = 对端确实是我们的车。把真身（want=云端权威值）
         一并落盘，下次 BLE5 车换了广播地址，缓存校验按真身放行。 */
      if (want.length() >= 17) { cfgSetCachedIdentity(want); g_kId = want; }
      g_legacyKeyOk = true;
      tmsMark(TMS_CAR_AUTH);   // ★ 3.05：老钥匙 TEA 认证通过
      g_kAuthMs = millis();
      if (!g_kSessSince) g_kSessSince = millis();   // ★ v2.39：老钥匙的会话建立时刻
      logf("legacy auth %lums", (unsigned long)(millis() - tL));
    }

    int res = -1;
    // 预热任务（cmd==0）：只把连接和 TEA 会话备好，不发车控帧
    if (cmd == 0) {
      g_kCli = cli; g_kW = w; g_kN = n; g_kAddr = g_lastAddr;
      g_kLast = millis(); g_kAuthMs = millis();
      g_detail = "legacy prewarm";
      if (cmd || forceAuth) logf("legacy prewarm %lums", (unsigned long)(millis() - tJob));
      return BLE_JOB_OK;
    }
    bool ok = legacyControl(cmd, w, g_legacyKey, &res);
    if (res >= 0) {
      g_ackRes = (uint8_t)res; g_ackCmd = cmd; g_ackMs = millis();
      if (g_ackCmd == BYD_CMD_LOCK && g_ackRes == 1) g_lockAckMs = g_ackMs;
    }
    g_detail = String(ok ? "legacy ok r" : "legacy ctrl r") + String(res);
    g_kCli = cli; g_kW = w; g_kN = n; g_kAddr = g_lastAddr;
    g_kLast = millis(); g_kAuthMs = millis();
    logf("legacy done %lums %s", (unsigned long)(millis() - tJob), g_detail.c_str());
    if (ok) return BLE_JOB_OK;
    return (res < 0) ? BLE_JOB_NO_ACK : BLE_JOB_ACK_FAIL;
  }
  // ═══════════════════ 老钥匙分流结束 ═══════════════════

  uint8_t dkey[16];
  if (!cfgDkeyBytes(dkey)) {
    /* v1.42：没配钥匙时，新连上的这条也要关掉，否则它会一直挂着占射频
       （以前只 keepDrop 旧的，新连接直接漏了）。 */
    keepDrop();
    if (!reused) closeClient(cli);
    return BLE_JOB_NO_KEY;
  }

  BydSession s;
  int keyNo = g_cfg.keyNumber & 0xFF;
  bool authed = false;
  uint32_t tHs = millis();

  // 刚认证过（8 秒内、同一条连接）：直接拿旧会话发货，整轮握手都省掉
  if (reused && g_kSessOk && !forceAuth && (millis() - g_kAuthMs < KEEP_HOT_MS)) {
    s = g_kSess;
    authed = true;
    logf("session hot %lums", (unsigned long)(millis() - tJob));
  }

  if (!authed) {
    clearRx();
    uint8_t wk[7];
    bydBuildWake(wk);
    bcSet(BC_WAKE_SENT);
  bcMark(BC_SRC_BLE, BCB_WAKE);
    writeFrame(w, wk, 7);
    vTaskDelay(pdMS_TO_TICKS(160));
    clearRx();

    // keyNo 候选：先用手上的值，再 0/1/2/3 逐个试。
    // 车机上这把钥匙的槽位号和 App 里存的不一致时，车机会回 keyState=0 且随机数全 FF，
    // 死守一个槽位就会一直"认证失败"，原厂也是靠换槽位自愈的。
    int stored = g_cfg.keyNumber & 0xFF;
    int kn[5];
    int nk = 0;
    kn[nk++] = stored;
    for (int t = 0; t < 4; t++)
      if (t != stored) kn[nk++] = t;

    uint8_t pl[16];
    bool anyRandom = false;
    /* ★ v2.03：连续几个槽位「完全没有回音」。
       槽位不对时车机一定会回随机数（只是 ks=0），所以纯静音不是槽位问题，
       是唤醒帧没进去/链路已经睡了。以前会挨个试满 4 个槽位、每槽 1.8 秒，
       把一次失败拖到 9 秒多（15:29 日志 80.4 那段）。连续两个静音就收手。 */
    int silentSlots = 0;

    for (int ci = 0; ci < nk && !authed; ci++) {
      int k = kn[ci];

      uint8_t appRnd[8];
      for (int t = 0; t < 8; t++) appRnd[t] = (uint8_t)esp_random();
      uint8_t rf[20];
      bydBuildRandom(rf, appRnd, (uint8_t)k);

      clearRx();
      if (!w->canWrite() && !w->canWriteNoResponse()) { g_detail = "write-fail"; continue; }
      writeFrame(w, rf, 20);

      uint8_t carRnd[8], ks = 0xFF;
      bool got = false;
      bcSet(BC_WAIT_RAND);
  bcMark(BC_SRC_BLE, BCB_WAIT_RAND);
      uint32_t t0 = millis();
      uint32_t nextResend = 700;    // 原厂在没收到应答时也会把 AppRnd 再发一遍（最多两遍）
      while (millis() - t0 < 1800) {
        if (waitFrame(pl, 200)) {
          if (bydParse(pl, 16, carRnd, &authOk, &ks) == 1) { got = true; break; }
        }
        if (!got && nextResend <= 1400 && millis() - t0 >= nextResend) {
          writeFrame(w, rf, 20);
          nextResend += 700;
        }
      }
      if (!got) {
        g_detail = "no-rand k" + String(k);
        logf("no-rand k%d %lums", k, (unsigned long)(millis() - tHs));
        if (!anyRandom && ++silentSlots >= 2) {
          logf("no-rand x%d -> abort (link silent)", silentSlots);
          break;
        }
        continue;
      }
      anyRandom = true;
      silentSlots = 0;
      bcSet(BC_RAND);
  bcMark(BC_SRC_BLE, BCB_RAND);
      logf("rand k%d ks=%d %lums", k, (int)ks, (unsigned long)(millis() - tHs));
      // 槽位不对：车机会立刻回 keyState=0，隔 200ms 再换下一个槽位（同一条连接复用）
      if (ks != 1) {
        g_detail = "ks=" + String((int)ks) + " k" + String(k);
        vTaskDelay(pdMS_TO_TICKS(200));
        continue;
      }

      BydSession ns;
      bydSessionClear(ns);
      bydMakeSession(ns, dkey, appRnd, carRnd);

      uint8_t af[20];
      bydBuildAuth(ns, af);
      clearRx();
      writeFrame(w, af, 20);

      uint8_t res = 0xFF;
      bool ok = false;
      t0 = millis();
      while (millis() - t0 < 3000) {
        if (waitFrame(pl, 320)) {
          if (bydParse(pl, 16, nullptr, &authOk, &ks) == 2) { ok = authOk; res = pl[2]; break; }
        }
      }
      if (!ok) {
        g_detail = "auth=" + String((int)res) + " k" + String(k);
        vTaskDelay(pdMS_TO_TICKS(200));
        continue;
      }

      s = ns;
      keyNo = k;
      authed = true;
      tmsMark(TMS_CAR_AUTH);   // ★ 3.05：与车机握手认证通过
      bcSet(BC_AUTH_OK);
  bcMark(BC_SRC_BLE, BCB_AUTH_OK);
      /* ★ v2.01：认证成功才记地址（见扫描分支里那段注释）。 */
      cfgSetCachedAddr(g_lastAddr, (uint8_t)usedType);
      /* ★ v2.09：认证成功 = 对端确实是我们的车。把真身（want=云端权威值）
         一并落盘，下次 BLE5 车换了广播地址，缓存校验按真身放行。 */
      if (want.length() >= 17) { cfgSetCachedIdentity(want); g_kId = want; }
      logf("auth ok k%d %lums", k, (unsigned long)(millis() - tHs));
    }

    if (!authed) {
      if (g_detail.length() == 0) g_detail = "auth-fail";
      keepDrop();
      if (!reused) closeClient(cli);   // v1.42：新连接没进 keep，必须自己关
      return anyRandom ? BLE_JOB_AUTH_FAIL : BLE_JOB_HANDSHAKE_FAIL;
    }
  }

  // ── 预热任务：只把连接和会话备好，不发控车帧，留着给下一条指令复用 ──
  if (cmd == 0) {
    g_kCli = cli;
    g_kW = w;
    g_kN = n;
    g_kAddr = g_lastAddr;
    g_kSess = s;
    g_kSessOk = true;
    g_kAuthMs = millis();
    if (!g_kSessSince) g_kSessSince = millis();   // 会话建立时刻：只在链路上第一次成功时写
    g_kLast = millis();
    if (cmd || forceAuth) logf("prewarm ok %lums", (unsigned long)(millis() - tJob));
    return BLE_JOB_OK;
  }

  g_detail = "ok k" + String(keyNo);

  /* ════ v1.42：控车帧的「确认发送」═════════════════════════════════
     用户 2026-12-02：指令的发送必须要可靠。

     写特征用的是「无应答写」，底层把包塞进 controller 就返回 —— 丢没丢、
     车机收没收到，这一层根本不知道。旧代码写一次就开始等 600ms 回执，
     等不到只记一笔「没回执」，帧就这么没了：
       · 锁车链里「熄火 / 关窗」丢一帧，用户完全看不出来（车没熄火、窗没关）；
       · 解锁帧丢了会重试（那条有专门的重试），其它步骤没有。

     现在改成：一帧发出去 → 等 0x24 回执（回显必须对得上这条指令）→
     900ms 内没等到就重发同一帧，最多 3 次。控车帧全部幂等（锁/解锁/熄火/
     空调/关窗/闪灯），重发不会造成二次动作。
     回显对不上的 0x24 是**上一条**的晚到回执，丢掉继续等，不能算到这条头上。 */
  vTaskDelay(pdMS_TO_TICKS(60));
  bool acked = false;
  uint8_t ackRes = 0xFF, ackEcho = 0;
  uint8_t sends = 0;
  uint8_t pl2[16];
  for (sends = 1; sends <= 3 && !acked; sends++) {
    uint8_t cf[20];
    bydBuildCmd(s, cmd, cf);          // 每次重发都是新序号，不是原帧重放
    writeFrame(w, cf, 20);
    if (sends == 1) {
      tmsMark(TMS_TX); tmMarkTx();  // ★ 3.05/3.28：控车帧首次写出（重发不刷新）
      /* ★★★ 3.43：示波器竖线画在「真正写出这一帧」的时刻。
         3.30~3.42 画在 proxNoteLockSent/proxNoteUnlockSent，也就是**排链那拍**：
         排了链但第一帧还没写、手机又连回来被撤销（PLAN leave cancel），
         或者链路根本起不来，竖线照样画出来 —— 用户看到「没发指令却有线」。
         现在只在 writeFrame 之后打点，且只有锁/解锁这两种帧，重发不补线。 */
      if (cmd == BYD_CMD_LOCK || cmd == BYD_CMD_UNLOCK)
        rtrFenceEvent(cmd == BYD_CMD_LOCK, rssiMed());
    }
    bcSet(BC_CMD_SENT);
    bcMark(BC_SRC_BLE, BCB_CMD_SENT);
    logf("cmd 0x%02X sent #%u %lums", cmd, (unsigned)sends,
         (unsigned long)(millis() - tJob));

    uint32_t t0 = millis();
    /* ★ 3.35：回执窗按真机回执时延给足。
       12-13 19:31 日志实测：0x05 首次写出在 83ms，车机回执 2.06 秒才到。
       旧窗口固定 900ms < 2.06s ⇒ 第一帧明明送到了，却因为没等到回执就重发 #2
       ⇒ 车连续执行两次解锁（用户看到的「刷完之后解锁两次」）。
       首发给 3000ms（2.06s + 余量），重发 1200ms。 */
    const uint32_t win = (sends == 1) ? 3000 : 1200;
    while (millis() - t0 < win) {
      if (!waitFrame(pl2, 150)) continue;
      if (bydParse(pl2, 16, nullptr, &authOk, nullptr) != 3) continue;
      /* 0x24 布局（真机实证）：payload[0]=0x24 [1]=0xE5 [2]=指令回显 [3]=结果 */
      uint8_t echo = pl2[2];
      if (echo != 0 && echo != cmd) {
        logf("ack other echo=0x%02X (wait 0x%02X)", (unsigned)echo, (unsigned)cmd);
        continue;
      }
      acked = true;
      ackEcho = echo;
      ackRes = pl2[3];
      tmsMark(TMS_ACK);        // ★ 3.05：车机回执到了（不管结果码）
      tmMarkAck();             // ★ 3.28：补进上一条耗时记录
      g_ackEcho = ackEcho;
      g_ackRes  = ackRes;
      g_ackCmd  = cmd;
      g_ackMs   = millis();
      if (g_ackCmd == BYD_CMD_LOCK && g_ackRes == 1) g_lockAckMs = g_ackMs;
      bcSet(BC_ACK);
      bcMark(BC_SRC_BLE, BCB_ACK_GOT);
      logf("ack cmd=0x%02X echo=0x%02X res=%u #%u +%lums", cmd,
           (unsigned)g_ackEcho, (unsigned)g_ackRes, (unsigned)sends,
           (unsigned long)(millis() - t0));
      break;
    }
    if (!acked) vTaskDelay(pdMS_TO_TICKS(120));
  }
  if (!acked) {
    /* 3 次都没回执。这条帧大概率没进车机 —— 把结果报成失败，
       让 planTick 按「这一步失败」再补一次（每条指令最多补一次）。
       注意：这里**不动** g_ack*，否则会把上一条的回执冒充成本条的。 */
    g_detail = "ok k" + String(keyNo) + " noack";
    logf("cmd 0x%02X no ack after %u sends", cmd, (unsigned)(sends - 1));
    if (reused) {
      /* 复用的会话连着却完全不回执 ⇒ 车机那边可能已经把会话作废了。
         丢掉会话，下一步会重新握手（同一根链路，不用重连）。 */
      g_kSessOk = false;
      logAdd("no ack on hot session -> reauth next");
    }
  } else {
    g_detail = "ok k" + String(keyNo);
  }

  // 不断链：留下给下一条指令复用（20 秒内再操作就是纯发帧）
  g_kCli = cli;
  g_kW = w;
  g_kN = n;
  g_kAddr = g_lastAddr;
  g_kSess = s;
  if (acked || !reused) g_kSessOk = true;   // 无回执的复用会话保持作废，等下一步重新握手
  if (!g_kSessSince) g_kSessSince = millis();
  g_kAuthMs = millis();
  g_kLast = millis();
  bcSet(BC_DONE);
  bcMark(BC_SRC_BLE, BCB_DONE);
  logf("done %lums ack=%d", (unsigned long)(millis() - tJob), acked ? 1 : 0);
  return acked ? (ackRes == 1 ? BLE_JOB_OK : BLE_JOB_ACK_FAIL) : BLE_JOB_NO_ACK;
}

static void drainAcks();      // 定义在下面
static void keepTick();       // 定义在下面

static void bleTask(void* arg) {
  BleJob job;
  for (;;) {
    /* ★ v1.46：OTA 独占。挂起时不扫描、不连车机，并且把已有连接放掉。
       这一条必须在取队列之前判 —— 否则 OTA 命令入队期间还会去连一次车机，
       正好撞在手机上刷固件的那几十秒里。 */
    if (g_suspend) {
      if (g_kCli) keepDrop();
      if (g_q) xQueueReset(g_q);
      g_busy = false;
      vTaskDelay(pdMS_TO_TICKS(200));
      bcLiveTick(1);
      continue;
    }
    /* ★ v1.33：不再永久阻塞 —— 每 0.5 秒醒一次跳心跳。
       空闲时心跳照跳（说明这条任务健康）；真堵在 BLE 调用里时心跳就停，
       主循环那条卡死看门狗据此判断「是蓝牙任务卡了」。 */
    if (xQueueReceive(g_q, &job, pdMS_TO_TICKS(500)) == pdTRUE) {
      uint32_t tDeq = millis();
      g_busy = true;                 // v1.42：出队即在忙（等令牌也算），上层别当空闲
      /* v1.42：控车和网页扫描互斥（workTake）。拿不到令牌就等着 ——
         绝不允许两路同时动 controller，那正是「偶发连不上 / 偶发丢帧」。 */
      if (!workTake(12000)) {
        if (job.cmd != 0) {
          g_lastCmd = job.cmd;
          g_lastRes = BLE_JOB_TIMEOUT;
          g_lastMs = millis();
          g_lastId = job.id;
          pubSet(g_pubDetail, sizeof(g_pubDetail), "rf-busy");
          logAdd("job skipped: rf busy");
        }
        g_busy = false;
      } else {
        uint8_t cmd = job.cmd;
        /* ★ 3.33：排队证据。queued = 提交到出队；cs = 等射频令牌。
           锁车这种「人已走远」的场景，这两段任一段过长都要能一眼看出来。 */
        if (cmd) {
          logf("job 0x%02X queued=%lums cs=%lums", cmd,
               (unsigned long)(millis() - job.atMs),
               (unsigned long)(millis() - tDeq));
        }
        uint8_t r = doJob(cmd);
        /* ★ 3.19：整笔 job 结束（成功/失败/超时都要走这里）才把车机间隔放回
           500ms。3.16 是在 notify 订阅完成时放的，结果加密和认证跑在 500ms 上，
           1729 日志里两次认证帧全丢、白换三个槽位、20 秒后自己断链。 */
        bleCarFastDone();
        pubSet(g_pubDetail, sizeof(g_pubDetail), g_detail.c_str());   // v1.38
        if (cmd != 0) {              // cmd=0 是后台预热，别覆盖「最近一次指令」
          g_lastCmd = cmd;
          g_lastRes = r;
          g_lastMs = millis();
          g_lastId = job.id;   // 这一笔的真实编号，不是全局当前值
          CKP("[BLE] job=%u cmd=0x%02X res=%u\n", (unsigned)job.id, cmd, r);
          logf("job cmd=0x%02X res=%u %s", cmd, r, g_detail.c_str());
        } else {
          /* v1.47：预热跑完要清排队标志，失败记冷却 —— 否则 WARM 每拍都会再排一条。
             ★ 3.44：失败不再「排下一轮」，只记时刻并保留 tries 计数；
             成功才把 tries 清零（下一次仍是事件触发，不是定时器）。 */
          g_warmPend = false;
          if (r != BLE_JOB_OK) {
            g_warmFailMs = millis();
            logf("warm fail res=%u tries=%u/%u %s", (unsigned)r,
                 (unsigned)g_warmTries, (unsigned)WARM_MAX_TRIES, g_detail.c_str());
          } else {
            g_warmFailMs = 0;
            g_warmTries = 0;
          }
          g_detail = "";
        }
        g_busy = false;
        keepTick();
        workGive();
      }
    } else if (workTake(0)) {
      keepTick();       // 空闲拍：维护连接（断开检测、闲置回收、晚到回执）
      workGive();
    }
    bcLiveTick(1);   // v1.33：蓝牙任务心跳
  }
}

void bleBegin() {
  g_streamMux = xSemaphoreCreateMutex();
  g_pubMux = xSemaphoreCreateMutex();      // v1.42：快照锁（替代关中断）
  g_q = xQueueCreate(6, sizeof(BleJob));

  BLEDevice::init("CarKeyLink");
  /* ★ v1.19：64 → 517。配置特征现在要一次读出「判定状态 + 最近 10 条决策」，
     默认 MTU 23 一次只给 20 字节，读十次才能拼出一行。517 是 BLE 规范上限，
     手机端也 requestMtu(517)；谈不下来就退到手机给的值，不影响 HID。 */
  BLEDevice::setMTU(517);

  /* ★ v1.29：8192 → 16384。
     这条任务全程在做「BLE 客户端 + AES + 一堆 String 拼接」，8192 字节在
     Arduino 的 BLE 客户端里偏紧：一次服务发现会临时压不少栈，再叠一层
     logf 的 80 字节格式化和 String 临时对象，很容易踩到栈顶。
     栈溢出在 ESP32 上的表现就是 PANIC（boot reason=4），而且现场看不出原因。
     加 8KB 换「不再因为这个崩」，代价只是常驻内存多 8KB。 */
  xTaskCreatePinnedToCore(bleTask, "blejob", 16384, nullptr, 1, nullptr, 0);
  CKPL("[BLE] ready");
}

/* ── 车机状态帧：v1.41 起一律不解析 ────────────────────────────────
   2026-12-02 用户口径：「取消订阅通道 不做车况判定」。
   车机连上之后会 1~2Hz 推 0x23/0x26/0x27/0x28/0x32/0x36 这些状态帧，
   以前用 0x23 的门位/刹车位做「拉门上电」「刹车上电」「锁车完成确认」。
   现在这些功能全部删掉，状态帧到手直接丢，连日志也不打 ——
   留着解析只会多一条误判来源，也白占蓝牙任务的栈和堆。 */

// 空闲时把流里剩下的帧读掉，专抓「发完之后才到」的控车回执。
// 车机的 0x24 有时比我们等的 600ms 更晚，不抓就会误判成「没回执」，
// 结果是明明锁上了还补发一次（幂等，但白烧一次射频）。
static void drainAcks() {
  uint8_t pl[16];
  int guard = 0;
  bool authOk = false;
  while (guard++ < 8 && extractFrame(pl)) {
    if (bydParse(pl, 16, nullptr, &authOk, nullptr) == 3) {
      /* v1.27：同上面的偏移 —— payload[2]=回显、payload[3]=结果。
         以前这里写死 g_lastCmd 当归属，晚到的 0x16 回执会被算到 0x05 头上。 */
      g_ackEcho = pl[2];
      g_ackRes  = pl[3];
      g_ackCmd  = g_ackEcho ? g_ackEcho : g_lastCmd;
      g_ackMs   = millis();
      if (g_ackCmd == BYD_CMD_LOCK && g_ackRes == 1) g_lockAckMs = g_ackMs;
      logf("ack(late) echo=0x%02X res=%u", (unsigned)g_ackEcho, (unsigned)g_ackRes);
    }
    // v1.41：状态帧不再解析（拉门/刹车上电、车况确认都已删除），直接丢。
  }
}

/* ★ v1.42：连接的维护（断开检测 / 闲置回收 / 晚到回执）只在 blejob 里做，
   而且必须持有 work 令牌 —— 它和 doJob、网页扫描三者互斥，谁也不会
   在别人手里把 g_kCli delete 掉。主循环不再碰这个指针。 */
/* ★ v2.33（用户 2026-12-07「保持长连接保持的到底是什么」）：
   这一版把开关的真语义补齐。之前 v2.30/v2.31 只做到「不主动断开」，
   而会话密钥本地 8 秒（KEEP_HOT_MS）就判过期 —— 18:04 的日志里
   88.3s 复用了连接，却还是要 rand+auth 各 0.3/0.5 秒，界面却写着
   「认证不会掉」，功能与描述不符。现在：
     · 会话到期前 2.5 秒自动跑一条 cmd=0 续认证（命中热会话时只是刷新
       时间戳，不发帧、不占射频）；
     · 链路真断了（车机踢、走远）且手机还在旁边，后台自动重连，15 秒冷却；
   两条都只在开关打开时生效，判定层一行未动。 */
static uint32_t g_holdRenewAt = 0;

/* ★ v2.37（用户 2026-12-07「为什么要判定人在旁边」）：
   保持长连接的语义改成「无条件保持」——只要开关打开，车机链路就一直维持，
   不再看手机在不在旁边。
   以前的写法是 `cfgLinkHold() && hidConnected()`：人一走远手机一断，
   设备就不许重连；等用户再走到车边，手机连上后才开始扫描/连接/服务发现
   （1.3 秒起）+ 老钥匙 TEA 握手（1.5~5 秒），这一整段全压在「人已经站在
   车门前」的那几秒里 = 罚站。链路该在没人的时候就续上，不是等人来了才建。
   断开后的重连用 1/2/4/8 秒退避（原来是固定 15 秒冷却，太钝）；
   连上一次就清零，下次断开重新从 1 秒起，避免拖着一个「已经恢复过」的长间隔。 */
static uint32_t g_holdBackoffMs = 1000;
static uint32_t g_holdNextTryMs = 0;

/* ★ v2.34（用户 2026-12-07「用户需要挪车，能不能手动断开」）：
   手动断开 = 把车机那条链路放掉，并把「自动重连/自动续期」一起停一段。
   官方 App 的遥控泊车、本地遥控都要占车机唯一的那个连接名额，
   设备一直挂着，官方 App 就连不进去。暂停到期自动恢复，不用手动记忆。
   ★ 3.42：状态变量已挪到 doJob 之前（预热也要看它）。 */

/* 剩余秒（0 = 没暂停） */
uint32_t bleLinkPauseLeft() {
  if (!pauseActive()) return 0;
  return (g_linkPauseUntil - millis() + 999) / 1000;
}

static void keepTick() {
  /* ★★★ v2.41：OTA 期间整条车机链路维护停摆。
     以前 g_suspend 只挡住了「发帧」（doJob）和 bleReleaseLink，keepTick
     没挡 —— OTA 传片时后台还在扫描/重连车机，射频被抢光，App 那边
     一片 133 接着对端终止。这是「OTA 直接失败」的真凶之一。 */
  if (g_suspend) return;
  /* ★ v2.41：手机那条链路还在走 SMP（没加密完）时不去扫车机 ——
     扫描会把 SMP 饿死，enc 落不了地，8 秒宽限一到手机就被「kick unenc」，
     表现是链路几秒一断。车机重连晚这一拍毫无代价（下一拍再看）。
     ★★★ 3.41（12-14 现场 26.37s 上锁）：判离之后就不能再让路。
     那条记录：跌破阈值 +0.97 → 判离成立 +6.00 → 加密完成 +18.64 →
     车机连上 +20.32 → 认证通过 +23.94 → 发出指令 +26.37。
     也就是说人已经走开，手机在边界又回连了一次、SMP 磨了 12.6 秒，
     这 12.6 秒里 keepTick 每拍都在这里 return，车机链路连碰都没碰。
     已判离（rssiAway）时锁车是唯一任务：车机该连就连，手机那条加密
     慢就让它慢，锁完再收拾。 */
  /* ★★★ 3.49：PAUSE 让位优先于一切 —— 必须放在 hidAnyUnenc 门之前。
     （3.51：恢复 3.48 的「有作业/预热待办时不抢断」guard —— 3.49 去掉后，
     让位期若正排着预热/排队作业，keepTick 每拍把刚建的链路 drop 掉，
     作业重连→再被 drop 的循环会持续拉高射频。让位只放空闲链路。） */
  if (g_linkPauseUntil) {
    if (pauseActive()) {
      if (g_kCli && !g_busy && !g_warmPend &&
          (!g_q || uxQueueMessagesWaiting(g_q) == 0)) {
        keepDrop();
        if (!g_pauseDropped) logf("pause drop u=%lus", (unsigned long)bleLinkPauseLeft());
        g_pauseDropped = true;
      }
      return;
    }
    g_linkPauseUntil = 0;
    g_pauseDropped = false;
    logAdd("pause end");
  }
  /* ★ 3.54：车机在「设备页手动断开」禁连名单里 —— 不自动重连、不预热、不续期。
     名单随下一条控制指令解除（见 blectl.cpp）。 */
  bool carBlk = carTargetBlocked();
  if (hidAnyUnenc() && !rssiAway()) return;
  /* ★ v2.96：手机链路不在了 → 下一次连上重新备一次会话（见 g_warmPhoneArmed）。
     ★ 3.44：熔断计数也一起清零 —— 「每条手机链路最多撞 3 次」的边界就在这。 */
  if (!hidPhoneConnected()) {
    if (!g_warmPhoneArmed) logf("warm rearm (phone gone, tries=%u)", (unsigned)g_warmTries);
    g_warmPhoneArmed = true;
    g_warmTries = 0;
    g_warmTryAt = 0;
  }
  if (!g_kCli) {
    g_kLinked = false;
    /* ★ v2.37：无条件保持。只看开关 + 有没有凭据，不看手机在不在旁边。
       没有 dkey 也没有老钥匙密码时不去撞（撞也认证不过，只会白占射频）。 */
    bool hasCred = cfgLegacy() || cfgHasKey();
    /* ★★★ v2.96：不开长连接 —— 手机链路一建好（已加密、不是车机、没判离）
       就先排一条 cmd=0 把车机链路 + 会话备好。这条与下面的 hold 分支互斥，
       也不会等「稳定时间」：稳定计时照跑，认证在它里面并行完成。 */
    if (!cfgLinkHold() && hasCred && !carBlk && g_warmPhoneArmed && !g_warmPend && !g_busy &&
        hidPhoneConnected() && !rssiAway() &&
        warmRetryOk() &&
        (!g_q || uxQueueMessagesWaiting(g_q) == 0)) {
      bleCarPrio(15000);      // ★ 3.44：与 bleWarmNow 同口径（这条以前没给 100% 占空比）
      if (bleSubmit(0, nullptr)) {
        g_warmPhoneArmed = false;
        g_warmPhoneAt = millis();
        g_warmTryAt = millis();
        if (g_warmTries < 250) g_warmTries++;
        logf("phone warm #%u", (unsigned)g_warmTries);
      }
    }
    if (cfgLinkHold() && hasCred && !carBlk && !g_warmPend && !g_busy &&
        (int32_t)(millis() - g_holdNextTryMs) >= 0) {
      if (bleSubmit(0, nullptr)) {
        g_warmPend = true;
        g_holdNextTryMs = millis() + g_holdBackoffMs;
        if (g_holdBackoffMs < 8000) g_holdBackoffMs *= 2;
        logAdd("hold reconnect");
      } else {
        g_holdNextTryMs = millis() + 1000;   // 队列满：一秒后再说
      }
    }
    return;
  }
  bool up = g_kCli->isConnected();
  g_kLinked = up;
  if (up) g_holdBackoffMs = 1000;    // 链路在：退避归零
  if (!up) {
    /* 车机那一侧断的（本地主动断都会先打 drop/keep idle close 等标记）。
       idle 时长能直接分辨：几十秒整点 = 车机侧空闲策略；发完帧 1~2 秒 = 别的。 */
    logf("keep gone idle=%lums", (unsigned long)(millis() - g_kLast));
    logAdd("keep gone -> drop");
    keepDrop();
    g_holdNextTryMs = millis() + g_holdBackoffMs;   // 断链立即进入退避计时
    return;
  }
  drainAcks();
  /* ★ v2.31（用户 2026-12-07「保持长连接为什么无效」）：这里是**真正断开的地方**。
     v2.30 只在 keepUsable() 里加了 !cfgLinkHold()，但 keepUsable 只有「要发帧」时才被调用；
     空闲时每拍跑的是本函数，8 秒一到照样 keepDrop() —— 开关打开后链路还是 8 秒断，
     等于完全没生效。v2.30 的日志里照样能搜到 keep idle close 就是这个原因。 */
  if (cfgLinkHold()) {
    /* ★ v2.39：**不再做后台周期性真认证**。
       v2.33 写的那套「每 25 秒强制 rand/认证一次」，日志里从来没跑过
       （`if (!authed)` 是死条件：authed 在握手成功时已被置真，所以时间戳一直是 0，
       since 又退回去用被续期刷新的 g_kAuthMs，永远到不了 25 秒）。而这一段
       150 秒里链路一秒没断、也没有任何认证动作 —— 说明会话是随链路存活的，
       后台重认证本来就不需要。
       用户的判断是对的：反复认证会被车机当成异常，触发防盗、连广播都停。
       所以这里只保留一条：轻量续期（8 秒窗口剩 2.5 秒就排 cmd=0 命中 session hot），
       本地时间戳连续，任何时刻用户发帧都是热会话，零射频开销。
       真握手只发生在三种情况：首次建链、链路重建、上一条热会话无回执（noack）。 */
    if (!carBlk && !g_warmPend && !g_busy && millis() - g_holdRenewAt > 2000) {
      /* ★ v2.33：老钥匙用的是 g_legacyKeyOk，不是 g_kSessOk。 */
      bool sessOk = cfgLegacy() ? g_legacyKeyOk : g_kSessOk;
      uint32_t since = millis() - g_kAuthMs;
      if (!sessOk && millis() - g_warmFailMs > 15000) {
        /* 会话被车机作废（上一条热会话 noack）：走一次真握手救回来，15 秒冷却。 */
        g_authForce = true;
        if (bleSubmit(0, nullptr)) {
          g_warmPend = true;
          g_holdRenewAt = millis();
          logAdd("hold reauth");
        } else {
          g_authForce = false;
        }
      } else if (sessOk && since + 2500 >= KEEP_HOT_MS) {
        if (bleSubmit(0, nullptr)) {
          g_warmPend = true;
          g_holdRenewAt = millis();
        }
      }
    }
    return;   // 开关打开：永不空闲回收
  }
  /* ★★★ 3.39（12-13「手机和 ESP32 中间老断，立马又连上，触发锁车解锁重复动作」）
     ─────────────────────────────────────────────────────────────────────
     现场日志 20:05：每 15 秒一条 keep idle close，紧跟 100ms 内
       phone gone EE:F6 17s r=0x16 / 80:5F 18s / 7C:18 16s
     三条链路全部「本地主机终止」，2.5 秒后一起自动回连 —— 一轮 20 秒，
     判离窗 2 秒每次都够格。所以空闲回收只在「手机链路真的不在」时做。
     人还在旁边时车机链路保着（这就是 v2.96 预热的意义：热会话直接发帧），
     人一走手机先掉，下面那支立刻开始按 15 秒收尾，名额照样还回去。
     掉链那一下必须补满整窗：锁车链（判离 + 发帧 + 回执）要落在保活窗内。 */
  {
    static bool phoneOnLast = false;
    static uint32_t holdLogAt = 0;
    bool phoneOn = hidPhoneConnected();
    if (phoneOn != phoneOnLast) {
      phoneOnLast = phoneOn;
      g_kLast = millis();
      logAdd(phoneOn ? "keep hold (phone on)" : "keep hold end (phone off)");
    }
    if (phoneOn) {
      if ((uint32_t)(millis() - holdLogAt) >= 60000) {
        holdLogAt = millis();
        logf("keep hold idle=%lums", (unsigned long)(millis() - g_kLast));
      }
      return;
    }
  }
  if (millis() - g_kLast > keepIdleMs()) {
    /* ★ v2.06：删掉「手机还连着就续期」。
       那一条会让窗口永远不到期 —— 只要人在车边，车机链路就永远不断，
       等于长期占着车机的连接名额（官方 App 抢不到）。
       ★ 3.39：这条按现在的口径收回一半 —— 续期只在「手机链路在」时成立，
       手机不在时照收（3.39 上面那段）。 */
    logAdd("keep idle close");
    keepDrop();
  }
}

/* ★ v1.46：暂停/恢复车机链路（OTA 独占用）。置位后 bleTask 断连并清队列，
   主循环不再读流；复位后下一拍自动恢复扫描/连接。 */
void bleSuspend(bool on) {
  g_suspend = on;
  logf("ble suspend=%d", on ? 1 : 0);
}

void bleLoop() {
  /* ★ 3.16：建链窗口的快档要赶在 blejob 的服务发现开始前后各发一笔，
     所以放在任何提前 return 之前 —— 它只是一次 GAP 请求，不读流、不碰队列。 */
  carItvTick();
  /* WiFi 升级期间整条车机链路停摆（进升级前先 bleSuspend(true)）。
     不断开的话，车机那条 central 链路会和手机 OTA 抢时隙，分片必丢。 */
  if (g_suspend) return;
  /* v1.42：主循环只负责「把晚到的 0x24 回执读进记录」。
     连接的生命周期全交给 blejob 的 keepTick（见上面那段）。
     以前这里直接 g_kCli->isConnected()，而 blejob 可能同一时刻刚 delete 它 ——
     和 v1.38 修的悬空 peerDevice 是同一类问题，只是没堵这条路径。

     ★ 但**正在跑的任务、或队列里还有任务**时绝对不能读流：
       取帧是「取出即消费」，主循环把这一帧读走，doJob 的等待循环就再也看不到了
       —— 于是「明明回了回执」被判成无回执，重发三次、再被上层补发一次。
       这就是「同一件事做了两遍」的来路。 */
  if (g_busy) return;
  if (g_q && uxQueueMessagesWaiting(g_q) > 0) return;
  drainAcks();
}

/* ★ v1.47：预热回来了，但触发条件换了。
   v1.45 删掉它是因为「WiFi 一连上就预热」往往发生在人刚停好车、判定最敏感的
   那几秒，扫广播 1~2 秒把手机链路的采样挤没了。现在两个前提都变了：
     ① WiFi 已经整块删除，射频只剩 BLE，挤占问题不存在；
     ② 触发点改成「人走进预警外圈（-78）」——那一拍之前已经攒够样本，
        而之后到门口还有 2~4 秒，正好拿来做连接+服务发现+握手。
   仍然只排一条：g_warmPend 由 blejob 跑完清掉；失败后 15 秒冷却。 */
/* v1.56：预热已删除（判定不再有「外圈预警」这一拍）。
   ARRIVE 之后直接连车机，代价是每次多 1.2~1.5 秒建链 + 认证。

   ★ v1.99：恢复「用完就丢」的调用入口（v1.62 之后没人再调它）。
   为什么 v1.62 当时不敢调：链一结束就断，100ms 内车机和手机两条链路同毫秒
   gone（r=0x16 本地主动断），手机一掉 5 秒判 LEAVE 锁车，回连又解锁，成循环。
   那一版同时做了两件事：① 不再主动断 ② closeClient 先只发 GATTC close。
   现在只把 ② 留着、把 ① 拿回来 —— 先只走 GATTC close，不再补 GAP 断开那一刀，
   理论上不会落到手机身上（两条链路的 conn_id 不是一个，gattc_if 更是分开的）。
   到底会不会连坐，交给 main.cpp 的判定保护窗去实测：断了手机没回来就自动降级。 */
bool bleReleaseLink() {
  if (g_suspend) return false;
  if (g_busy) return false;                        // 正在发帧，别抢
  if (g_q && uxQueueMessagesWaiting(g_q) > 0) return false;
  if (!g_kCli) return false;                       // 本来就没连，不算「断了一条」
  if (!workTake(0)) return false;                  // 拿不到令牌就不动
  bool had = (g_kCli != nullptr);
  keepDrop();
  workGive();
  return had;
}

/* ★ v2.34（用户 2026-12-07）：手动断开 / 恢复车机链路。
   断开：置暂停标志，真正的 keepDrop 由 keepTick 在持令牌时执行（不抢任务）。
   恢复：清暂停 + 立刻排一条 cmd=0（强制真认证），让链路马上热回来。 */
bool bleLinkPause(uint32_t sec) {
  if (sec == 0) { bleLinkResume(); return true; }
  if (sec > 3600) sec = 3600;
  bool had = (g_kCli != nullptr);
  uint32_t until = millis() + sec * 1000UL;
  if (until == 0) until = 1;
  g_linkPauseUntil = until;
  g_pauseDropped = false;
  logf("link pause %us", (unsigned)sec);
  return had;
}

void bleLinkResume() {
  bool was = (g_linkPauseUntil != 0);
  g_linkPauseUntil = 0;
  g_pauseDropped = false;
  if (was) logAdd("link resume");
  /* 这是用户明确要求建链，不看「保持长连接」开关；已经有链路就只补认证。 */
  if (!g_busy && !g_warmPend && !g_kCli) {
    g_authForce = true;
    if (bleSubmit(0, nullptr)) {
      g_warmPend = true;
      g_holdRenewAt = millis();
    } else {
      g_authForce = false;
    }
  }
}

// 预热：预警触发后后台把 BLE 连接和会话备好，
// 人走到门边时直接发帧（0.4s），而不是从头连 + 握手（1.5s）。
bool bleSubmit(uint8_t cmd, uint32_t* jobIdOut) {
  // 不再因为 g_busy 直接拒绝：预热/上一条指令还在跑时，把这条排进队列，
  // 否则用户点在预热窗口里点解锁会直接看到「提交失败」。
  if (!g_q) return false;
  g_jobSeq++;
  if (jobIdOut) *jobIdOut = g_jobSeq;
  BleJob j = {cmd, g_jobSeq, millis()};
  return xQueueSend(g_q, &j, 0) == pdTRUE;
}

/* ★★★ 3.07：立刻排一条「先连车机」的预热，不进后台拍的等待。
   调用点：手机链路加密完成（人已到跟前）、ARRIVE 判定。
   条件与 keepTick 的 warm 分支同源，避免重复排、避免空撞射频。 */
bool bleWarmNow() {
  if (g_suspend || g_q == nullptr) return false;
  if (pauseActive()) return false;                 // ★ 3.42：让位期不预热
  if (g_busy || g_warmPend) return false;
  if (g_kCli) return false;                        // 车机链已经在手上
  if (!(cfgLegacy() || cfgHasKey())) return false; // 没凭据别撞
  if (!warmRetryOk()) return false;                // ★ 3.44：重入保护/熔断，不做定时重排
  if (uxQueueMessagesWaiting(g_q) != 0) return false;
  bleCarPrio(15000);
  if (!bleSubmit(0, nullptr)) return false;
  g_warmPend = true;
  g_warmPhoneArmed = false;
  g_warmPhoneAt = millis();
  g_warmTryAt = millis();
  if (g_warmTries < 250) g_warmTries++;
  logf("phone warm now #%u", (unsigned)g_warmTries);
  return true;
}

String bleScanDevices(uint32_t ms) {
  /* v1.42：扫描也要令牌。以前只查 g_busy，而 g_busy 的「查-置」不是原子的：
     网页刚查完、blejob 正好出队置位，两路就同时在动 controller
     —— 扫描把连接踢了、控车帧发到一半，谁也说不清。 */
  if (!workTake(300)) return "[]";
  keepDrop();          // 扫描和保持中的连接会抢 controller，先放掉
  g_busy = true;
  g_foundCount = 0;

  BLEScan* scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(&g_scanCb, true);
  scan->setActiveScan(true);
  scan->setInterval(100);
  /* ★ 3.08：有链路在加密就别抢射频（手动扫设备时也一样）。 */
  scan->setWindow(hidAnyUnenc() ? 40 : 80);
  scan->start(ms / 1000, false);

  String j = "[";
  for (int i = 0; i < g_foundCount; i++) {
    if (i) j += ",";
    j += "{\"addr\":\"" + String(g_foundAddr[i]) + "\",\"rssi\":" + String(g_foundRssi[i]) +
         ",\"name\":\"" + String(g_foundName[i]) + "\"}";
  }
  j += "]";
  g_busy = false;
  workGive();          // v1.42：令牌一定要还，否则控车任务会被卡住
  return j;
}

bool bleBusy() { return g_busy; }

bool bleLinked() { return g_kLinked; }
/* ★ v2.96：预热状态 —— 0=没备，1=正在备（排队/建链/握手），2=已备好（热会话）。 */
uint8_t bleWarmState() {
  if (g_warmPend) return 1;
  if (g_kLinked) return 2;
  return 0;
}
uint32_t bleWarmPhoneAt() { return g_warmPhoneAt; }
uint32_t bleLastJobId() { return g_lastId; }
uint8_t bleLastResult() { return g_lastRes; }
uint8_t bleLastAckRes() { return g_ackRes; }
uint8_t bleLastAckCmd() { return g_ackCmd; }
uint8_t bleLastAckEcho() { return g_ackEcho; }
uint32_t bleLastAckMs() { return g_ackMs; }
/* ★ v2.42：锁车回执锁存时刻（0 = 从没收到过锁车 res=1）。 */
uint32_t bleLockAckMs() { return g_lockAckMs; }
/* v1.38：以下都是「读快照」，不再把 blejob 正在改写的 String 直接交出去 */
void bleLastAddrInto(char* out, size_t cap) {
  if (!out || cap == 0) return;
  pubGet(out, cap, g_pubAddr);
}
String bleLastDetail() {
  char t[64];
  pubGet(t, sizeof(t), g_pubDetail);
  return String(t);
}

String bleStatusJson() {
  String j = "{";
  j += "\"busy\":" + String(g_busy ? "true" : "false") + ",";
  j += "\"lastCmd\":" + String(g_lastCmd) + ",";
  j += "\"lastRes\":" + String(g_lastRes) + ",";
  j += "\"lastMs\":" + String(g_lastMs) + ",";
  j += "\"lastAgo\":" + String(g_lastMs ? (millis() - g_lastMs) / 1000 : 0) + ",";
  {
    char a20[20], d64[64], r128[128];
    pubGet(a20, sizeof(a20), g_pubAddr);
    pubGet(d64, sizeof(d64), g_pubDetail);
    pubGet(r128, sizeof(r128), g_pubRx);
    j += "\"addr\":\"" + String(a20) + "\",";
    {
      char cn[28];
      pubGet(cn, sizeof(cn), g_pubCarName);
      j += "\"name\":\"" + String(cn) + "\",";
    }
    j += "\"detail\":\"" + String(d64) + "\",";
    j += "\"rx\":\"" + String(r128) + "\",";
  }
  j += "\"drop\":" + String((unsigned)g_rxDropCnt) + ",";
  /* hasKey 的语义是「本机有没有可用的钥匙材料」。老钥匙车没有 dkey，
     有蓝牙密码 + 手机号就够 —— 这里统一成同一口径，免得界面把老钥匙车
     误报成「未配钥匙」。 */
  j += "\"hasKey\":" + String((cfgLegacy() ? cfgHasLegacyCred() : cfgHasKey()) ? "true" : "false");
  /* ★ v2.33（用户 2026-12-07「把新老钥匙已认证显示出来」）：
     · linked = 与车机的链路在不在
     · auth   = 会话是不是已经认证过（DK 看 g_kSessOk，老钥匙看 g_legacyKeyOk）
     · fam    = dk / legacy，界面上「已认证」四个字对两套钥匙含义不同，别混着报 */
  bool linked = bleLinked();
  bool authOk2 = cfgLegacy() ? (linked && g_legacyKeyOk) : (linked && g_kSessOk);
  j += ",\"linked\":" + String(linked ? "true" : "false");
  j += ",\"auth\":" + String(authOk2 ? "true" : "false");
  j += ",\"fam\":\"" + String(cfgLegacy() ? "legacy" : "dk") + "\"";
  /* ★ v2.96：warm = 连接即预热的状态（0 没备 / 1 正在备 / 2 已备好），
     warmAt = 这次预热排队的时刻（0=本次开机还没预过）。 */
  j += ",\"warm\":" + String((unsigned)bleWarmState());
  j += ",\"warmAt\":" + String((unsigned long)bleWarmPhoneAt());
  /* ★ v2.34：把「保持长连接」的真值和「手动断开还剩多久」也吐出来，
     界面不用再猜 —— 以前开关状态、认证年龄、暂停剩余都只能靠行为推断。 */
  j += ",\"hold\":" + String(cfgLinkHold() ? "true" : "false");
  j += ",\"pause\":" + String((unsigned long)bleLinkPauseLeft());
  /* ★ v2.39：sess = 会话已经连续保持了多久（秒）。以前这里是「距上次会话动作」，
     轻量续期每 5.5 秒刷一次，界面上的数字 0→5→0 循环，看着像每 4 秒断一次。 */
  j += ",\"sess\":" + String(authOk2 && g_kSessSince ? (unsigned long)((millis() - g_kSessSince) / 1000) : 0UL);
  j += "}";
  return j;
}
