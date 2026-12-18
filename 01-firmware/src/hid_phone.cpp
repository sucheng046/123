#include "hid_phone.h"
#include "logmac.h"
#include "authwin.h"
#include "ble_key.h"
#include "cfg.h"
#include "logbuf.h"
#include "prox.h"
#include "blectl.h"
#include "plan.h"
#include "away.h"
#include "rpa.h"
#include "tmstage.h"

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include <BLEHIDDevice.h>
#include <BLESecurity.h>
#include <esp_gap_ble_api.h>
#include <esp_bt.h>

// ── 为什么是键盘 ──────────────────────────────────────────────
// 手机系统只对「输入设备」做强制自动回连：键盘、鼠标、手写笔、耳机。
// 其中只有 HID（键盘/鼠标）走 BLE GATT，并且允许第三方设备自己实现。
// 耳机是经典蓝牙（S3 没有 Classic），手表是普通 GATT 外设（系统不会主动连）。
// 所以这里伪装成一把标准 BLE 键盘：配对一次，之后走近就自动连，不用掏手机。

// 标准键盘报告描述符（Report ID 1，8 字节：修饰键 + 保留 + 6 键位）
static const uint8_t kReportMap[] = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x01,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00,
    0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
    0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01,
    0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03,
    0x91, 0x01,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65,
    0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
    0xC0};

/* ★★★ v2.14（用户 2026-12-06）：HID 形态可选 —— 键盘 / 鼠标 / 手柄。
   「键盘会干扰用户输入」这个担心是对的：个别安卓机型会弹「物理键盘已连接」，
   也有把空报告解释成按键的先例。三种形态都只发「全 0 / 中立」报告，不产生
   任何真实输入；区别只是手机把它归到哪一类设备，从而影响系统保活、回连和 UI。

   共同点：都用 report id = 1，都由 inputReport(1) 发；绑定/加密/信任/RSSI
   逻辑一行没动。切换只在开机建描述符时生效（HID 服务只在 hidBegin 建一次）。

   选型代价（写在这里，免得以后又忘）：
     · 键盘：iOS/安卓都会系统级自动回连；缺点是极少数机型有输入法/按键提示。
     · 鼠标：安卓支持，iOS 走「辅助触控」；如果用户开了 AssistiveTouch 会出光标。
     · 手柄：iOS 13+ 才认通用 HID 手柄；前台游戏会抢输入、部分机型弹游戏助手。
   默认仍是键盘。 */
static const uint8_t kReportMapMouse[] = {
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x85, 0x01,
    0x09, 0x01, 0xA1, 0x00,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00,
    0x25, 0x01, 0x95, 0x03, 0x75, 0x01, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x05, 0x81, 0x01,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38,
    0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x03, 0x81, 0x06,
    0xC0, 0xC0};

static const uint8_t kReportMapPad[] = {
    0x05, 0x01, 0x09, 0x05, 0xA1, 0x01, 0x85, 0x01,
    /* 16 个按键，1 bit 一个 = 2 字节 */
    0x05, 0x09, 0x19, 0x01, 0x29, 0x10, 0x15, 0x00,
    0x25, 0x01, 0x75, 0x01, 0x95, 0x10, 0x81, 0x02,
    /* X / Y / Z / Rz，-127..127，0 = 回中 */
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x32, 0x09, 0x35,
    0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x04, 0x81, 0x02,
    /* 帽子开关 0..7，带 null 状态（0x0F = 回中） */
    0x09, 0x39, 0x15, 0x00, 0x25, 0x07, 0x35, 0x00, 0x46, 0x3B, 0x01,
    0x65, 0x14, 0x75, 0x04, 0x95, 0x01, 0x81, 0x42,
    0x65, 0x00, 0x75, 0x04, 0x95, 0x01, 0x81, 0x03,
    0xC0};

/* 三种形态的「什么都没发生」报告。手柄必须显式给帽子位 0x0F（null），
   全 0 会被解释成「帽子在正上方」，等于一直按着上。 */
static const uint8_t kNoKeyMouse[4] = {0, 0, 0, 0};
static const uint8_t kNoKeyPad[7] = {0, 0, 0, 0, 0, 0, 0x0F};

/* ★ v2.16：本次开机实际建的 HID 形态（0键盘/1鼠标/2手柄）。
   和 NVS 里的 cfgHidMode() 一起回给 App —— 两个不一样就是「写了没重启」。 */
static uint8_t g_runMode = 0;

static BLEServer* g_srv = nullptr;
static BLEHIDDevice* g_hid = nullptr;
static BLEAdvertising* g_adv = nullptr;
/* ★ v1.20：键盘 input report 的句柄要留下。
   以前 `g_hid->inputReport(1);` 的返回值被直接丢掉，于是这 8 个字节
   **永远是未初始化的**（库只 createCharacteristic，从不 setValue）。 */
static BLECharacteristic* g_inReport = nullptr;

// 「没有按键」的那 8 个字节：修饰键 0 + 保留 0 + 6 个键位 0。
static const uint8_t kNoKey[8] = {0, 0, 0, 0, 0, 0, 0, 0};

// ── 配置通道（2026-11-30）────────────────────────────────────────────
//
// 为什么要有它：热点默认关闭（待机电流），App 的「同步到车钥匙」就没了入口。
// 这条特征让 App 先用已经连着的那根蓝牙链路说一句「开热点」，再切 WiFi 去推参数。
// 不开热点的时候这条特征什么也不占 —— 它不走射频常开，只是 GATT 表里多两行。
#define CFG_SVC_UUID  "4259C001-4155-544F-E0A9-E50E24DCCA9E"
#define CFG_CHR_UUID  "4259C002-4155-544F-E0A9-E50E24DCCA9E"

static BLEService* g_cfgSvc = nullptr;
static BLECharacteristic* g_cfgChr = nullptr;
static BLE2902* g_cfg2902 = nullptr;      // ★ v3.11：实时推送订阅开关
static uint16_t g_cfgCid = 0xFFFF;        // ★ v3.11：配置通道所在链路（取 MTU 用）
static uint32_t g_pushMs = 0, g_pushH = 0, g_pushP = 0, g_pushS = 0;

class CfgWriteCb : public BLECharacteristicCallbacks {
  /* ★ v1.49：必须带 conn_id 的版本 —— 控制通道要按「这条链路是不是可信手机」
     放行，没有来源就无从判断。库的默认实现会转调无参版本，这里直接覆盖。 */
  void onWrite(BLECharacteristic* c, esp_ble_gatts_cb_param_t* param) override {
    bcMark(BC_SRC_BTC, BCT_CFG_WRITE);
    bcHwmAuto(2);
    hidCfgTouch();          // v2.04：配置通道活动 → 6 秒内保持 30ms
    /* ★★★ v1.46：这里不再是「开热点」的一条命令，而是整条控制通道
       （状态 / 日志 / 配置 / HID / 白名单）。回调跑在 btc_task，
       栈只有 3072 字节 —— 只把字节原样交给 blectl，解析全在主循环做。

       ★★★ v2.21：**不许再 `std::string sv = c->getValue()`**。
       那是一次完整的字符串拷贝（堆分配 + char_traits::copy），而这条回调
       进过来只剩 ~408 字节栈；崩溃现场 a0 正好落在
       `std::char_traits<char>::copy` 上（0x420BB31D），excv=FFFFFFFF。
       param->write.value/len 是协议栈给的原始缓冲区，零拷贝。 */
    const uint8_t* p = param ? param->write.value : nullptr;
    size_t n = param ? (size_t)param->write.len : 0;
    uint16_t cid = param ? param->write.conn_id : 0xFFFF;
    if (cid != 0xFFFF) g_cfgCid = cid;   // ★ v3.11：记住配置通道链路
    if (!p || !n) return;
    bctlOnWrite(p, n, cid);
    bcHwmNow(2);            // v3.00：返回前必测（旧 bcHwmAuto 有 1 秒节流，进门那次刚记过，这次会被吃掉）
  }

  /* 读这条特征 = 读响应片。没有待取响应时返回判定状态文本（旧行为，
     手机上的波形和台账继续用）。拷贝缓冲是静态的，不占协议栈栈空间。 */
  void onRead(BLECharacteristic* c, esp_ble_gatts_cb_param_t* param) override {
    bcMark(BC_SRC_BTC, BCT_CFG_READ);
    bcHwmAuto(2);
    hidCfgTouch();          // v2.04：读也一样（配置页每 3 秒读一次状态）
    static char rbuf[BCTL_CHUNK + 8];
    uint16_t cid = param ? param->read.conn_id : 0xFFFF;
    if (cid != 0xFFFF) g_cfgCid = cid;   // ★ v3.11
    size_t n = bctlOnRead(rbuf, sizeof(rbuf), cid);
    c->setValue((uint8_t*)rbuf, n);
    /* ★ v3.00：这里才是这条路径的最深点（bctlOnRead + setValue 的 memmove 都回来了）。
       以前只在进门测一次，日志里的 cfgRd=632 是门口余量，不是谷底。 */
    bcHwmNow(2);
  }
};

static volatile bool g_on = true;       // 页面开关
static volatile int g_links = 0;        // 累计建立连接次数（诊断）
static volatile uint32_t g_discMs = 0;
/* ★ v2.42：最近一次手机链路断开的原因码与时刻。
   prox 判定要用它区分「人真的走出范围（0x08 连接超时）」和「对端主动断（0x16/0x13）」：
   前者从「最后一次收到包」起算，后者从断开那一刻起算。 */
static volatile uint8_t  g_lastGoneReason = 0xFF;
static volatile uint32_t g_lastGoneMs = 0;
static volatile uint32_t g_advMs = 0;
static volatile uint32_t g_advTryMs = 0;
static volatile uint32_t g_advFail = 0;  // 广播启动失败次数（诊断）
static bool g_advCfg = false;
static volatile bool g_advOn = false;    // 我们认为在广播
static volatile bool g_advOk = false;    // controller 确认在广播（ADV_START_COMPLETE 成功）

/* ── v1.64：断开后的快播窗口（iPhone 回连）────────────────────────
   手机断链后最先几十秒决定它能不能自己回来。iPhone 的重连是「扫到就立刻连」，
   第一轮没扫到就进入指数退避（30s → 1min → 更久），人走到车前只能手动去
   设置里点一下 —— 这就是「连过一次，之后必须手动」。100ms 广播在退避后的
   一次扫描窗口里经常整轮扫不到；断开后先打 30 秒 30ms 的快播，把这第一轮
   变成高命中，后面再回 100ms。平均多 1~2mA，只在刚断开那 30 秒。 */
#define ADV_ITV_FAST   0x030    // 48 × 0.625ms = 30ms
#define ADV_ITV_SLOW   0x0A0    // 160 × 0.625ms = 100ms
#define ADV_FAST_MS    30000UL
static volatile uint16_t g_advItv = ADV_ITV_SLOW;
static volatile uint32_t g_advFastUntil = 0;
static volatile uint32_t g_kickUnenc = 0;   // 被「未加密超时」规则踢掉的次数（诊断）

/* ── v1.63：蓝牙控制器 modem sleep ───────────────────────────────
   现状：框架 sdkconfig 里 `# CONFIG_BT_CTRL_MODEM_SLEEP is not set`，
   `BT_CONTROLLER_INIT_CONFIG_DEFAULT()` 展开出来就是
     sleep_mode  = 0（不睡）
     sleep_clock = 0（没时钟）
   协议栈一启动就把「不睡」固化进控制器，之后谁也改不了 —— 那 15~18mA 就这么白烧着。
   好消息：libbt.a 里的 esp_bt_sleep_enable() 是完整实现（静态分析确认：
   先查 controller 状态，再问 btdm_controller_get_sleep_mode，最后 enable），
   controller 端 btdm_controller_get_sleep_mode / enable_sleep 也都在。
   所以只要在 init 之前把配置改成 sleep_mode=1 + 主晶振，就能正常开睡，
   不需要重编任何库（见 hidBtPreInit）。
   返回 ESP_OK 才算 controller 认了；到底有没有真睡，看 is_sleeping() 的抽样。 */
static int      g_slpRet = -1;        // esp_bt_sleep_enable() 返回码，-1 = 没调过
static bool     g_slpOn  = false;
static uint16_t g_slpN   = 0;         // 抽样次数（500ms 一次）
static uint16_t g_slpHit = 0;         // 其中 is_sleeping() 为真的次数
static uint32_t g_slpLogAt = 0;
static uint32_t g_slpFailBase = 0;    // 打开睡眠时的 advFail 基准

/* ★★★ v1.63：在协议栈启动【之前】把 controller 配置成允许 modem sleep。
   为什么必须在这之前：esp_bt_controller_config_t 在 init 那一刻就固化进控制器。
   arduino 的 btStart() 对「已 INITED」的状态只做 enable、不会重新 init，
   所以这里先自己 init 成 sleep_mode=1 + 主晶振，btStart 之后直接接管。
   init 失败就回退默认配置 —— 绝不能因为省电把蓝牙搞起不来。 */
/* ★ 3.53-c3e：C3 板载 32.768kHz 晶振（C3 SuperMini 接在 XTAL_32K_P/N = GPIO0/1）。
   为什么要用它：蓝牙 modem sleep（sleep_mode=1）睡下去要靠一个低频时钟定时醒来，
   内部 RC（136kHz）又费电又不准；外接 32k 晶振时控制器才能用 EXT_32K_XTAL 计时，
   睡眠电流最低、醒来时刻最准。
   IDF 4.4 的 esp_bt_controller_init 里有一道硬检查：sleep_clock 选 EXT_32K_XTAL
   时如果 rtc_clk_slow_freq_get() 不是 RTC_SLOW_FREQ_32K_XTAL，会静默退回主晶振
   并置 no_light_sleep —— 所以必须先把 RTC 慢时钟切过去。
   操作分两步（降低开机阻塞）：
     1) setup 一开头 hidClk32kStart()：rtc_clk_32k_enable(true) 只打开振荡器，
        后面初始化 + 回环延时顺便让它起振；
     2) hidBtPreInit() 里 hidClk32kSelect()：rtc_clk_cal(RTC_CAL_32K_XTAL, 512)
        量周期（Q13.19 µs；32.768kHz = 30.5176µs ≈ 16000000，允许 ±5%），
        量到了才切 RTC_SLOW_FREQ_32K_XTAL；量不到（板上没晶振/没起振）就保持
        内部 RC + 主晶振，绝不让蓝牙起不来。 */
#if defined(CARKEY_BOARD_C3)
#include <soc/rtc.h>

static bool     s_xtal32k = false;
static uint32_t s_xtalCal = 0;

void hidClk32kStart() {
  rtc_clk_32k_enable(true);
}

static bool hidClk32kSelect() {
  if (s_xtal32k) return true;
  if (!rtc_clk_32k_enabled()) rtc_clk_32k_enable(true);
  uint32_t cal = 0;
  for (int i = 0; i < 10; i++) {
    uint32_t v = rtc_clk_cal(RTC_CAL_32K_XTAL, 512);
    if (v >= 15200000UL && v <= 16800000UL) { cal = v; break; }
    delay(30);
  }
  if (!cal) { s_xtalCal = 0; s_xtal32k = false; return false; }
  rtc_clk_slow_freq_set(RTC_SLOW_FREQ_32K_XTAL);
  s_xtalCal = cal;
  s_xtal32k = (rtc_clk_slow_freq_get() == RTC_SLOW_FREQ_32K_XTAL);
  return s_xtal32k;
}
#else
static uint32_t s_xtalCal = 0;
void hidClk32kStart() {}
static bool hidClk32kSelect() { return false; }
#endif

void hidBtPreInit() {
  if (esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_IDLE) return;
  esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  cfg.sleep_mode  = ESP_BT_SLEEP_MODE_1;
  cfg.sleep_clock = ESP_BT_SLEEP_CLOCK_MAIN_XTAL;
  /* ★ 3.53-c3e：C3 校准通过 32k 晶振就改用它当睡眠时钟 */
  bool use32k = hidClk32kSelect();
  if (use32k) cfg.sleep_clock = ESP_BT_SLEEP_CLOCK_EXT_32K_XTAL;
  /* ★ v3.13（豆包线）：控制器活动上限走运行时配置项。sdkconfig 编译期默认
     BLE_MAX_ACT=6（连接+广播+扫描合计），而 6 设备场景 = 7 条连接 + 广播 +
     扫描 = 9 个活动；默认 6 会在第 7 个活动处挤爆。ble_max_act 是 init 时
     读的配置字段（新控制器按它分配池），这里抬到 10 留余量。 */
  cfg.ble_max_act = 10;
  esp_err_t e = esp_bt_controller_init(&cfg);
  if (e != ESP_OK) {
    esp_bt_controller_config_t d = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    d.ble_max_act = 10;
    esp_bt_controller_init(&d);
    logf("bt cfg sleep fail=%d fallback", (int)e);
  } else if (use32k) {
    logf("bt cfg sleep=1 clk=32k-xtal cal=%u act=10", (unsigned)s_xtalCal);
  } else {
#if defined(CARKEY_BOARD_C3)
    logf("bt cfg sleep=1 clk=main-xtal(32k cal=%u) act=10", (unsigned)s_xtalCal);
#else
    logf("bt cfg sleep=1 clk=xtal act=10");
#endif
  }
}

/* 协议栈起来之后调一次（hidBegin 末尾）。 */
static void hidSleepBegin() {
  if (g_slpRet >= 0) return;
  g_slpRet = (int)esp_bt_sleep_enable();
  g_slpOn  = (g_slpRet == 0);
  g_slpFailBase = g_advFail;
  logf("bt slp en=%d sleeping=%d", g_slpRet, (int)esp_bt_controller_is_sleeping());
}

/* 主循环 500ms 一拍里跑：抽样统计 + 广播失败时自动退回不睡。 */
static void hidSleepTick() {
  if (g_slpRet < 0 || !g_slpOn) return;
  g_slpN++;
  if (esp_bt_controller_is_sleeping()) g_slpHit++;
  /* 广播连续起不来 = 睡眠把射频卡住了。宁可多耗电也不能失联，直接关掉。 */
  if (g_advFail - g_slpFailBase >= 3) {
    esp_bt_sleep_disable();
    g_slpOn = false;
    logf("bt slp off advFail=%u", (unsigned)g_advFail);
    return;
  }
  uint32_t now = millis();
  if (!g_slpLogAt) g_slpLogAt = now + 60000;
  if (now >= g_slpLogAt) {
    /* ★ 3.56：把「睡眠命中率 + 此刻链路/广播档位」放一起打，一分钟一条。
       0.09W↔0.18W 跳变时，对时间点看 itv（快档 30ms=24）就知道是不是链路被顶在快档。 */
    logf("bt slp %u/%u now=%d adv=0x%X itv=%ums peers=%d",
         (unsigned)g_slpHit, (unsigned)g_slpN, (int)esp_bt_controller_is_sleeping(),
         (unsigned)g_advItv, (unsigned)hidItvMs(), hidPeerCount());
    g_slpHit = 0;
    g_slpN = 0;
    g_slpLogAt = now + 60000;   // 3.56：由 10 分钟改成 1 分钟，便于对照功率计
  }
}

/* ── v1.60：手机链路的连接间隔按需切换 ──────────────────────────────
   空闲 1500ms，App 一说话立刻切 30ms，20 秒没动静再回 1500ms。
   这条链路平时只用来「证明手机还在」，每秒 30 次空包纯烧电；
   但 App 读一次状态 700 多字节、分好几片，1500ms 一片要六七秒，必须有快档。 */
#define LINK_ITV_SLOW   400       // 400 × 1.25ms = 500ms（空闲档）
#define LINK_ITV_FAST    24       // 24 × 1.25ms =  30ms（有人用档）

/* ★★★ 3.16：把快档放回来 —— v2.99 把 FAST 也写成 400 之后，所有「切快档」
   的调用点全部变成空操作，代价在 1212-1607 的日志里量出来了：
     · App 读一次日志 = 19KB / 514B ≈ 38 片，每片 2 个连接事件 × 500ms
       → 一路 19~38 秒；状态/上车隐私那几个 JSON 也一样；
     · 车机链路每建一次，服务发现要 26 次 GATT 往返 × 500ms ≈ 13.0 秒
       （日志里 conn EE:F6 14035ms），SMP 加密还要 8.4 秒，一次解锁 17.1 秒；
     · 车机链路的连接间隔只有这个固件能提 —— 车机是 peripheral，
       它自己永远给 30~50ms 的默认档，是我们主动要 500ms 把它压慢的。
   为什么现在敢放回来：
     · v2.98 起改间隔前先 awayScanYield() 停扫描，那条「扫描与 UPDATE_CONN_PARAMS
       抢锁 → BTC_TASK spinlock assert」的触发路径已经堵掉；
     · 本次只在两个窗口里用快档，且每个窗口最多两笔（进窗口一笔、出窗口一笔），
       不像旧逻辑那样一有读写就改、一次会话改十几次；
     · 慢档仍然是默认，空闲 20 秒回 500ms 省电，行为与 v2.99 一致。
   两个窗口见 linkTick / ble_key 的建链窗口。 */
#define LINK_SUP_TOUT    600      // 600 × 10ms = 6s（规范要求 > 2×间隔）
#define LINK_IDLE_MS   20000UL    // 20 秒没有控制命令 → 回慢档
static volatile uint16_t g_itvWanted = 0;   // 0 = 本轮还没请求过
static volatile uint16_t g_itvActual = 0;   // 手机最后实际给的（1.25ms 单位）
static volatile uint32_t g_linkTouchMs = 0; // 最后一次控制命令的时刻
/* ★ v1.83：配置页持有快档。App 进页面写一条 K:fast（expiry 20s），
   每 4 秒续一次；退出页面写 K:slow 立即放开。
   为什么不让 App 用 requestConnectionPriority(HIGH)：那是 11.25ms，
   息屏撑不住会断链（3.26.126 的教训）。30ms 已经够把 480 字节/片
   的读取压到几十毫秒，且是设备主动请求、手机可以拒绝。 */
static volatile uint32_t g_linkHoldUntil = 0;   // 0 = 没持有；否则到期时刻
#define LINK_HOLD_MAX_MS 20000UL
/* ★ v2.04：配置通道「自带快档」。
   现场 2026-12-06 16:18：手机系统 HID 链路一直好好的，App 的「车钥匙」页却
   很难连上 / 连上后读不动。原因是设备和手机空闲 20 秒就把这条 ACL 打到
   1500ms 间隔；App 刚连上来要先交换 MTU、发现服务、再读 480 字节/片，
   在 1500ms 的间隔下每一步都要等一个连接事件，十几秒才凑够一次「就绪」，
   App 侧 10~15 秒的超时正好卡在边界上。
   以前只有 App 进页面后写 K:fast 才有快档 —— 但 K:fast 本身也得先连上、
   先发现服务，属于「先有鸡还是先有蛋」。
   现在改成设备侧兜底：只要配置通道有任何读写（含 MTU 协商），
   6 秒内一直保持 30ms；页面在轮询就一直快，页面关掉 6 秒后自动回 1500ms。
   回调跑在 btc_task（栈只剩两三百字节），这里只记一个 millis()，不做别的。 */
static volatile uint32_t g_cfgActMs = 0;
void hidCfgTouch() { g_cfgActMs = millis(); }

/* ★ v3.11（豆包线，2026-12-12）：配置通道实时推送。
   App 打开 = 订阅 CCCD；订阅期间设备每 100ms 看一眼状态，变了立刻推、
   没变 1 秒心跳补推（丢包自愈）。帧 = 1 字节类型 + JSON 载荷：
     0x01 判定状态文本(与读路径同格式)   0x02 prox 状态 JSON   0x03 hid 链路诊断 JSON
     类型高位置 1 (0x81/0x82/0x83) = 后续还有分片，App 拼到高位为 0 为止。
   分片上限 = 协商 MTU-4。读/写命令路径完全不变，旧 App 不订阅照旧轮询。
   连接间隔不由设备改（v2.99 记录：设备侧 UPDATE_CONN_PARAMS 是稳定 panic
   触发点）——快间隔由 App 打开时自己 requestConnectionPriority(HIGH)，
   设备只负责「有变化立刻 notify」，两者合起来才是端到端实时。 */
String hidStatusJson();
static uint32_t pushHash(const String& s) {
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < s.length(); i++) { h ^= (uint8_t)s[i]; h *= 16777619u; }
  return h;
}
static void pushFrame(uint8_t type, const String& payload) {
  if (!g_cfgChr || !g_srv) return;
  uint16_t mtu = g_srv->getPeerMTU(g_cfgCid);
  if (mtu < 23) mtu = 23;
  size_t cap = (size_t)mtu - 4;
  if (cap > 550) cap = 550;
  static char buf[560];
  size_t off = 0;
  do {
    size_t n = payload.length() - off;
    if (n > cap) n = cap;
    bool more = (off + n) < payload.length();
    buf[0] = (char)(more ? (type | 0x80) : type);
    if (n) memcpy(buf + 1, payload.c_str() + off, n);
    g_cfgChr->setValue((uint8_t*)buf, n + 1);
    g_cfgChr->notify();
    off += n;
  } while (off < payload.length());
}
static void cfgPushTick() {
  static uint32_t s_lastCheck = 0;
  uint32_t now = millis();
  if (now - s_lastCheck < 100) return;
  s_lastCheck = now;
  if (!g_cfgChr || !g_cfg2902 || !g_cfg2902->getNotifications()) return;
  g_cfgActMs = millis();                 // 订阅 = 会话活跃（不再依赖轮询续命）
  String hs = hidStatusJson();
  String ps = proxStatusJson();
  /* ★ v3.12：0x01 改推「判定状态文本」——与读路径 planStatusCached 同格式，
     App 的 devState/决策解析/示波器打点零改动直接吃推送；hid JSON 挪到 0x03
     供诊断页取链路/绑定明细。三个载荷一起哈希，任何一个变了都推。 */
  String st = String(planStatusCached());
  uint32_t hh = pushHash(hs), ph = pushHash(ps), sh = pushHash(st);
  if (hh == g_pushH && ph == g_pushP && sh == g_pushS && (now - g_pushMs) < 1000) return;
  g_pushH = hh; g_pushP = ph; g_pushS = sh; g_pushMs = now;
  pushFrame(0x01, st);
  pushFrame(0x02, ps);
  pushFrame(0x03, hs);
}
static uint32_t g_itvReqMs = 0;
// 绑定条数缓存：esp_ble_get_bond_device_num() 会往蓝牙任务队列排队，
// 在 GAP 回调里调用有卡死风险，所以只在主循环里查，回调里只读这份缓存。
static volatile int g_bondCache = 0;

/* ★★★ 3.21（12-12 1921 日志）：**地址在不在绑定表里**，而不是「本机绑过几台」。
   现场：
     [7.3] auth req 02:00:00:00:00:01 bonds=2
   绑定表两条（65:F3 手机、80:5F 车上蓝牙），EE:F6 是车机这条**没绑定**的地址。
   3.08 为了让车机 200ms 走完加密，把条件写成 `carPeer && g_bondCache > 0` ——
   等于「只要绑过任何一台，就对车机现场开 SMP」。set_encryption 对未绑定设备的
   语义就是**当场配对**（Just Works）：车机屏会弹配对框，而且这条 SMP 和同一台
   车机的 GATT 客户端（open/discover/CCCD 订阅）撞在一起，btc_task 被摁住，
   之后整个 BLE 主机不再应答 —— App 读写全无、只能断电重来；每次上电又补一次
   自动解锁，用户看到的就是「反复卡死 + 一直解锁」。
   正确条件（也是 3.08 注释里写的那个）：**这个地址自己要有一把 LTK**。
   按 5 秒节流缓存，只在主循环调用，绝不进蓝牙回调。 */
static uint8_t  g_bondBda[10][6];
static int      g_bondBdaN = -1;
static uint32_t g_bondBdaMs = 0;
static bool bondHasAddr(const uint8_t* bda) {
  uint32_t now = millis();
  if (g_bondBdaN < 0 || (uint32_t)(now - g_bondBdaMs) > 5000UL) {
    esp_ble_bond_dev_t lst[10];
    int n = g_bondCache < 10 ? g_bondCache : 10;
    g_bondBdaN = 0;
    if (n > 0 && esp_ble_get_bond_device_list(&n, lst) == ESP_OK) {
      for (int i = 0; i < n; i++) memcpy(g_bondBda[i], lst[i].bd_addr, 6);
      g_bondBdaN = n;
    }
    g_bondBdaMs = now;
  }
  for (int i = 0; i < g_bondBdaN; i++)
    if (memcmp(g_bondBda[i], bda, 6) == 0) return true;
  return false;
}

/* ★ v1.55：链路「真的在动」的证据计数。
   v1.56：读 RSSI 与 notify 保活整块删除（判定不再吃信号值），这里不再需要
   任何计数器 —— 判定只问「这条链路在不在」。 */

// ★ 每个客户端单独记一条：一台设备断开不等于人走了（之前是单个 bool，
//   家里第二台绑过的设备一断就把「在场」清掉，手机连着也照样判离开）。
/* ★ v1.68 槽位分配（旧 S3 底库 CONFIG_BT_ACL_CONNECTIONS = 4 时代的口径）：
     1 条 车机控车（ble_key 主动连）
     1 条 预留：车辆媒体蓝牙 / 车内 BLE 按钮（暂不实现，只留位）
     2 条 手机
   ★ v3.12（豆包线）：底库已重编为 9 条 ACL（主机侧 BTC/BTU 同步加大），
   目标场景 = 4 手机 + 车机 + 媒体蓝牙 = 6 设备 / 7 链路（App 手机 HID+GATT
   双 ACL）。 peer 表与手机并发硬限必须跟着底库走，否则第 5 条链路拿不到
   peer 槽 → hidConnEncrypted 恒 false → blectl 加密门把 App 读写全丢
   （「App 读不到 / 点了没反应 / N:wifi 到不了 → 热点不开」），且第 3 台
   手机起被 kick slot-full 反复踢（「反复断连接」）。
   现在：HID_MAX_PEER=8（车机1+手机4+媒体/预留1+余量2），HID_PHONE_MAX=4。 */
#define HID_MAX_PEER   8
#define HID_PHONE_MAX  4
struct HidPeer {
  uint8_t bda[6];
  bool used;
  bool enc;           // ★ 链路已用绑定密钥加密（SMP 认证通过）—— 这是「不是冒充」的唯一凭据
  bool addrOk;        // 地址等于「我的手机」（手机地址会轮换，只能当辅助线索）
  bool addrChecked;   // v1.43：地址比对已做过（比对在主循环里做，不在协议栈回调里）
  bool trusted;       // 最终可信：钉住密钥后以密钥为准，没钉住时才看地址
  bool bondedBefore;  // 连上时绑定表里已有记录（地址可能轮换，只能当线索）
  bool pairSeen;      // 这条链路上真的跑过一轮 SMP 配对（收到 KEY_EVT）
  uint8_t authMode;   // ★ v2.18：本次 AUTH_CMPL 协商出来的 auth_mode（判新/旧密钥）
  bool ltkOk;         // 本次是用「已经存在的那把绑定密钥」加密的，不是现场新配对
  bool newPair;       // 本次是现场新配对（密钥第一次生成）
  bool authPending;   // 认证刚过，等主循环查完绑定表再决定能不能信
  bool overLimit;     // v1.68：手机并发已满，等主循环断开（回调里不能调 GATTS）
  bool carMark;       // ★ v1.94：写下 W:away 签名命令的那条链路 = 车机，不是手机
  uint32_t carMs;     //   写完之后 300ms 主循环主动断开
  uint32_t authMs;
  uint8_t bondsAtConn; // 连上那一刻的绑定条数，用来判断这次有没有新增绑定
  uint32_t tryMs;     // 上次主动催加密的时间
  uint8_t tries;      // 催了几次
  /* ★ 3.21：这条地址确认没有密钥 —— 已经决定「不催」，别再每 500ms 判一次。
     只在配对窗口打开时清掉（那种情况本来就要现场配对）。 */
  bool encSkip;
  uint16_t connId;
  uint32_t connMs;
  /* ★ v2.09：RPA→真身。bda 保持本轮连接上报的原始地址（断开/LL 操作用它），
     idBda 是 IRK 解析出的真身（绑定表/日志/授权口径用它）。 */
  uint8_t idBda[6];
  bool    idOk;
  uint8_t idTry;    // 解析重试计数（IRK 可能在连接之后才捕获到）
  /* ★ v2.45：对端 RSSI（ESP32 测手机）。只在主循环 1Hz 主动问，回调里抄值。
     rssiMs = 0 表示还没读到过；-127 表示读过但控制器给不出值。 */
  int      rssi;
  uint32_t rssiMs;
  /* ★ 3.54：这条链路连进来时命中「手动断开禁连名单」——只记账、不加密、
     由主循环按地址断开；名单解除前再连上来还是断。 */
  bool blocked;
  bool blockedKick;
};
static HidPeer g_peers[HID_MAX_PEER];

/* ★★★ 3.54（用户「设备页断开，直到下次指令之前不应该连接」）：
   手动断开 = 只断目标这一台（按 MAC），并记进禁连名单。
   名单在「下一条控制指令」到达时整体清空（blectl：A:/W:/P:/H: 非 kick）；
   查询 Q:、分片读 R:、心跳 K: 与页面轮询都不算指令，不能把刚断开的又放回来。
   名单只存 MAC，最多 8 条，满了覆盖最旧一条。 */
#define HID_BLOCK_MAX 8
static uint8_t g_blkBda[HID_BLOCK_MAX][6];
static bool    g_blkUsed[HID_BLOCK_MAX];
static int     g_blkNext = 0;

bool hidConnBlocked(const uint8_t* bda) {
  if (!bda) return false;
  for (int i = 0; i < HID_BLOCK_MAX; i++)
    if (g_blkUsed[i] && memcmp(g_blkBda[i], bda, 6) == 0) return true;
  return false;
}

static int hidBlockCount() {
  int n = 0;
  for (int i = 0; i < HID_BLOCK_MAX; i++) if (g_blkUsed[i]) n++;
  return n;
}

static void hidBlockAdd(const uint8_t* bda) {
  if (!bda) return;
  for (int i = 0; i < HID_BLOCK_MAX; i++)
    if (g_blkUsed[i] && memcmp(g_blkBda[i], bda, 6) == 0) return;
  int slot = -1;
  for (int i = 0; i < HID_BLOCK_MAX; i++)
    if (!g_blkUsed[i]) { slot = i; break; }
  if (slot < 0) { slot = g_blkNext; g_blkNext = (g_blkNext + 1) % HID_BLOCK_MAX; }
  memcpy(g_blkBda[slot], bda, 6);
  g_blkUsed[slot] = true;
}

void hidBlockClear() {
  if (hidBlockCount() == 0) return;
  for (int i = 0; i < HID_BLOCK_MAX; i++) g_blkUsed[i] = false;
  g_blkNext = 0;
  logAdd("HID unblock all");
}

static HidPeer* peerFind(const uint8_t* bda) {  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && memcmp(g_peers[i].bda, bda, 6) == 0) return &g_peers[i];
  return nullptr;
}

/* ★★★ v1.86（红蓝对抗 R-HID-04）：认证回调里只有 bd_addr，没有 conn_id。
   同一台手机的两条 ACL（系统 HID + App GATT）地址完全相同，peerFind 永远
   命中第一条 —— 第二条认证成功时把「第一条」标成已加密，第二条自己反而
   还是未加密，hidConnEncrypted(connId) 于是判它没资格发命令（配置页报
   ERR:auth）；失败时又会把第一条好的链路踢掉。
   这里优先选「还没加密的那条」= 正在认证的那条；都加密过了才退回最老的。 */
static HidPeer* peerFindAuth(const uint8_t* bda) {
  HidPeer* oldest = nullptr;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& c = g_peers[i];
    if (!c.used || memcmp(c.bda, bda, 6) != 0) continue;
    if (!c.enc) return &c;
    if (!oldest || (int32_t)(c.connMs - oldest->connMs) < 0) oldest = &c;
  }
  return oldest ? oldest : peerFind(bda);
}

// ★ 只认「我的手机」：车机、家人手机都可能把 CarKeyLink 当键盘绑走。
//   不认地址的话，关掉自己手机蓝牙，车机那条链路照样给出 -60 的信号，
//   于是一直「在场」，还会按阈值来回开关锁。
static void peerToStr(const uint8_t* b, char* out, size_t cap);

static bool trustSet() { return g_bondCache > 0; }   // v2.07：授权名单就是绑定表

// ★ 没指定「我的手机」时返回 false：宁可不解锁，也不允许任何连上的设备当钥匙。
//   以前空值等于「谁都算」，等于把车钥匙交给第一个连上来的设备。
/* ★ v1.32：这条判断会在蓝牙回调里被调用（onConnect）。
   原来每次都 cfgTrustAddr() 取一个 String 再 equalsIgnoreCase —— 两次堆分配、
   一堆内联代码，全在只剩 320 字节栈的协议栈任务上跑。
   改成主循环维护一份纯 char 缓存，回调里只做一次 17 字节比较。 */
static volatile bool g_trustSetCache = false;
static char g_trustBdaCache[18] = {0};

static void refreshTrustCache() {
  String t = cfgTrustAddr();
  bool on = t.length() >= 17;
  g_trustSetCache = on;
  if (on) {
    strncpy(g_trustBdaCache, t.c_str(), 17);
    g_trustBdaCache[17] = 0;
  } else {
    g_trustBdaCache[0] = 0;
  }
}


// ★ 配对窗口：允许「现场新配对」的时间段。
//   绑定过手机之后，任何新配对都必须落在窗口里 —— 别人抄了地址在楼下重新配对，
//   不在窗口就当场断开并删掉他刚建的绑定。
//   窗口由「把这台设为我的手机」按钮打开（没连上加密链路时自动开 3 分钟）。
static volatile uint32_t g_pairUntil = 0;

/* ★★★ v2.18：窗口外不落盘。
   Just Works 下手机是 central，它想加密就会发 SMP 配对请求，协议栈没有
   "拒绝配对"的开关 —— 所以换一条路：窗口关着时把认证模式设成 SC_ONLY
   （Secure Connections、不保存密钥）。对方照样能走完配对流程，但**密钥不写
   绑定表**，手机重启/重连时必然失败，下一次连上来还是陌生设备。
   窗口开着（用户按了 BOOT）才切回 SC_BOND，配对结果才落盘。
   关窗后再保留 15 秒 bond 模式：安卓常开两条链路，第二条要补跑一次 SMP。 */
static uint32_t g_bondModeUntil = 0;
static bool g_secBond = true;
static void secApply(bool bond);          // 定义在 hidApplySecurity 旁边

static void pairTouchBondMode(uint32_t ms) {
  uint32_t t = millis() + ms;
  if (!t) t = 1;
  g_bondModeUntil = t;
}

static bool pairWindowOpen() {
  if (!g_pairUntil) return false;
  return (int32_t)(millis() - g_pairUntil) < 0;
}

/* v1.32：这个函数也会被蓝牙回调调用（认证失败 0x06 那条路），
   所以不能在这里格式化，只记下秒数，由 hidLoop 打印。 */
static volatile uint32_t g_pairWinLog = 0;

/* v1.32：给其它回调（WiFi 事件、蓝牙事件）用的「请求预热」入口。
   只写一个 bool，不碰 String，任何任务里都能安全调用。 */

void hidOpenPairWindow(uint32_t ms) {
  g_pairUntil = millis() + ms;
  if (!g_pairUntil) g_pairUntil = 1;
  g_pairWinLog = ms / 1000;
  pairTouchBondMode(ms + 15000);   // ★ v2.18：窗口期 + 15s 补配期允许落盘
  secApply(true);
}

/* ★ v1.51：窗口也能用 BOOT 键关掉（再按一次），不必等它自己走完。 */
void hidClosePairWindow() {
  g_pairUntil = 0;
  g_pairWinLog = 0;
  pairTouchBondMode(15000);        // 关窗后 15 秒再切回不落盘（补配期）
}

uint32_t hidPairWindowLeftMs() {
  if (!pairWindowOpen()) return 0;
  return (uint32_t)(g_pairUntil - millis());
}

/* ★ v1.50：有人在控制通道上敲门，但这条链路还没加密 —— 不等 1.2 秒的退避，
   下一圈主循环立刻向手机发起加密。手机是已绑定设备，拿 LTK 一加密就通了；
   没绑定就按正常配对流程走。只记 conn_id，回调（btc_task）里不调 GAP。 */
static volatile uint16_t g_nudgeConn = 0xFFFF;

/* ★ v1.67：刚完成配对的那台设备。窗口在配对成功的一刻就关掉，
   但安卓常同时开两条链路，第二条会晚几百毫秒才跑 SMP —— 记下地址和时刻，
   只给这同一台 15 秒的补配期，别人的新配对照样拒。 */
static uint8_t  g_provBda[6] = {0};
static uint32_t g_provMs = 0;
void hidNudgeEncrypt(uint16_t connId) { g_nudgeConn = connId; }

// 删绑定要回蓝牙任务做，不能在 GAP 回调里调（同一个任务里会卡住）
/* ★★★ v2.18（12-07 07:40 日志：陌生设备能配对）：
   原来这里只有**一个**地址槽。安卓/华为连 HID 常同时开两条 ACL（系统一条 +
   App 一条），两条都在窗口外被拒：第二条把第一条的地址覆盖掉，第一条的
   bond 永远留在表里 —— 下次它连上来直接拿 LTK 加密，ltkOk=1、trusted=1，
   永久变成一把钥匙。现在改成 4 槽队列，并且在主循环里逐条删、按返回码
   如实记日志（旧代码不看返回值，删失败也写 "bond removed"）。
   idOk 的那条还要拿 identity 地址再删一次：controller 收到对方 IRK 后往往
   按身份地址存 bond，拿轮换过的 RPA 去删是删不掉的。 */
#define KILL_Q 4
struct KillEnt { uint8_t bda[6]; uint8_t id[6]; bool idOk; };
static KillEnt g_killQ[KILL_Q];
static volatile uint8_t g_killN = 0;
static volatile bool g_killPend = false;

/* 只记账 —— 这个函数会被 btc_task 的认证回调直接调用，不许分配、不许格式化。 */
static void killQueuePush(const uint8_t* bda, const uint8_t* idBda, bool idOk) {
  uint8_t n = g_killN;
  if (n >= KILL_Q) {                     // 满了丢最老的，新的必须进队
    for (uint8_t i = 0; i + 1 < KILL_Q; i++) g_killQ[i] = g_killQ[i + 1];
    n = KILL_Q - 1;
  }
  memcpy(g_killQ[n].bda, bda, 6);
  if (idOk && idBda) memcpy(g_killQ[n].id, idBda, 6);
  else memset(g_killQ[n].id, 0, 6);
  g_killQ[n].idOk = idOk && idBda;
  g_killN = (uint8_t)(n + 1);
  g_killPend = true;
}
/* ★ v1.87：认证失败要断开的那条链路。以前在 GAP 回调里直接 disconnect，
   等于往当前任务自己的队列里投事件 —— 命中就整栈卡死、看门狗复位。
   现在只记账，hidLoop 里断。 */
static uint8_t  g_killConnBda[6];
static uint16_t g_killConnId = 0xFFFF;
static volatile bool g_killConnPend = false;

/* ★★★ v2.19（用户反馈：用一晚，第二天连不上、一直闪红灯）：
   这是「钥匙对不上」之后被自己的策略锁死。真实链条是——
     · 手机的绑定丢了（系统升级/恢复/自己删了），它连上来会重新配对；
     · 或者本机密钥丢了（整片刷机），手机还拿着旧钥匙，一加密就回 0x06；
   两条路都要求「当场重新配对一次」。v1.67~v2.18 的答案是「窗口外一律拒绝」，
   于是手机每早重连一次就被踢一次，红灯一直闪，用户只能跑回车上按 BOOT ——
   而绝大多数人根本不知道 BOOT 能开窗。

   修复不是把门永久敞开，而是「有证据才修」：
     · 只有 0x06（= 这条链路曾经有过绑定，只是钥匙对不上）才开；
     · 只对**这一个地址**开 120 秒；时间到自动关；
     · 陌生地址（从没绑定过）依旧一律拒绝，v2.18 的挡人逻辑不动。
   另外「本机绑定表空 + 以前确实配过」在开机时给 90 秒一次性窗口 ——
   那是整片刷机把密钥冲掉了，不给窗口就是全员砖头。 */
static uint8_t  g_repairBda[6];
static uint32_t g_repairUntil = 0;
static volatile bool g_repairPend = false;

static bool repairOpenFor(const uint8_t* bda) {
  if (!g_repairUntil) return false;
  if ((int32_t)(millis() - g_repairUntil) >= 0) return false;
  return memcmp(g_repairBda, bda, 6) == 0;
}

/* ★★★ v2.12（2026-12-06 22:56 日志：boot reason=4 / stage=0 / SOF 空 / 无 GAP 记录）：
   v2.09 在 KEY_EVT 里加了一行 logf —— 那正是 v1.31 记录过的自杀写法：
   GAP 回调跑在 btc_task（栈 3072，进回调只剩 320 字节），一次 logf 要
   char[80]+vsnprintf+logAdd 里的 snprintf，300~400 字节直接踩穿栈顶，
   硬件栈溢出看门狗当场 panic，连 SOF 钩子都来不及走（所以开机那行 SOF= 是空的）。
   现在回调里只记地址，格式化回主循环（hidLoop）做。 */
static uint8_t  g_irkNewBda[6] = {0};
static volatile bool g_irkNewPend = false;


// ★ 在场 = 已加密 + 是我的手机。只判地址不判加密的话，
//   别人把自己的蓝牙地址改成你的 MAC 就能连上来触发解锁。
static bool peerAny() {
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].enc && g_peers[i].trusted) return true;
  return false;
}

static int peerCount() {
  int n = 0;
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].enc && g_peers[i].trusted) n++;
  return n;
}

// 诊断用：链路上到底连了几台、几台完成了加密。
// 绑定按钮失败时，页面要能说清是「没连上」还是「连上了但没加密」。
static int peerLinkCount() {
  int n = 0;
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used) n++;
  return n;
}

static int peerEncCount() {
  int n = 0;
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].enc) n++;
  return n;
}

// 有没有「用已保存的绑定密钥完成加密」的可信链路：
// 页面上的「密钥已验证」只看这个，不看有没有读过密钥字节。
static bool peerLtkAny() {
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].enc && g_peers[i].trusted && g_peers[i].ltkOk) return true;
  return false;
}

// 用来清陈旧条目：任何「连着」的条目，不管加没加密
static bool peerUsedAny() {
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used) return true;
  return false;
}

// 回调在蓝牙任务里写、网页任务里读：用定长缓冲 + 整体覆盖，别在跨任务共享 String
static char g_peerStr[18] = {0};

static void peerToStr(const uint8_t* b, char* out, size_t cap) {
  static const char* H = "0123456789ABCDEF";   // v1.32：不用 snprintf（回调栈只剩 320 字节）
  int p = 0;
  /* ★ v1.87（R-FW-HID-04）：原来的 `p + 3 < cap` 少算一字节。
     cap=18 时最后一段用 p=15：15+3=18 不小于 18 ⇒ 循环提前退出，
     输出只剩 5 段（"AA:BB:CC:DD:EE"，缺最后 2 位）。
     于是 bdaIsTrusted() 拿 17 字符的串去和配置里的 18 字符串比，恒 false，
     「按地址信任」整条设计作废 —— 换手机后旧手机回连仍被判在场。
     正确条件是「本段需要写的字节 + 结尾 0 不能超过 cap」。 */
  for (int i = 0; i < 6; i++) {
    int need = (i == 5) ? 2 : 3;           // 末段没有分隔符
    if (p + need >= (int)cap) break;       // 还要留 1 字节给 '\0'
    out[p++] = H[b[i] >> 4];
    out[p++] = H[b[i] & 0x0F];
    if (i != 5) out[p++] = ':';
  }
  out[p] = 0;
}

// 车机也会把 CarKeyLink 当键盘绑走。它连上来时不要主动发起配对
// （会在车机屏上弹配对框），交给未加密超时那条路断开即可。
/* ★ v3.10（豆包线）：已确认的车机入链活地址（RPA 会轮换，认一次记 60 秒）。
   由 hidLoop 的识别pass写入；isCarBda 命中它即视为车机，所有既有排除点
   （加密门 / 踢链 / 手机限额 / 在场判定）自动生效，不需要新标志位到处穿。 */
static uint8_t  g_carLiveBda[6] = {0};
static uint32_t g_carLiveMs = 0;
static bool carLiveFresh() {
  return g_carLiveMs && (uint32_t)(millis() - g_carLiveMs) < 60000UL;
}
static bool isCarBda(const uint8_t* bda) {
  char s[20];
  peerToStr(bda, s, sizeof(s));
  /* ★ v1.38：这里原来每次调用都要构造 3 个 String（含 bleLastAddr() 的返回值），
     而 bleLastAddr 背后是 blejob 任务在改写的字段 —— 一边 realloc 一边 memcpy，
     堆一旦被踩就是「连车机时莫名 panic」。改成读定长快照 + 手写大小写无关比较。 */
  char l[20];
  bleLastAddrInto(l, sizeof(l));
  auto eqi = [](const char* x, const char* y) {
    for (;; x++, y++) {
      char cx = *x, cy = *y;
      if (cx >= 'a' && cx <= 'z') cx = (char)(cx - 32);
      if (cy >= 'a' && cy <= 'z') cy = (char)(cy - 32);
      if (cx != cy) return false;
      if (!cx) return true;
    }
  };
  if (l[0] && eqi(l, s)) return true;
  /* ★ v3.10：扫描活地址 / 已确认入链地址 —— 车机 RPA 轮换后唯一认得出的两条路。
     放在 String 比较之前：命中就不再做堆分配。 */
  if (carLiveFresh() && memcmp(g_carLiveBda, bda, 6) == 0) return true;
  char lv[20];
  bleCarLiveAddrInto(lv, sizeof(lv));
  if (lv[0] && eqi(lv, s)) return true;
  String a = cfgCachedAddr();          // 配置项，改的频率极低，留着 String
  return a.length() >= 17 && a.equalsIgnoreCase(String(s));
}

/* ★ 3.50：用户手动标成车机（cfgCarHas）或临时下车链路（carMark）。
   车机链路永远不是手机：不计入「有手机未加密就让路/等它加密」、不参与 trusted、
   不触发预热/射频优先窗、也不该按手机宽限被踢。以前这些地方只认 isCarBda
   （我们主动连出去的车机），用户标成车机的入链仍被当成未加密手机处理。 */
static bool peerIsMarkedCar(const HidPeer& e) {
  if (e.carMark) return true;
  if (cfgCarHas(e.bda)) return true;
  if (e.idOk && cfgCarHas(e.idBda)) return true;
  return false;
}

/* ★ 3.50：这条链路是不是「绑定表里已有 LTK」的设备（只认本地址或其 IRK 真身，
   不是「本机绑过任意一台」）。配置特征故意不要求 GATT 加密（v1.50），安卓只连
   配置通道时不会自己发起加密；固件 2.18 起又只在配对窗口里催 → 绑定手机回连
   只走配置通道（PAUSE 这类）永远 enc=0，加密门把读写全挡掉（读空/写丢）。
   绑过的设备拿已存 LTK 加密不会弹配对框，必须由固件在连接后主动发起。 */
static bool peerBonded(HidPeer& e) {
  if (bondHasAddr(e.bda)) return true;
  if (e.idOk && bondHasAddr(e.idBda)) return true;
  if (rpaIsRpa(e.bda)) {
    uint8_t id[6];
    if (rpaResolve(e.bda, id)) {
      if (!e.idOk) { memcpy(e.idBda, id, 6); e.idOk = true; }
      if (bondHasAddr(id)) return true;
    }
  }
  return false;
}

class PhoneCb : public BLEServerCallbacks {
  void onConnect(BLEServer* s, esp_ble_gatts_cb_param_t* p) override {
    bcMark(BC_SRC_BTC, BCT_GATTS_CONN);
    bcHwmAuto(5);
    char b[20];
    peerToStr(p->connect.remote_bda, b, sizeof(b));

    /* ★★★ v1.86（红蓝对抗 R-HID-01，「秒锁秒解」的一条真因）：
       安卓对同一台外设可以同时建两条 ACL（系统 HID 一条 + App 自己的
       GATT 客户端一条），remote_bda 完全相同、conn_id 不同。
       以前这里先 peerFind(bda) —— 命中第一条的槽位，然后无条件
       memset(e, 0, sizeof(HidPeer))。于是第二条链路一上来，第一条的
       enc / trusted 被清成 0：peerAny() 瞬间变假 → prox 判 LEAVE →
       锁车 → 几百毫秒后第二条加密完 → ARRIVE → 解锁。
       现场就是「车自己锁了一下又解开」。
       现在：按 conn_id 唯一匹配；同 bda 不同 conn_id 一律占独立槽位。 */
    HidPeer* e = nullptr;
    for (int i = 0; i < HID_MAX_PEER && !e; i++)
      if (g_peers[i].used && g_peers[i].connId == p->connect.conn_id) e = &g_peers[i];
    for (int i = 0; i < HID_MAX_PEER && !e; i++)
      if (!g_peers[i].used) e = &g_peers[i];
    if (!e) {
      /* 槽位全满（4 条上限）：踢「最老的非可信链路」，宁可丢一条陌生链路，
         也绝不覆盖已加密的可信手机。真全可信就丢最老的一条。 */
      HidPeer* victim = nullptr;
      for (int i = 0; i < HID_MAX_PEER; i++) {
        HidPeer& c = g_peers[i];
        if (c.trusted) continue;
        if (!victim || (int32_t)(c.connMs - victim->connMs) < 0) victim = &c;
      }
      if (!victim) {
        for (int i = 0; i < HID_MAX_PEER; i++) {
          HidPeer& c = g_peers[i];
          if (!victim || (int32_t)(c.connMs - victim->connMs) < 0) victim = &c;
        }
      }
      e = victim;
      if (e) logDefer(DL_SLOT_EVICT, nullptr, 0, e->connId);   // v2.20：回调里不许 logf
    }
    if (e) {
      uint16_t oldConn = e->used ? e->connId : 0xFFFF;
      memset(e, 0, sizeof(HidPeer));      // 复用槽位必须清干净，别把上一台的 ltk/enc 带过来
      memcpy(e->bda, p->connect.remote_bda, 6);
      e->used = true;
      e->connId = p->connect.conn_id;
      e->enc = false;                     // ★ 连上不等于可信：等 SMP 认证成功才算
      if (oldConn != 0xFFFF && oldConn != e->connId)
        logDefer(DL_SLOT_REUSE, nullptr, (uint8_t)(oldConn & 0xFF), e->connId);
      /* ★ v1.43：地址比对挪到主循环（见 hidLoop）。
         这条回调跑在 btc_task，进到这里的实测余量只有 284 字节；而
         bdaIsTrusted() 要拿 g_pubMux（portMAX_DELAY 阻塞）再构造两个 String。
         在一次「手机重连」的现场里（131146ms srvConn → 293ms 后 panic），
         这条是唯一还在协议栈任务里做堆分配 + 阻塞取锁的路径，先摘掉。 */
      e->addrOk = false;
      e->addrChecked = false;
      // 地址匹配只表示「应该是我的手机」，能不能信要等加密认证完（ltkOk）再定
      e->trusted = false;
      e->connMs = millis();
      /* ★ 3.05：分步耗时的第一步 —— 协议栈已经把这条手机链路建起来了。 */
      tmsMark(TMS_PH_CONN);
      /* v1.60：新链路从「现在」开始算空闲，间隔等主循环去请求 ——
         这条回调跑在协议栈任务里，不能在这里调 GAP 的更新接口。 */
      g_itvWanted = 0;
      g_linkTouchMs = millis();
      e->bondsAtConn = (uint8_t)g_bondCache;   // 只读缓存，别在回调里查绑定表
      // v1.43：「陌生设备」那条日志也等主循环判完地址再打（见 hidLoop）
      // ★ 每条新连接都要主动发起加密，不再只在「地址对得上」时才做：
      //   ① 第一次绑定前还没存地址，不发起就永远等不到 AUTH_CMPL，按钮永远点不动；
      //   ② 手机用的是可解析随机地址，过一段时间就换一个，按地址判断会认不出自己手机。
      //   请求动作放到 hidLoop（主循环任务）里发：回调在蓝牙任务里，
      //   这里读车机地址缓存属于跨任务访问，放到主循环更稳。
      e->tryMs = 0;
      e->tries = 0;
      /* ★ 3.54：命中断开禁连名单 → 只记账不加密，等主循环按地址断开。 */
      e->blocked = hidConnBlocked(p->connect.remote_bda);
      e->blockedKick = false;
    }
    // 列表只用来显示「最新一条」，真正判定走 g_peers
    strncpy(g_peerStr, b, sizeof(g_peerStr) - 1);
    g_peerStr[sizeof(g_peerStr) - 1] = 0;

    g_links++;
    /* ★ v1.94：连上以后控制器可能已经把广播停了却不回报（和断开时一个毛病：
       我们还按「在播」记，于是永远不重开）。这里只清标志，重开交给主循环，
       节流 1.5 秒，避免和协议栈状态机打架。 */
    g_advOn = false;
    g_advOk = false;
    /* v1.32：原来这里 Serial.printf + logf 双份格式化，在 3KB 协议栈任务里必炸，已删 */
    /* ★ v2.10：带上地址类型（0=public 1=random）。身份解析成没成、手机是不是
       在用随机地址，这一位是唯一硬证据 —— 苹果问题必须靠它定位。 */
    logDefer(DL_PEER_LINK, p->connect.remote_bda, (uint8_t)p->connect.ble_addr_type, 0);
    /* ★ v1.45：这里不再预热车机链路。
       预热 = 立刻扫广播 + 连车机 + 认证，整个过程占射频 1~2 秒，正好压在
       「手机刚连上、人正在走近」这段最需要稳定采样的时间上。
       车机地址是持久化缓存的（cfgCachedAddr），真到解锁那一步直接连，
       不用扫描，省下的这一两秒换的是采样不丢拍。 */
  }

  /* ★ v2.04：配置客户端（App 的「车钥匙」页）连上来第一步就是谈 MTU。
     这条回调 = 「App 真的连上了」的唯一硬证据，同时也把链路切回 30ms：
     接下来还要发现服务、读 480 字节/片，1500ms 的间隔会让它十几秒才就绪。 */
  void onMtuChanged(BLEServer* s, esp_ble_gatts_cb_param_t* p) override {
    bcMark(BC_SRC_BTC, BCT_GATTS_MTU);
    hidCfgTouch();
    if (p) g_cfgCid = p->mtu.conn_id;   // ★ v3.11：App 一连上谈 MTU 就记住链路
    logDefer(DL_MTU, nullptr, (uint8_t)p->mtu.conn_id,
             (uint16_t)p->mtu.mtu);
  }

  void onDisconnect(BLEServer* s, esp_ble_gatts_cb_param_t* p) override {
    bcMark(BC_SRC_BTC, BCT_GATTS_DISC);
    /* v1.66：如果断的正是正在升级的那条链路，告诉 blectl 收尾（只置标志）。 */
    bctlOnLinkDown(p->disconnect.conn_id);
    char b[20];
    peerToStr(p->disconnect.remote_bda, b, sizeof(b));
    uint32_t dur = 0;
    /* ★ v1.86：先按 conn_id 找 —— 同一台手机的两条链路 bda 相同，
       先按地址找会清错槽位（把还活着的那条抹掉，等于凭空少一台在场设备）。 */
    HidPeer* e = nullptr;
    for (int i = 0; i < HID_MAX_PEER && !e; i++)
      if (g_peers[i].used && g_peers[i].connId == p->disconnect.conn_id) e = &g_peers[i];
    for (int i = 0; i < HID_MAX_PEER && !e; i++)
      if (g_peers[i].used && memcmp(g_peers[i].bda, p->disconnect.remote_bda, 6) == 0) e = &g_peers[i];
    if (e) {
      dur = millis() - e->connMs;
      memset(e, 0, sizeof(HidPeer));
    }
    g_discMs = millis();
    g_lastGoneReason = (uint8_t)p->disconnect.reason;
    g_lastGoneMs = g_discMs;
    g_advOn = false;          // 广播随连接被系统停掉了，标记为待重开
    g_advOk = false;
    /* v1.64：断开后先快播 30 秒，抢在手机进入指数退避之前让它扫到。 */
    g_advFastUntil = millis() + ADV_FAST_MS;
    // ★ 记下 reason：0x16=对端主动断、0x08=连接超时、0x13=对端终止、0x3B=不可接受参数。
    //   没有这个码，20 秒一次的断链到底是谁断的只能猜。

    logDefer(DL_PEER_GONE, p->disconnect.remote_bda, (uint8_t)p->disconnect.reason,
             (uint16_t)(dur / 1000));
    // 还有别的客户端连着就不算人走了
    if (peerAny() && !g_peerStr[0]) strncpy(g_peerStr, b, sizeof(g_peerStr) - 1);
  }
};

// ★ GAP 事件（认证 / 密钥 / 广播状态）。setCustomGapHandler 是「追加」而不是替换，
//   不会影响 Arduino 自己的广播/扫描处理。
//   v1.56：read_rssi 的回包处理已删除 —— 判定不再读任何信号值。
static void onGap(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t* p) {
  awayOnGap(event, p);                // v1.81：离开前的接收窗（只有 armed 时才解析）
  bcHwmAuto(1);                       // v1.31：这条回调跑在协议栈任务，栈有多紧只有这里能量
  bcSetGapEvt((uint32_t)event);
  // ★ 广播到底开没开，只有这个事件说了算。
  //   以前 start() 是 void，controller 拒绝（射频被车机链路占着、状态机还在
  //   disconnect 收尾）我们照样把 g_advOn 置 true，于是再也不重试 ——
  //   手机断开之后就永远搜不到这台设备。
  if (event == ESP_GAP_BLE_ADV_START_COMPLETE_EVT) {
    if (p->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS) {
      g_advOn = true;
      g_advOk = true;
      g_advMs = millis();
    } else {
      g_advOn = false;
      g_advOk = false;
      g_advFail++;
      logDefer(DL_ADV_FAIL, nullptr, (uint8_t)p->adv_start_cmpl.status, 0);
    }
    return;
  }
  if (event == ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT) {
    g_advOn = false;
    g_advOk = false;
    return;
  }
  /* v1.60：连接间隔到底谈成了多少 —— 我们只能「请求」，手机可以不理。
     没有这条日志，「设了 1500ms 但没生效」永远只能靠猜。 */
  if (event == ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT) {
    g_itvActual = p->update_conn_params.conn_int;
    /* ★★★ v2.20（真正的崩溃点，四次 panic 全部对得上）：
       这条事件每次手机重连都会在参数协商后回来一次，btc_task 进回调只剩 320B，
       logf 要 400~500B ⇒ 当场踩穿协议栈任务栈。改成延迟日志。 */
    logDefer(DL_CONN_ITV, nullptr, (uint8_t)p->update_conn_params.status,
             (uint16_t)p->update_conn_params.conn_int);
    return;
  }
  /* ★ v2.45：RSSI 回包。这条事件只在主循环主动问过才回来（2.5Hz × 手机链路数），
     回调里只抄值，不格式化 —— btc_task 栈只剩 300 多字节。
     ★ 监督修正（P0）：必须校验 status + 哨兵值。esp_gap_ble_api.h 原文：
       rssi 范围 -127~20，「if the RSSI cannot be read, the RSSI metric shall be
       set to 127」—— 是正的 127。原来这里直接 (int) 抄回去，下游 winPush 把
       「>20 钳成 20」，于是「读不到」= +20dBm = 贴脸最强信号：
         判离闩锁期间只要连续两次读失败，闩锁就被顶掉 → prox 看到链路在 →
         稳定满 stab 秒 → ARRIVE → 人在几十米外把车解锁了。
       非法值一律不采信、不更新 rssiMs —— 让 rssi 侧按「这一拍没有数据」处理，
       失败方向变成「不判离」而不是「误判在场」。 */
  if (event == ESP_GAP_BLE_READ_RSSI_COMPLETE_EVT) {
    HidPeer* e = peerFind(p->read_rssi_cmpl.remote_addr);
    if (e && p->read_rssi_cmpl.status == ESP_BT_STATUS_SUCCESS) {
      int r = (int)(int8_t)p->read_rssi_cmpl.rssi;
      /* 127 = 「读不到」哨兵；>20 或 < -127 = 越界，一律当这一拍没数据。
         0~20 是合法的「贴脸」读数（规范上限 20），钳到 0 当最强值用 ——
         不能当非法丢掉：闩锁期间丢掉强读数会把车一直锁着解不开。 */
      if (r != 127 && r >= -127 && r <= 20) {
        e->rssi = (r > 0) ? 0 : r;
        e->rssiMs = millis() ? millis() : 1;
      }
    }
    return;
  }
  if (event == ESP_GAP_BLE_KEY_EVT) {
    // ★ 只有真跑过一轮 SMP 配对，才会收到这个事件。
    //   用它区分「用已有 LTK 重新加密」和「现场新配了一对密钥」，
    //   比拿地址去绑定表里比对可靠（安卓地址会轮换），也不依赖读到密钥字节。
    HidPeer* e = peerFind(p->ble_security.ble_key.bd_addr);
    if (e) e->pairSeen = true;
    /* ★★★ v2.09：SMP 分发的 ID key（IRK + 真身地址）—— 手机 RPA 的「真身钥匙」。
       Bluedroid 的绑定条目按配对那天的地址存，iOS 地址一换就查不到；
       拿 IRK 才能把任意新 RPA 解析回真身（对应主线 App 认车的厂商数据真身）。 */
    if (p->ble_security.ble_key.key_type & ESP_LE_KEY_PID) {
      const esp_ble_pid_keys_t& pk = p->ble_security.ble_key.p_key_value.pid_key;
      if (rpaIrkRecord(pk.static_addr, pk.irk)) {
        /* v2.12：这里原本是 logf —— 在 320 字节栈的回调里格式化必崩。
           只把地址抄走，主循环再打。 */
        memcpy(g_irkNewBda, pk.static_addr, 6);
        g_irkNewPend = true;
      }
    }
    return;
  }
  if (event == ESP_GAP_BLE_AUTH_CMPL_EVT) {
    char b[20];
    peerToStr(p->ble_security.auth_cmpl.bd_addr, b, sizeof(b));
    HidPeer* e = peerFindAuth(p->ble_security.auth_cmpl.bd_addr);
    if (!e) {
      /* ★ v2.10：链路先断、认证结果后到（22:00 日志里每次都是这样，只看到 noentry），
         把**失败原因**一起记下来，否则永远不知道是 0x06（没密钥）/ 0x05（超时）还是别的。 */
      uint8_t rsn = p->ble_security.auth_cmpl.success ? 0 : p->ble_security.auth_cmpl.fail_reason;
      logDefer(DL_AUTH_NOENT, p->ble_security.auth_cmpl.bd_addr, rsn,
               p->ble_security.auth_cmpl.success ? 1 : 0);
      return;
    }

    if (!p->ble_security.auth_cmpl.success) {
      // 地址对得上却过不了认证 = 有人冒充这个 MAC，或者双方配对记录已经不一致。
      // 这种连接一律作废，不给它任何「在场」时间。
      uint8_t reason = p->ble_security.auth_cmpl.fail_reason;
      e->enc = false;
      e->trusted = false;
      logDefer(DL_AUTH_FAIL, p->ble_security.auth_cmpl.bd_addr, reason, 0);
      // 0x06 = PIN_OR_KEY_MISSING：手机里存着密钥，这边没有或对不上
      // （最典型的原因是用 USB 刷合并镜像，把 NVS 里的绑定一起覆盖了）。
      // 这时没有可比对的密钥，硬扛只会让手机一直弹「PIN 码不正确」，
      // 所以清掉本地残键并开 3 分钟配对窗口，让重配能过。
      if (reason == 0x06) {
        /* ★★★ v2.10（2026-12-06 22:00 日志）：**窗口外绝不删绑定**。
           那份日志里 iPhone 遇到一次 0x06，绑定就被删掉（bonds 2→1），
           而配对窗口没开、手机也没法重配 ⇒ 之后 4 次连接全被「无密钥」秒断，
           等于把已经授权过的手机永久踢出（用户看到的就是「苹果的还是不行」）。
           现在只有按过 BOOT、窗口开着时才清残键（那是真的准备重配）；
           窗口外保留绑定 —— 宁可这一次失败，也不能把授权名单删掉。 */
        if (pairWindowOpen()) {
          killQueuePush(p->ble_security.auth_cmpl.bd_addr, nullptr, false);
          logAdd("key missing -> bond cleared (pair window)");
        } else if (g_bondCache > 0) {
          /* ★★★ v2.19：钥匙对不上 ≠ 把用户锁死。
             只对这个地址开 120 秒修复窗口，主循环里删旧绑定、切回可落盘模式。
             不在这里调 GAP / 不格式化（btc_task 栈只剩 300 字节）。 */
          memcpy(g_repairBda, p->ble_security.auth_cmpl.bd_addr, 6);
          g_repairPend = true;
        } else {
          logAdd("key missing -> no bond, press BOOT");
        }
        /* ★ v1.69：不再自动开窗。手机拿着旧密钥找上门（0x06）时自动开 3 分钟，
           等于谁能造出一次密钥不匹配，谁就能把门打开 —— 这不是恢复，是后门。
           现在只记一条日志，要重配请按 BOOT。 */
        logDefer(DL_KEY_MISS, p->ble_security.auth_cmpl.bd_addr, 0, 0);
      }
      /* ★ v1.87（R-FW-HID-06）：不能在 GAP 回调里直接 disconnect ——
         这里跑在 btc_task 上，disconnect 要往同一个任务队列里投事件，
         命中就是整栈卡死 → 看门狗复位（文件自己在 919 行警告过）。
         改成投递给 hidLoop，由主循环执行。 */
      memcpy(g_killConnBda, e->bda, 6);
      g_killConnId = e->connId;
      g_killConnPend = true;
      return;
    }

    // ★ 「这次是新配对还是老密钥」要查绑定表才能确认，而绑定表 API 会往
    //   蓝牙任务队列里排队 —— 在 GAP 回调里调用有卡死风险（回调本身就跑在
    //   蓝牙任务里）。所以这里只记账，判定统一交给 hidLoop。
    e->authPending = true;
    e->authMs = millis();
    /* ★ 3.05：加密（SMP）在这个回调里完成 —— 分步耗时的第二步。 */
    tmsMark(TMS_PH_ENC);
    /* ★ v1.97：记录这次认证的等级。auth_mode 里带 MITM 位 = 对方真的输了
       6 位 PIN（Passkey Entry），不是 NoInputNoOutput 的 Just Works。 */
    /* ★★★ v2.18：把协商出的 auth_mode 也记下来。窗口外我们用的是 SC_ONLY
       （不落盘），这种配对**不会**让绑定表多一条 —— 只靠「绑定数变多」判定
       新配对会漏，漏了就把陌生设备当成「拿旧 LTK 加密」放行。 */
    e->authMode = (uint8_t)p->ble_security.auth_cmpl.auth_mode;
    logDefer(DL_AUTH_OK, p->ble_security.auth_cmpl.bd_addr, (uint8_t)(e->pairSeen ? 1 : 0), 0);
    return;
  }

  /* v1.56：read_rssi 已整体删除。判定只看链路在不在，不再需要任何信号值。 */
}

static void configureAdvOnce() {
  if (g_advCfg) return;
  g_advCfg = true;
  g_adv = BLEDevice::getAdvertising();
  // ★ 只加一个 16 位服务 UUID：库会把每个 UUID 展开成 16 字节，
  //   加两个就 32 字节，超过 31 字节上限，广播配置直接失败。
  g_adv->addServiceUUID(BLEUUID((uint16_t)0x1812));
  /* ★★★ v2.16（用户 2026-12-07「不管选哪种都是键盘」）：根因在这里。
     Appearance（广播里的 0x19 类型）以前写死 HID_KEYBOARD=0x03C1，
     而手机在扫描/配对那一刻就是按这个值给设备分类、决定图标和「我的设备」
     里显示成什么。HID 描述符换成鼠标/手柄也好，广播仍然自报「我是键盘」，
     系统就永远显示键盘。现在跟 hidMode 一起变，两处保持一致：
       0 键盘 0x03C1 / 1 鼠标 0x03C2 / 2 手柄 0x03C4（Gamepad）。 */
  uint8_t am = cfgHidMode();
  uint16_t appear = ESP_BLE_APPEARANCE_HID_KEYBOARD;
  if (am == 1) appear = ESP_BLE_APPEARANCE_HID_MOUSE;
  else if (am == 2) appear = ESP_BLE_APPEARANCE_HID_GAMEPAD;
  g_adv->setAppearance(appear);
  logf("ADV app=0x%04X mode=%d", (unsigned)appear, (int)am);
  g_adv->setScanResponse(true);   // 名字放扫描响应里，主广播只带 UUID + 外观
  /* ★ v1.63：广播间隔回到 100ms（单位 0.625ms，0x0A0 = 160 × 0.625 = 100ms）。
     v1.60 曾拉到 500ms 想省电，那个判断是错的：靠近解锁同样依赖广播 ——
     手机必须先扫到广播包才会回连。安卓对已配对设备的后台扫描是「开窗
     512ms / 间隔 5.12 秒」，500ms 的包正好卡在这个窗口的临界点上，经常
     整轮扫不到，表现就是走到车前干等 3~5 秒才解锁。
     省下的只有 3~5mA（广播包本身占比很小），代价却是每次上车都等 —— 不划算。
     省电交给 modem sleep（hidSleepBegin），不要拿广播间隔去换。 */
  g_adv->setMinInterval(0x0A0);   // 100ms
  g_adv->setMaxInterval(0x0A0);
  /* 连接间隔的偏好值由 hidLinkTick 在连上之后用
     esp_ble_gap_update_conn_params 主动请求（这个库的 setMinPreferred
     只是存了个变量，从来没有下发过 —— 以前写在这的两行是死代码）。 */
  g_adv->setMinPreferred(0x04B0);   // 1500ms
  g_adv->setMaxPreferred(0x04B0);
}

/* ★ v2.32（用户 2026-12-07「-15 和 -17 反倒信号强」）：
   档位重排成 9 档、单调递增（0=最弱 → 8=最强），和界面「1~9 档」一一对应：
     0=-15 1=-12 2=-9 3=-6 4=-3 5=0 6=+3 7=+6 8=+9 (dBm)

   为什么删掉 -18：S3 只支持 -15~+9，枚举里的 N18 写下去不生效，
   回读会停在旧值（本次现场日志：选 -18，实际还是 +9 —— 越选越强就是这个）。
   旧设备里存的 8/9 在 cfgBegin 里迁移成 0，不会再出现「-18」这一档。

   回读滞后：esp_ble_tx_power_set 之后同拍 get 经常还拿到上一档（ADV 在广播中更明显），
   所以这里打「目标」+ 当时的回读，400ms 后再由 hidTxpTick 打一次真实值。 */
static uint32_t g_txpChkAt = 0;
static uint8_t  g_txpWant  = 0;

void hidSetTxPower(uint8_t lvl) {
  static const esp_power_level_t kMap[9] = {
    ESP_PWR_LVL_N15, ESP_PWR_LVL_N12, ESP_PWR_LVL_N9, ESP_PWR_LVL_N6,
    ESP_PWR_LVL_N3,  ESP_PWR_LVL_N0,  ESP_PWR_LVL_P3, ESP_PWR_LVL_P6,
    ESP_PWR_LVL_P9
  };
  if (lvl > 8) lvl = 8;
  esp_power_level_t v = kMap[lvl];
  esp_err_t rcD = esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, v);
  esp_err_t rcA = esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, v);
  esp_err_t rcS = esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_SCAN, v);
  g_txpWant = lvl;
  g_txpChkAt = millis() + 400;
#if defined(CARKEY_BOARD_C3)
  /* ★ 3.56：C3 上 esp_ble_tx_power_get() 的回读是坏的，别拿它当档位依据。
     静态分析 C3 预编译库（libbtdm_app.a / ble_txpwr_get）：取 sdk_config 的
     hw_target_code 用的是 lbu（只读低 8 位 = 0x00），而 set 那边是 lw
     （0x01010000 → (>>16)&0xFF = 1 走原值直通）。结果 get 把芯片当成"旧表芯片"，
     拿 RF 索引 0..15 去查 8 项的 index_2_level 表 {N9,N6,N3,N0,P3,P6,P9,P12}：
       设 0 档(-15dBm, idx 3) → 回读成 8(N0, 0dBm)
       设 8 档(+9dBm,  idx 11) → 越界读相邻表字节 0 → 回读成 -24dBm
     用户看到的「C3 功率档位错误」就是这行回读日志。
     下发通路已核实：本芯片 level 枚举 == RF 功率表索引（16 项 -24..+21 dBm），
     9 档 kMap 0..8 = -15..+9 dBm 逐档生效。所以 C3 只认 set 的返回码 + 目标档。 */
  logf("txp lvl=%d(%ddBm) rc=%d,%d,%d c3-set(no-get)", (int)lvl, -15 + 3 * (int)lvl,
       (int)rcA, (int)rcD, (int)rcS);
#else
  if (rcD || rcA || rcS) logf("txp set rc=%d,%d,%d lvl=%d", (int)rcD, (int)rcA, (int)rcS, (int)lvl);
  int adv = (int)esp_ble_tx_power_get(ESP_BLE_PWR_TYPE_ADV);
  int def = (int)esp_ble_tx_power_get(ESP_BLE_PWR_TYPE_DEFAULT);
  logf("txp lvl=%d(%ddBm) now adv=%d(%ddBm) def=%d(%ddBm)", (int)lvl, -15 + 3 * (int)lvl,
       adv, -24 + 3 * adv, def, -24 + 3 * def);
#endif
}

/* 400ms 后再读一次：确认设置真的落下去了（同拍回读经常是上一档）。 */
void hidTxpTick() {
  if (!g_txpChkAt || (int32_t)(millis() - g_txpChkAt) < 0) return;
  g_txpChkAt = 0;
#if defined(CARKEY_BOARD_C3)
  return;   /* C3 的 get 回读不可信（见 hidSetTxPower 注释），不再打假的档位 */
#else
  int adv = (int)esp_ble_tx_power_get(ESP_BLE_PWR_TYPE_ADV);
  int def = (int)esp_ble_tx_power_get(ESP_BLE_PWR_TYPE_DEFAULT);
  logf("txp chk lvl=%d adv=%d(%ddBm) def=%d(%ddBm)", (int)g_txpWant,
       adv, -24 + 3 * adv, def, -24 + 3 * def);
#endif
}

static void advApplyItv(uint16_t v) {
  if (!g_adv || g_advItv == v) return;
  g_advItv = v;
  g_adv->setMinInterval(v);
  g_adv->setMaxInterval(v);
}

static void startAdv() {
  if (!g_adv) return;
  /* 断开后 30 秒内用 30ms，之后回 100ms。间隔必须在 start 之前写进参数，
     广播已经开着时改它不生效（库里只是存变量）。 */
  advApplyItv(millis() < g_advFastUntil ? ADV_ITV_FAST : ADV_ITV_SLOW);
  g_advTryMs = millis();
  g_advOk = false;
  g_adv->start();
  g_advOn = true;   // 先按已开记；ADV_START_COMPLETE 失败会纠正回 false 再重试
  g_advMs = millis();
}

/* 快播窗口到点后回慢档。改间隔只能停掉重开，放在主循环里做，
   避免在广播回调里改状态。
   ★ 正在连着手机时（广播本来就是关的）只改参数，绝不在这里重新开广播 ——
     否则会在连接期间凭空多出一路广播，既费电又允许别的设备连进来。 */
static void advItvTick() {
  if (g_advItv != ADV_ITV_FAST) return;
  if ((int32_t)(millis() - g_advFastUntil) < 0) return;
  g_advItv = ADV_ITV_SLOW;
  if (g_adv) {
    g_adv->setMinInterval(ADV_ITV_SLOW);
    g_adv->setMaxInterval(ADV_ITV_SLOW);
  }
  if (!g_advOk) return;
  if (g_adv) g_adv->stop();
  g_advOn = false;
  g_advOk = false;
  startAdv();
}

/* ★ v2.02：PIN（Passkey/MITM）整块删除，只剩 Just Works。
   原因见 cfg.h：安卓后台回连拿不到 PIN 输入框，开了就是全员连不上；
   而窗口期安全由「没按 BOOT 不开窗 + 窗口外新配的密钥当场作废」保证。
   NoInputNoOutput + SC_BOND：手机上点一下「配对」即完成，不弹数字键盘。 */
static BLESecurity* g_sec = nullptr;

/* ★★★ v2.18：认证模式随窗口切换。只在主循环/BOOT 键上下文调用，不在 btc 回调里。 */
static void secApply(bool bond) {
  if (!g_sec) { g_sec = new BLESecurity(); g_secBond = !bond; }
  if (g_secBond == bond) return;
  g_secBond = bond;
  g_sec->setAuthenticationMode(bond ? ESP_LE_AUTH_REQ_SC_BOND
                                    : ESP_LE_AUTH_REQ_SC_ONLY);
  logf("sec mode %s", bond ? "bond" : "no-bond");
}

void hidApplySecurity() {
  if (!g_sec) g_sec = new BLESecurity();
  g_sec->setCapability(ESP_IO_CAP_NONE);
  g_sec->setInitEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  g_sec->setRespEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  g_secBond = true;          // 逼 secApply 真写一次
  secApply(false);           // 开机默认不落盘：没有窗口就没有新钥匙
}

void hidBegin() {
  g_on = cfgHidEn();

  /* ★ v2.12：真身表（IRK）已挪到 main.cpp setup() 里读 ——
     这里读时蓝牙 controller 已经起来，运行期读 SPI flash 会关 cache，
     碰上 BT 中断就是 ESP32 最典型的 panic（22:56 那轮的 boot reason=4/stage=0）。 */

  // ★ 发射功率：协议栈没设过时默认 +3dBm。这里拉到 +9dBm（BLE 档位上限普适值，
  //   再高的 +12/+15/+21 取决于芯片批次与供电，设了也只按实际能力出）。
  //   ADV 管广播包，DEFAULT 管连接（连接建立后不能按句柄设时走这条），SCAN 管扫描。
  /* v1.22：功率改由 hidSetTxPower 统一设（界面可调 + 人不在旁边自动降档）。
     这里只把初始值落到用户配置上，不再写死 +9dBm。 */
  hidSetTxPower(cfgTxPower());
  /* v2.30：档位回读统一由 hidSetTxPower 打（txp req=.. adv=..），这里不再重复。 */

  g_srv = BLEDevice::createServer();
  if (!g_srv) {
    CKPL("[HID] server fail");
    return;
  }
  /* ★★★ v1.46：本机 MTU 必须显式设到 517。
     默认值是 23 —— 手机请求 517 时服务端会回「我只能 23」，协商结果还是 23，
     单包只剩 20 字节。那样日志要读 900 多次、OTA 要写 8 万片，彻底不可用。
     设成 517 后：单次读 480 字节、单次写 505 字节（OTA 片），是整条 BLE
     控制通道能工作的前提。 */
  BLEDevice::setMTU(517);
  g_srv->setCallbacks(new PhoneCb());
  BLEDevice::setCustomGapHandler(onGap);   // 认证/密钥事件 + 广播状态

  g_hid = new BLEHIDDevice(g_srv);
  g_hid->manufacturer()->setValue("CarKey");
  g_hid->pnp(0x02, 0x0A12, 0x0001, 0x0100);   // 厂商位随意，手机不校验
  /* ★ v1.20：flags 从 0x01 改成 0x00。
     0x01 = HIDInfoFlags bit0「RemoteWake」，等于告诉手机「我可以把你从睡眠里叫醒」。
     这台设备从头到尾不需要唤醒手机，关掉。 */
  g_hid->hidInfo(0x00, 0x00);
  /* ★ v2.14：按配置选描述符与「静默报告」。默认键盘，profile 不变。
     这三个分支只影响手机把钥匙归到哪一类，绑定/加密/RSSI 全都不受影响。 */
  uint8_t hmode = cfgHidMode();
  g_runMode = hmode;
  const uint8_t* rmap = kReportMap;
  size_t rmapLen = sizeof(kReportMap);
  const uint8_t* neu = kNoKey;
  size_t neuLen = sizeof(kNoKey);
  if (hmode == 1) {
    rmap = kReportMapMouse; rmapLen = sizeof(kReportMapMouse);
    neu = kNoKeyMouse;      neuLen = sizeof(kNoKeyMouse);
  } else if (hmode == 2) {
    rmap = kReportMapPad;   rmapLen = sizeof(kReportMapPad);
    neu = kNoKeyPad;        neuLen = sizeof(kNoKeyPad);
  }
  logf("HID mode=%d map=%u rep=%u", (int)hmode, (unsigned)rmapLen, (unsigned)neuLen);
  g_hid->reportMap((uint8_t*)rmap, rmapLen);

  /* ★★★ v1.20（2026-11-30 用户「我确定是 hid 问题导致的」）：
     真凶就在这里。BLEHIDDevice::inputReport() 只创建特征
     （PROPERTY_READ | PROPERTY_NOTIFY），**从不 setValue**。
     GATT 属性表里那 8 个字节就是堆上残留数据。

     安卓的 HID host 在配对/重连后必然会 READ 一次 input report 的当前值。
     读到的脏字节若落在修饰键位（0xE0 LeftCtrl / 0xE1 LShift / 0xE2 LAlt /
     0xE3 LeftGUI / 0xE7 RightGUI），系统就当成「有键按下」，而且是一直按着
     —— 表现就是屏幕自己动、弹助手/多任务、焦点乱跳，手指滑动被打断。
     这台设备根本不需要敲任何键，所以显式写 8 个 0：任何时刻被读都是「无按键」。
     写在本服务 start 之前，属性表一开始就是干净的。 */
  g_inReport = g_hid->inputReport(1);
  if (g_inReport) {
    g_inReport->setValue((uint8_t*)neu, neuLen);
    /* v1.56：不再定期 notify（保活整块删除）。报告值只保留「全 0」，
       防止手机读属性时拿到脏字节被当成按键按下。 */
  }
  /* ★ v2.14：LED 输出报告只有键盘描述符里声明了；鼠标/手柄没有，
     再建一个 outputReport(1) 就是「指向不存在的报告」，host 端 HID 解析
     可能直接判定描述符非法。所以只在键盘模式下建。 */
  if (hmode == 0) g_hid->outputReport(1);
  g_hid->startServices();

  /* ★ v1.20：电池特征同样是「通知默认开、值从未设置」。
     明确定一个值，别让 host 读到未初始化字节。 */
  g_hid->setBatteryLevel(100);

  /* 配置通道：可写特征，App 写 "1" 就把热点开 5 分钟。
     ⚠ 必须排在 HID 之后创建 —— HID 那套句柄号是蓝牙栈按顺序分配的，
     插在前面会让手机把 HID 报告映射到错的句柄上（配对后按键全乱）。 */
  g_cfgSvc = g_srv->createService(BLEUUID(CFG_SVC_UUID));
  if (g_cfgSvc) {
    g_cfgChr = g_cfgSvc->createCharacteristic(
        BLEUUID(CFG_CHR_UUID),
        BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_READ |
        BLECharacteristic::PROPERTY_NOTIFY);
    /* ★ v3.11（豆包线，实时通道）：加 CCCD(2902)。App 订阅后设备主动推状态，
       不再靠 App 3 秒轮询 —— 「打开 App 即实时」的设备侧一半。
       读/写路径一字不改，旧 App 不订阅也完全照旧。 */
    g_cfg2902 = new BLE2902();
    g_cfgChr->addDescriptor(g_cfg2902);
    /* 这版 BLE 库的 createCharacteristic 没有 maxLen 参数，值本身是
       BLEValue（动态长度），单包上限由协商后的 MTU 决定。手机端请求 517，
       实际单次读写 480 字节，安全。 */
    g_cfgChr->setCallbacks(new CfgWriteCb());
    /* ★ v1.50：这里**不再**用 setAccessPermissions 要求加密。
       v1.49 这么做过，结果把手机挡在门外：手机上的绑定记录一旦和设备对不上
       （USB 刷整片会清 NVS），链路就卡在「要求加密 → 拿不出密钥 → 拒绝」，
       表现是整台设备像掉线。鉴权改在命令层做（见 blectl.cpp），
       没加密的链路照样能连，只是发不动控车/配置/OTA 命令。 */
    g_cfgChr->setValue("READY");
    g_cfgSvc->start();
  }

  // Just Works 配对：手机不弹密码框，点一次「配对」就永久记住
  /* ★ v1.65：配对模式从 LE Legacy（ESP_LE_AUTH_BOND=0x01）改成
     LE Secure Connections（ESP_LE_AUTH_REQ_SC_BOND=0x09）。
     Legacy 走的是明文 TK 推导 STK，iOS 15 以后对 HID 这类配件越来越挑，
     C3 上还经常卡在「正在配对」不动；SC 走 ECDH 协商，同样的 Just Works
     流程（不弹框）但密钥强度与互通性都更好，iPhone 回连也稳一些。
     ⚠ 代价：配对模式变了，旧绑定里的密钥对不上，升级后手机要
       「忽略此设备」重配一次（只有这一次）。 */
  /* v2.18：安全参数统一由 hidApplySecurity 设，开机默认 SC_ONLY（配对不落盘），
     只有按 BOOT 开窗后才切 SC_BOND。 */
  hidApplySecurity();

  configureAdvOnce();
  if (g_on) startAdv();
  /* v1.63：协议栈已起来，这里打开控制器 modem sleep（失败不影响功能）。 */
  hidSleepBegin();

  g_bondCache = esp_ble_get_bond_device_num();
  if (g_bondCache < 0) g_bondCache = 0;
  CKP("[HID] ready on=%d bonds=%d\n", (int)g_on, (int)g_bondCache);
  logf("HID on=%d bonds=%d", (int)g_on, (int)g_bondCache);
}

/* 主动请求一条连接间隔。只能传「希望的」，最终由手机定 —— 手机拒绝的
   情况会在 UPDATE_CONN_PARAMS 事件的日志里看到实际值是原样没变。 */
static void linkReqItv(uint16_t itv, bool force) {
  if (!peerAny()) { g_itvWanted = 0; return; }
  if (!force && millis() - g_itvReqMs < 2000) return;
  /* ★★★ 2.98：改连接间隔前先让 away 探针把扫描停掉。
     esp_ble_gap_update_conn_params 会等 BTC 任务处理完，而扫描正在 controller
     里跑时这两件事并发，BTC 侧会出现「同一把锁重入」的 spinlock assert
     （日志：PANIC abort task=BTC_TASK spinlock.h:122，前面最后一条 GAP 事件
     就是 UPDATE_CONN_PARAMS）。探针停掉后下一拍 poll 会自己重开，代价只是
     一次扫描间隙。 */
  awayScanYield();
  esp_ble_conn_update_params_t cp;
  bool any = false;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used) continue;
    memset(&cp, 0, sizeof(cp));
    memcpy(cp.bda, g_peers[i].bda, 6);
    cp.min_int = itv;
    cp.max_int = itv;
    cp.latency = 0;
    cp.timeout = LINK_SUP_TOUT;
    if (esp_ble_gap_update_conn_params(&cp) == ESP_OK) any = true;
  }
  if (any) {
    g_itvWanted = itv;
    g_itvReqMs = millis();
    /* ★ 3.33：只在间隔值变了才打。原来每次重连都来一行，是日志环被冲掉的主因之一。 */
    static uint16_t lastItv = 0;
    if (itv != lastItv) {
      lastItv = itv;
      logf("link itv -> %ums", (unsigned)(itv * 5 / 4));
    }
  }
}

/* 有控制命令在链路上跑 → 立刻进快档，并把空闲计时清零。 */
void hidLinkTouch() {
  g_linkTouchMs = millis();
  if (g_itvWanted != LINK_ITV_FAST) linkReqItv(LINK_ITV_FAST, true);
}

/* ★ v1.83：配置页快档持有。ms=0 立即放开；否则保持 ms（上限 20s）。
   只能在主循环（blectl handleCmd）里调。 */
void hidLinkHold(uint32_t ms) {
  if (!ms) {
    g_linkHoldUntil = 0;
    g_linkTouchMs = millis() - LINK_IDLE_MS - 1;   // 下一拍 linkTick 会回慢档
    logf("link hold off");
    return;
  }
  if (ms > LINK_HOLD_MAX_MS) ms = LINK_HOLD_MAX_MS;
  g_linkHoldUntil = millis() + ms;
  g_linkTouchMs = millis();
  if (g_itvWanted != LINK_ITV_FAST) linkReqItv(LINK_ITV_FAST, true);
}

static void linkTick() {
  if (!peerAny()) { g_itvWanted = 0; g_itvActual = 0; return; }
  /* ★ v2.04：配置通道最近 6 秒内有读写 → 按「有人在用」算，保持 30ms。
     这条要放在最前面：它连「空闲 20 秒」都不用等，App 一连上就生效。 */
  uint32_t cfgAct = g_cfgActMs;
  if (cfgAct && (int32_t)(millis() - cfgAct) < 6000) {
    g_linkTouchMs = millis();
    if (g_itvWanted != LINK_ITV_FAST) linkReqItv(LINK_ITV_FAST, true);
    return;
  }
  /* v1.83：配置页持有期（K:fast）—— 和 OTA 一样，不让空闲逻辑把间隔打回 1500ms。 */
  if (g_linkHoldUntil && (int32_t)(millis() - g_linkHoldUntil) < 0) {
    g_linkTouchMs = millis();
    return;
  }
  if (g_linkHoldUntil && (int32_t)(millis() - g_linkHoldUntil) >= 0) {
    g_linkHoldUntil = 0;          // 到期自动放开，App 崩了也不会一直烧电
    g_linkTouchMs = millis() - LINK_IDLE_MS - 1;
  }
  if (g_linkTouchMs == 0) g_linkTouchMs = millis();
  if (millis() - g_linkTouchMs <= LINK_IDLE_MS) return;

  if (g_itvWanted != LINK_ITV_SLOW) { linkReqItv(LINK_ITV_SLOW, false); return; }

  /* 已经要了慢档，但手机后来又给了个快值（App 打开时它会 requestBalanced，
     整条 ACL 被拉回 30~50ms）。空闲超过 20 秒还是快档就再要一次，
     30 秒最多一次 —— 手机要是铁了心不理，日志里 conn itv= 会一直是快值。 */
  static uint32_t s_lastFixMs = 0;
  if (g_itvActual && g_itvActual < 400 && millis() - s_lastFixMs > 30000) {
    s_lastFixMs = millis();
    linkReqItv(LINK_ITV_SLOW, true);
  }
}

static void trustHealTick();   // v1.65（定义在 hidSetTrustHere 之后）

void hidLoop() {
  hidTxpTick();          // v2.32：功率设置 400ms 后的真实回读（必须在 500ms 节流之前）
  static uint32_t last = 0;
  static uint32_t bootRetryAt = 0;
  static bool bootRetryDone = false;
  if (!bootRetryDone && bootRetryAt == 0) bootRetryAt = millis() + 8000;
  if (millis() - last < 500) return;
  refreshTrustCache();   // v1.32：信任地址缓存必须在任何提前 return 之前刷新
  last = millis();

  linkTick();            // v1.60：空闲拉长连接间隔，App 说话时切快档
  hidSleepTick();        // v1.63：modem sleep 抽样 + 广播失败自动退回
  advItvTick();          // v1.64：断开快播窗口到点 → 回 100ms

  /* v1.32：把回调里「只置了标志」的两件事在这里落地 */
  if (g_pairWinLog) {
    uint32_t sec = g_pairWinLog;
    g_pairWinLog = 0;
    logf("pair window %lus", (unsigned long)sec);
  }

  if (!g_on) {
    if (g_advOn && g_adv) {
      g_adv->stop();
      g_advOn = false;
      logAdd("HID adv off");
    }
    return;
  }

  /* ★ v2.12：IRK 捕获的日志回主循环打（回调里格式化会踩穿 btc 栈）。 */
  if (g_irkNewPend) {
    g_irkNewPend = false;
    char ib[20];
    peerToStr(g_irkNewBda, ib, sizeof(ib));
    logf("smp irk captured id=%s", ib);
  }

  /* ★ v2.18：窗口/补配期过了就切回「配对不落盘」。 */
  if (g_bondModeUntil && (int32_t)(millis() - g_bondModeUntil) >= 0) {
    g_bondModeUntil = 0;
    secApply(false);
  }

  if (g_killPend) {
    g_killPend = false;
    uint8_t n = g_killN;
    g_killN = 0;
    for (uint8_t i = 0; i < n; i++) {
      KillEnt& k = g_killQ[i];
    char b[20];
      peerToStr(k.bda, b, sizeof(b));
      esp_err_t rc = esp_ble_remove_bond_device(k.bda);
      esp_err_t rc2 = ESP_OK;
      bool tried2 = false;
      if (k.idOk) {                       // 控制器常按身份地址存 bond，RPA 删不掉
        tried2 = true;
        rc2 = esp_ble_remove_bond_device(k.id);
      }
      if (rc != ESP_OK && (!tried2 || rc2 != ESP_OK))
        logf("bond del %s rc=%d/%d FAILED", b, (int)rc, (int)rc2);
      else
        logf("bond del %s rc=%d/%d ok", b, (int)rc, (int)rc2);
    }
    /* 删完立刻刷新条数：这个值参与 newPair/ltkOk 判定，等 10 秒节流会误判。 */
    g_bondCache = esp_ble_get_bond_device_num();
    if (g_bondCache < 0) g_bondCache = 0;
  }

  /* ★ v1.87：认证失败/被判定为冒充的链路，在主循环里断。 */
  if (g_killConnPend) {
    g_killConnPend = false;
    char b[20];
    peerToStr(g_killConnBda, b, sizeof(b));
    esp_ble_gap_disconnect(g_killConnBda);
    for (int i = 0; i < HID_MAX_PEER; i++) {
      if (g_peers[i].used && g_peers[i].connId == g_killConnId) {
        g_peers[i].enc = false;
        g_peers[i].trusted = false;
      }
    }
    logf("kill conn %s id=%u", b, (unsigned)g_killConnId);
  }

  /* ★ 3.54：禁连名单里的设备又连进来（系统自动回连 / 对方自己连回来）——
     立刻按地址断开这一条，别的手机链路不受影响。 */
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || !e.blocked || e.blockedKick) continue;
    e.blockedKick = true;
    e.enc = false;
    e.trusted = false;
    char b[20];
    peerToStr(e.bda, b, sizeof(b));
    esp_ble_gap_disconnect(e.bda);
    logf("HID block kick %s", b);
  }

  /* ★★★ v2.19：0x06 触发的修复窗口。只对一个地址开放 120 秒，
     删掉对不上的旧绑定（否则每次连上来都是同一个 0x06），切回可落盘模式。 */
  if (g_repairPend) {
    g_repairPend = false;
    char b[20];
    peerToStr(g_repairBda, b, sizeof(b));
    killQueuePush(g_repairBda, nullptr, false);
    g_repairUntil = millis() + 600000;
    if (!g_repairUntil) g_repairUntil = 1;
    pairTouchBondMode(615000);
    secApply(true);
    logf("repair window 10min for %s (stale key removed)", b);
  }

  /* ★ v1.56：绑定表查询从「每 500ms」改成「10 秒一次」。
     esp_ble_get_bond_device_num() 是同步调用，会往 btc_task 的队列里塞命令；
     以前它和 read_rssi（2Hz）、notify（2Hz）叠在一起，队列长期高水位，
     跑一两百秒就 panic 重启。绑定表只有在配对/删除时才会变，10 秒足够。 */
  static uint32_t bondQMono = 0;
  if (!bondQMono || millis() - bondQMono > 10000) {
    bondQMono = millis();
    g_bondCache = esp_ble_get_bond_device_num();
    if (g_bondCache < 0) g_bondCache = 0;
    /* ★★★ v2.09：绑定表快照 + 真身表回填。
       ① 快照：每台绑定打一行（地址 + 有没有 ID key）—— 其他用户日志里
          「bonds=2 但轮换地址 noentry」这种事，必须能看到绑定条目长什么样；
       ② 回填：绑定表里带 pid_key（IRK+真身）的直接入真身表 —— 覆盖
          升级前就配好的旧绑定，不用等它重新配对。 */
    static int lastSnap = -999;
    if (g_bondCache != lastSnap) {
      lastSnap = g_bondCache;
      if (g_bondCache > 0 && g_bondCache <= 16) {
        esp_ble_bond_dev_t lst[8];
        int n2 = g_bondCache < 8 ? g_bondCache : 8;
        if (esp_ble_get_bond_device_list(&n2, lst) == ESP_OK) {
          for (int i = 0; i < n2; i++) {
            char ab[20], ib[20] = "";
            peerToStr(lst[i].bd_addr, ab, sizeof(ab));
            const esp_ble_pid_keys_t& pk = lst[i].bond_key.pid_key;
            uint8_t mask = (uint8_t)lst[i].bond_key.key_mask;
            /* ★ v2.10：只认 key_mask 里的 ID key 位。
               以前还拿「irk[] 里有非零字节」兜底 —— 没有 ID key 时这块结构是脏数据，
               会把 no-irk 误报成 irk，接着把垃圾当 IRK 用，解析必然失败还查不出原因。 */
            bool hasPid = (mask & ESP_BLE_ID_KEY_MASK) != 0;
            if (hasPid) {
              rpaIrkRecord(pk.static_addr, pk.irk);
              peerToStr(pk.static_addr, ib, sizeof(ib));
            }
            logf("bond #%d %s mask=%02X%s%s%s", i, ab, mask,
                 hasPid ? " irk" : " no-irk",
                 (hasPid && ib[0]) ? " id=" : "",
                 (hasPid && ib[0]) ? ib : "");
            /* ★ v2.10 自检：bd_addr 是 RPA 又带真身 ⇒ 解析结果必须等于真身。
               ok  = IRK 与字节序都对，iOS 换地址能认回来；
               fail= IRK 缺失 / 结构没存 / ah() 口径不对 —— 三种原因的断点在下一层日志。 */
            if (hasPid && rpaIsRpa(lst[i].bd_addr)) {
              uint8_t got[6];
              bool ok = rpaResolve(lst[i].bd_addr, got) && memcmp(got, pk.static_addr, 6) == 0;
              logf("bond #%d %s ah=%d", i, ok ? "self-ok" : "self-fail", rpaAhMode());
            }
          }
        }
      }
      rpaFlush();
    }
  }

  /* ★ v1.43：新连上的设备「地址对不对」在主循环里判。
     这一步要读跨任务的 pub 快照（互斥量）并构造 String，放在 btc_task 的
     onConnect 里做就是拿 284 字节的余量去换一条日志；放在这里毫无风险。 */
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || e.addrChecked) continue;
    e.addrChecked = true;
    /* v2.07：addrOk 只剩诊断意义。地址每 15 分钟换一次，比不过很正常 ——
       它不再参与「是不是主人」的判断，「陌生设备」也不按这条报了。 */
    e.addrOk = false;
  }

  /* ★★★ v2.09：RPA → 真身解析（每条链路每 5 秒试一次，最多 4 次）。
     IRK 可能在连接之后才捕获（手机连上才跑 SMP），所以要重试；
     解析成功 = 认出这台手机是谁（绑定表里的那条真身）。 */
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || e.idOk || e.idTry >= 4) continue;
    /* ★ v2.10：只有 RPA 型地址才需要解析；public/静态地址直接放弃，别再空转 4 轮。 */
    if (!rpaIsRpa(e.bda)) { e.idTry = 4; continue; }
    if ((millis() - e.connMs) < (uint32_t)e.idTry * 5000UL + 500UL) continue;
    e.idTry++;
    if (rpaResolve(e.bda, e.idBda)) {
      e.idOk = true;
      char ab[20], ib[20];
      peerToStr(e.bda, ab, sizeof(ab));
      peerToStr(e.idBda, ib, sizeof(ib));
      logf("phone %s -> id %s (irk)", ab, ib);
    } else if (e.idTry >= 4) {
      /* ★ v2.10：解析不成功也要留证据（以前失败是静默的，日志里只有 noentry，
         根本分不清是「没收到 IRK」还是「口径不对」）。 */
      char ab[20];
      peerToStr(e.bda, ab, sizeof(ab));
      logf("phone %s no irk match (irkN=%d ah=%d)", ab, rpaIrkCount(), rpaAhMode());
    }
  }

  // ★ 认证通过后的可信判定：只看「这次加密用的是不是已经存在的那把密钥」。
  //   证据一：这条链路上跑过 SMP 配对（KEY_EVT）= 现场新配的；
  //   证据二：绑定表比连上时多了一条 = 也是现场新配的。
  //   两条都没有，说明本次是拿已保存的 LTK 加密 —— 抄 MAC 的人拿不出这把密钥。
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || !e.authPending) continue;
    e.authPending = false;
    /* ★★★ v1.89（2026-12-05「1.88 刷完反复连不上/反复重启」的真因）：
       v1.87 把认证回调里的 `e->enc = true` 删掉、改成「只记账，判定交给主循环」，
       但主循环这段忘了把 enc 置真 —— 全仓再没有第二处写 enc=true。
       结果：认证明明成功，enc 永远是 false ⇒
         · hidConnEncrypted() 恒假 → 所有命令被当成「未加密链路」拒掉（ERR:auth）；
         · trusted = ... 要求 enc ⇒ 永远不可信 ⇒ peerAny() 恒假，靠近不解锁；
         · 日志却还写着 "auth ok ... enc=1"，把人往反方向带（假日志比没日志更坏）。
       现在在这里真置位；后面的「窗口外新配的密钥一律作废」分支仍会把它清回 false。 */
    e.enc = true;
    /* ★ 3.05：主循环把这条链路判成「可用」 —— 分步耗时的第三步。 */
    tmsMark(TMS_TRUST);
    char b[20];
    peerToStr(e.bda, b, sizeof(b));

    if (!e.newPair && (e.pairSeen || g_bondCache > (int)e.bondsAtConn)) e.newPair = true;
    e.ltkOk = !e.newPair && g_bondCache > 0;
    e.bondedBefore = e.ltkOk;

    /* ★ v1.67：没按 BOOT 冒出来的一对新密钥，一律作废并删掉这条绑定。
       以前只在「已经指定了我的手机」时才拦，空白设备状态下陌生人现场配一把
       就能留在绑定表里；现在不分状态，窗口没开就不许新增绑定。
       唯一例外：刚在这台设备上完成过一次配对（15 秒内、同一地址）——
       安卓常常同时开两条链路（系统 HID + App），第二条会跟着再跑一次 SMP，
       不认它就会把自己刚写进去的绑定删掉，手机侧表现是「配到一半失败」。 */
    bool justProvisioned = (g_provMs && millis() - g_provMs < 15000 &&
                            memcmp(g_provBda, e.bda, 6) == 0);
    /* ★ v1.97：**凭 PIN 配对成功 = 授权本身**。
       以前窗口外冒出来的新绑定一律作废，等于「想重配必须跑去按 BOOT」；
       iOS 一旦丢掉绑定就会陷进「连上→被踢→再连→再被踢」的死循环。
       现在换成 Passkey Entry：只有输对 6 位 PIN 才可能拿到 MITM 的
       AUTH_CMPL，所以 e.mitm 为真时不再需要窗口。 */
    /* ★★★ v2.18：窗口外的新配对，一律拒绝 —— 而且不再有 mitm 豁免。
       v1.97 给 Passkey（MITM）留了「输对 PIN 就免窗口」的口子，但 v2.02 把
       PIN 整块删了，auth_mode 永远不带 MITM 位，e.mitm 恒为 false —— 那个口子
       实际是死代码，留着只会误导。现在只认窗口：没按 BOOT 就没有任何新钥匙。 */
    if (e.newPair && !pairWindowOpen() && !justProvisioned && !repairOpenFor(e.bda)) {
      e.enc = false;
      e.trusted = false;
      logf("auth newpair %s -> reject (no window) bonds=%d", b, (int)g_bondCache);
      authLedDeny();
      killQueuePush(e.bda, e.idBda, e.idOk);
      if (g_srv) g_srv->disconnect(e.connId);
      continue;
    }

    /* ★★★ v2.07（多台手机都能解锁）：可信 = 这条链路是拿「绑定表里已有的密钥」
       加密成功的。**不再比较地址**。
       原因：iOS / 安卓 / 鸿蒙的蓝牙地址都是 RPA，每 15 分钟换一次（规范推荐 900s）。
       原来 bdaIsTrusted() 拿当前地址和配置里存的旧地址做字符串比较，地址一换必然
       失配 —— 唯一的救场是「绑定表只剩一条就认」（bondCache<=1），一旦绑了第二台
       就彻底失效（靠近不解锁）。而「能拿得出 LTK」本身就是身份证明：控制器必须先
       用对端 IRK 把 RPA 解析回身份，才找得到这把密钥。
       于是绑定表就成了授权名单：谁在这台设备上配对成功过，谁就是主人。
       窗口内刚配好的那一台例外放行（否则按完 BOOT 当场不解锁、要走开再回来）。 */
    /* ★★★ v2.19：修复窗口里配对成功也算授权 —— 这是 0x06 之后唯一的自救路。
       陌生地址没有修复窗口，仍然过不来（v2.18 的挡人逻辑不变）。 */
    /* ★★★ 3.53（用户）：车机白名单只管「别把它当手机」——不参与授权。
       只要链路是加密认证过的（LTK / 窗口新配），一律 trusted，A:/W: 命令都能发。 */
    e.trusted = e.enc &&
                (e.ltkOk || (e.newPair && (pairWindowOpen() || repairOpenFor(e.bda))));
    /* ★★★ 3.07：手机这条链路一「可用」，立刻把射频让给车机。
       用户 2026-12-12：「手机检测到连接立马空出所有链路给车机，先确保车机连接；
       车机都不连接，再谈其他的连接有什么意义」。
       以前要等 keepTick 的 500ms 拍、再等 ARRIVE 的 2 秒稳定期才开始连车机；
       现在在「加密完成」这一拍就进优先窗 + 立刻排预热，把建链和认证全部
       塞进稳定计时里 —— 稳定期一到，车机链路已经是热的。 */
    if (e.trusted) {
      bleCarPrio(15000);
      bleWarmNow();
    }
    if (e.trusted) authLedOkay();
    /* v2.07：窗口内配对成功 = 这一台加入授权名单（绑定表本身就是名单）。
       地址仍然写进 trustaddr，但**只用于页面显示**「最后连上的那台」，
       不再参与任何可信判定。 */
    if (e.newPair && e.trusted) {
      cfgSetTrustAddr(String(b));
      memcpy(g_provBda, e.bda, 6);
      g_provMs = millis() ? millis() : 1;
      hidClosePairWindow();
      if (g_repairUntil) { g_repairUntil = 0; logf("repair done %s", b); }
      logf("paired %s -> bond added, window closed, bonds=%d", b, (int)g_bondCache);
    }
    logf("auth ok %s enc=%d ltk=%d pair=%d bonds=%d trusted=%d ps=%d am=%02X",
         b, (int)e.enc, (int)e.ltkOk, (int)e.newPair, (int)g_bondCache,
         (int)e.trusted, (int)e.pairSeen, (unsigned)e.authMode);
  }

  trustHealTick();   // v1.65：双连互踩 / 地址轮换后把唯一那条加密手机链路点亮

  // ★ v1.67：开机不再自动开任何窗口。
  //   以前空白设备（出厂 / USB 刷了整片镜像）会自动开 180 秒窗口，本意是
  //   「新机总得能配进去」，代价是窗口一开，旁边任何人拿手机连上就能读配置、
  //   发 A:unlock、刷固件 —— 刷完镜像的三分钟里车是敞开的。
  //   现在改成：只有物理按 BOOT 才开窗，其余时间一律不认。
  static bool bondChkDone = false;
  if (!bondChkDone && millis() > 6000) {
    bondChkDone = true;
    /* ★★★ v2.19（用户反馈：整片刷机后第二天起全员连不上、红灯常闪）：
       绑定表为空 = 本机一把钥匙都没有，这时候拒绝一切新配对只会把设备变砖：
       手机拿着旧钥匙连上来，我们回 0x06 → 安卓当场删掉自己的绑定 →
       下次它重新配对，又被「窗口外一律拒绝」挡回去，从此永久锁死。
       现在：开机发现 0 条绑定，自动开 60 秒一次性配对窗口（仅此一次，
       时间到自动关；已绑定的设备永远不需要它）。
       这是 v1.67 删掉的「空白设备自动开窗」的有限回归 —— 代价是刷机后
       第一分钟旁边的人也能配；收益是刷机/掉钥匙不再需要用户知道 BOOT。 */
    if (g_bondCache == 0) {
      logAdd("no bond -> auto pair window 60s");
      hidOpenPairWindow(60000);
    }
  }

  /* v1.56：read_rssi + notify 保活整块删除。
     判定只问「链路在不在」，链路层自己会维持连接事件；不再为了测量信号
     每 200~500ms 往手机发一个空报告，也就没有「陈值」这件事了。
     这一改动同时消掉了三个高频动作：read_rssi 请求、notify、以及每 500ms
     一次的绑定表查询（见下方 10 秒节流）—— 它们都在往 btc_task 的队列里
     塞命令，是「跑一阵就重启」的机械来源。 */

  // ★ v1.50：控制通道有人写入但链路还没加密 —— 立刻发起加密，别让 App 干等。
  if (g_nudgeConn != 0xFFFF) {
    uint16_t cid = g_nudgeConn;
    g_nudgeConn = 0xFFFF;
    for (int i = 0; i < HID_MAX_PEER; i++) {
      HidPeer& e = g_peers[i];
      if (!e.used || e.connId != cid || e.enc) continue;
      /* ★★★ v2.18：窗口外只给「绑定表里有 LTK」的设备催（拿已存密钥加密，
         不会现场配对）；陌生设备仍然不催。3.50 起不再只限窗口。 */
      if (!pairWindowOpen() && !repairOpenFor(e.bda) && !peerBonded(e)) break;
      char b[20];
      peerToStr(e.bda, b, sizeof(b));
      logf("auth nudge %s", b);
      esp_err_t er = esp_ble_set_encryption(e.bda, ESP_BLE_SEC_ENCRYPT);
      /* ★ v2.09：RPA 催不动（Bluedroid 绑定按配对那天的地址存，地址一轮换
         就查不到密钥）时，改拿 IRK 解析出的真身再催一次 —— 绑定表里存的那条
         可能就是真身地址。失败不致命，AUTH_CMPL 的结果才是判据。 */
      if (er != ESP_OK && e.idOk)
        esp_ble_set_encryption(e.idBda, ESP_BLE_SEC_ENCRYPT);
      break;
    }
  }

  // ★ 未加密的链路不算在场，也不许长期占着连接。
  //   这里只负责催加密和兜底超时；认不认这台，等 AUTH_CMPL 之后按密钥判定。
  uint32_t nowMs = millis();
  /* ★ v1.51：非认证时段 = 已指定我的手机、且绑定表里有密钥、且没开窗口。
     这个时段里未加密链路只活 1.5 秒（见下面的 grace）。 */
  bool locked = g_bondCache > 0 && !pairWindowOpen();

  /* ★ v3.10（豆包线）：车机入链识别pass（主循环任务，栈余量足，可做 AES）。
     车机用轮换 RPA 主动连进来时 bda 不等于真身/缓存/上次出连地址，旧代码认不出：
     · hidAnyUnenc 恒真 → blectl 加密门把 App 的读写全挡掉（「App 读不到数据」）；
     · 宽限一到 kick unenc → 车机每 8 秒断一次重连一次（「反复断连接」）；
     · 链路沿抖 → g_sawDown → ARRIVE → 反复解锁；重连风暴压 BTC_TASK → panic 重启。
     这里在主循环里把「cfg 真身命中 / IRK 解析出真身 / 扫描活地址命中」三种证据
     任一成立就记进 g_carLiveBda，isCarBda 随即全链路生效。 */
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || e.enc || isCarBda(e.bda)) continue;
    uint8_t id[6];
    bool hit = cfgCarHas(e.bda);
    if (!hit && rpaResolve(e.bda, id) && cfgCarHas(id)) {
      hit = true;
      e.idOk = true;
      memcpy(e.idBda, id, 6);
    }
    if (!hit) {
      char lv[20], s[20];
      bleCarLiveAddrInto(lv, sizeof(lv));
      peerToStr(e.bda, s, sizeof(s));
      hit = lv[0] && strcmp(lv, s) == 0;
    }
    if (hit) {
      memcpy(g_carLiveBda, e.bda, 6);
      g_carLiveMs = millis();
      logf("car inbound identified conn=%u", (unsigned)e.connId);
    }
  }

  cfgPushTick();   // ★ v3.11：订阅期间状态变化 100ms 内推给 App

  /* ★ v1.94：车机写下临时下车标志的那条链路 —— 回执已经发出去，300ms 后
     主动断开。它既不是手机也不该参与在场判定，占着连接槽只会挤掉真手机。 */
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || !e.carMark) continue;
    if (nowMs - e.carMs >= 300) {
      logf("away car peer drop conn=%u", (unsigned)e.connId);
      if (g_srv) g_srv->disconnect(e.connId);
      memset(&e, 0, sizeof(HidPeer));
    }
  }

  /* ★ v1.68：手机并发硬限 2 台，给车辆媒体蓝牙留一条连接槽。
     S3 的 ACL 上限是 4 条：车机 1 + 媒体 1 + 手机 2。手机再多连上来会把
     预留槽占掉，所以多出来的按「最后连上的先走」断开。
     车机的链路不加密、也不算手机，不参与这个限额。 */
  {
    int phoneN = 0;
    for (int i = 0; i < HID_MAX_PEER; i++)
      if (g_peers[i].used && !g_peers[i].carMark && !isCarBda(g_peers[i].bda)
            && !cfgCarHas(g_peers[i].bda)) phoneN++;
    while (phoneN > HID_PHONE_MAX) {
      /* ★ v2.09：踢人策略重排 —— 1954 日志里陌生人配对把已认证真手机踹下线两次
         （r=0x16），旧策略「踢最新」正好踢中刚重连回来的真手机。
         新优先级：① 非可信（陌生链路）② 未加密 ③ 上面都没有才踢最老的可信链路。
         绝不再按「最新」踢。 */
      HidPeer* victim = nullptr;
      uint32_t oldest = 0;
      for (int i = 0; i < HID_MAX_PEER; i++) {
        HidPeer& e = g_peers[i];
        if (!e.used || e.carMark || isCarBda(e.bda) || cfgCarHas(e.bda)) continue;
        if (victim) {
          bool vBad = !victim->trusted || !victim->enc;
          bool eBad = !e.trusted || !e.enc;
          if (eBad && !vBad) { victim = &e; continue; }        // 陌生优先
          if (eBad != vBad) continue;                          // 可信的让位
        }
        if (!victim || (int32_t)(e.connMs - oldest) < 0) { victim = &e; oldest = e.connMs; }
      }
      if (!victim) break;
      char b[20];
      peerToStr(victim->bda, b, sizeof(b));
      logf("kick slot-full %s (phone max %d tr=%d)", b, HID_PHONE_MAX,
           (int)victim->trusted);
      if (g_srv) g_srv->disconnect(victim->connId);
      memset(victim, 0, sizeof(HidPeer));
      phoneN--;
    }
  }

  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || e.enc) continue;
    /* ★ 3.54：禁连名单里的链路只等主循环断开，不催加密、不进宽限踢链。 */
    if (e.blocked) continue;
    uint32_t age = nowMs - e.connMs;

    // ★ 别抢在手机前面：安卓连上 HID 设备后会自己发起加密，
    //   两边同时发 SMP 会撞成「PIN 码或通行密钥不正确」。
    // 第一次等 1.2 秒（安卓连上 HID 后自己也会发起加密，别抢在它前面），
    // 之后按 3/6/12/24 秒退避，最多催 5 次。催太密会和手机那边的 SMP 撞车，
    // 撞出来就是手机上那句「PIN 码或通行密钥不正确」。
    static const uint16_t kBackoff[5] = {1200, 3000, 6000, 12000, 24000};
    bool first = (e.tries == 0);
    uint8_t bi = e.tries < 5 ? e.tries : 4;
    /* ★★★ v2.18（12-07 07:40：没按 BOOT 的华为也能配对）：
       旧条件是 `pairWindowOpen() || g_bondCache > 0` —— 只要本机绑过一台手机，
       就对**所有**新连上来的陌生设备发起 esp_ble_set_encryption(ESP_BLE_SEC_ENCRYPT)。
       这个 API 对未绑定设备的语义就是「现场开 SMP 配对」，Just Works 无 PIN，
       对方手机点一下就配上了 —— 陌生人拿到的门票是固件自己递过去的。
       现在只在本机确实处于配对窗口时催；窗口外一律不主动发起加密，
       已绑定的手机回连时会自己发起加密（07:40 日志：5.7s link → 5.9s auth cmpl，
       200ms 就是手机自己走完的，根本不需要我们催）。 */
    bool mayEnc = pairWindowOpen() || repairOpenFor(e.bda);
    /* ★★★ 3.08（用户 12-12「解锁上锁反应很慢」，日志实证）：
       车机链路（isCarBda）以前一律不催加密 —— 老结论是「车机不跑 SMP，催了会
       在车机屏弹配对框」。实测日志 0719 推翻这一半：车机重连后 auth ok k0，
       用 key slot 0 的 LTK 200ms 就加密完了，它本来就绑着。
       真正的病因是：车机首连 enc=0 → 我们既不催（这里排除）、扫描又拉满 100%
       占空比把 SMP 饿死 → 车机永远落不了地 → 白等 grace 10 秒才踢了重连
       （0719：ARRIVE 3580.7 → 真正发解锁 3593.4，12.6 秒全耗在这）。
       现在：车机只要在绑定表里（有 LTK）就主动催，拿的是已存密钥，
       不会弹配对框 —— 和「未绑定的陌生车机」是两回事，后者仍然不催。 */
    bool carPeer = isCarBda(e.bda);
    /* ★ 3.50：绑定表里已有 LTK 的设备（手机或车机）连接后都主动发起加密。
       不再假设「安卓连 HID 会自己加密」—— 只连配置通道的客户端（PAUSE）
       不会触发加密，固件加密门就把它读写全挡掉。firstMs 见下方。 */
    bool bondedPeer = peerBonded(e);
    /* ★★★ 3.21：车机也要「这个地址有 LTK」才催 —— 不是「本机绑过任何一台」。
       3.08 的 `g_bondCache > 0` 会让没绑定的车机地址也进 SMP（配对框 + GATT 撞车，
       见 bondHasAddr 上面那段现场）。有密钥才催，没密钥一律不碰：车机自己会发起，
       发起不了就让它保持未加密（3.10：车机入链永不踢）。 */
    bool carKeyed = carPeer && bondedPeer;
    bool mayEncNow = mayEnc || carKeyed || bondedPeer;
    if (mayEnc) e.encSkip = false;      // 开了窗口/修复期 → 允许重新判断
    if (carPeer && !carKeyed && !mayEnc) {
      if (!e.encSkip) {
        char b[20];
        peerToStr(e.bda, b, sizeof(b));
        logf("auth skip %s (car, no key)", b);
        e.encSkip = true;
      }
      continue;                          // 没密钥不催、也不进后面的宽限踢链
    }
    // 非认证时段：别等 1.2 秒，600ms 就催 —— 绑定过的手机照样一催就通。
    // 车机走更短的第一拍：它就在等这一下，300ms 不成就重试。
    // ★ 3.50：已绑定设备（尤其 PAUSE 只连配置通道的客户端）连接后立刻用已存 LTK
    // 发起加密（0ms），否则 APP 连上就 requestMtu+read，读时还没加密只能读到空。
    uint32_t firstMs = bondedPeer ? 0 : (carPeer ? 300 : (locked ? 600 : kBackoff[0]));
    bool due = first ? (age >= firstMs) : (nowMs - e.tryMs >= kBackoff[bi]);
    if (mayEncNow && !e.carMark && due && e.tries < 5) {
      e.tryMs = nowMs;
      if (e.tries < 255) e.tries++;
      char b[20];
      peerToStr(e.bda, b, sizeof(b));
      if (first) {
        // 有绑定 → 这一步就是拿保存的 LTK 加密；没绑定 → 会现场配对一次。
        // 这里只用来看日志，真正的判定在认证回调之后按 KEY_EVT / 绑定条数做。
        logf("auth req %s bonds=%d", b, (int)g_bondCache);
      }
      esp_err_t er = esp_ble_set_encryption(e.bda, ESP_BLE_SEC_ENCRYPT);
      /* ★ v2.09：真身兜底（同 auth nudge 那处） */
      if (er != ESP_OK && e.idOk)
        esp_ble_set_encryption(e.idBda, ESP_BLE_SEC_ENCRYPT);
      if (e.tries > 1 && e.tries <= 3) logf("auth retry %s #%d", b, (int)e.tries);
    }

    /* ★ v1.67：宽限按「有没有门票」分档，不再给陌生人 60 秒。
       ★ 3.08：车机从 10 秒缩到 3.5 秒 —— 它已经会被主动催加密（上面），
       3.5 秒足够走完 SMP；催不通就是这条链路真废了，立刻踢了重连比干等强。
       0719 日志：解锁 12.6 秒 / 锁车 34.4 秒全是这个 10 秒宽限在多轮叠加。
       · BOOT 窗口内：3 分钟，配对 + 写配置要时间
       · 有绑定：8 秒（iOS 重连后发起加密慢，v1.64 的结论，保留）
       · 没绑定又没开窗：1.2 秒。连上来只够握个手，随后立刻断开，
         期间任何读写都被 blectl 的加密门挡住。 */
    uint32_t grace;
    if (isCarBda(e.bda))        grace = 3500;
    else if (pairWindowOpen())  grace = 180000;
    else if (g_bondCache > 0)   grace = 8000;
    else                        grace = 1200;
    if (age < grace) continue;
    /* ★ v3.10（豆包线）：车机入链**永不踢**。它不跑 SMP 是常态，踢了只会
       断连-重连死循环（断连风暴压 BTC_TASK → panic；链路沿抖 → 反复解锁）。
       解锁/锁车走我们主动连出去的车机链路（ble_key），入链只承担临时下车
       标志等签名写入，未加密也不影响 App 通道（加密门已排除车机）。 */
    bool markedCar = peerIsMarkedCar(e) || isCarBda(e.bda);
    if (markedCar) continue;
    char b[20];
    peerToStr(e.bda, b, sizeof(b));
    authLedDeny();
    g_kickUnenc++;
    logf("kick unenc %s", b);
    if (g_srv) g_srv->disconnect(e.connId);
    memset(&e, 0, sizeof(HidPeer));
  }

  // ★ 以 controller 的真实连接数为准，清掉陈旧条目。
  //   断连事件里的地址类型（public/random）万一和连接时不一致，peerFind 就找不到，
  //   条目永远挂着 —— 现象就是「蓝牙明明断了，页面还显示连着，而且再也搜不到设备」。
  uint32_t live = g_srv ? g_srv->getConnectedCount() : 0;
  if (live == 0 && peerUsedAny()) {
    int n = 0;
    for (int i = 0; i < HID_MAX_PEER; i++) {
      if (g_peers[i].used) n++;
      memset(&g_peers[i], 0, sizeof(HidPeer));
    }
    g_peerStr[0] = 0;
    logf("peer stale clear %d", n);
  }

  if (peerAny()) {
    /* ★ v1.94：连着手机也保持可连接广播。
       现场 2026-12-05：车机播媒体蓝牙时，它自己的 BLE 广播会被系统静默掐掉，
       钥匙端在「人离开」那一拍只开 0.5s×2 的接收窗（日志 away MISS adv=0，
       一帧都没有）→ 照旧锁车，临时下车等于失效。
       唯一不依赖车机广播的路：车机点按钮时直接连上来写一条带签名的标志。
       为此这台设备必须在连着手机时也能被扫到 —— v1.65 的「一连就停广播」
       直接把这条路堵死了。
       代价：手机在场时也会被旁人扫到，多约 1% 空口占用。 */
    if (!g_advOk && millis() - g_advTryMs >= 1500) {
      if (g_advOn && g_adv) g_adv->stop();
      startAdv();
    }
    return;
  }

  // ★ 只在「不该在广播」的时候重开：重复 start 会让 adv 数据重配，
  //   可能有短暂空窗，反而害得手机回连不上。开机 8 秒补一次，防首次启动失败。
  //   判断用 g_advOk（controller 确认），不是 g_advOn（我们自己的意愿）：
  //   start() 没有返回值，被拒时只能靠这个事件知道。
  if (!g_advOk) {
    if (millis() - g_advTryMs >= 1500) {
      if (g_advOn && g_adv) g_adv->stop();   // 卡在「发了 start 却等不到确认」也要出手
      startAdv();
    }
    return;
  }
  // ★ 只补一次。以前这里把 bootRetryAt 清 0，下一拍又被重新武装，
  //   变成每 8 秒重启一次广播 —— 手机正想回连时广播被停掉重开，
  //   现象就是「明明配对过，就是不自动连」。
  if (!bootRetryDone && millis() >= bootRetryAt) {
    bootRetryDone = true;
    if (!g_advOk) {
      startAdv();
      logAdd("HID adv boot-retry");
    }
  }
}

/* ★ v2.43（2026-12-08 09:02 日志：手机连接超时断链 → 锁车链为了发 0x07 把车机
   连回来 → 车机链路同样是 enc=1 ltk=1 trusted=1 → 2 秒后被判「人回来了」→
   自己发 0x05 解锁）。
   peerAny() 分不出「人」和「车」：车机也会被我们连上来、也会过认证并被标可信。
   在场判定必须只认「不是车机」的那条 —— 车机链路的建立权在我们自己手里，
   它一旦算作在场，锁完必然满足解锁条件。
   判据只读 bool 和已有地址快照，跟 isCarBda 一样不做堆分配以外的动作。 */
bool hidPhoneConnected() {
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || !e.enc || !e.trusted) continue;
    if (e.carMark) continue;                 // 车机写临时下车标志的那条
    if (isCarBda(e.bda)) continue;           // 我们主动连出去的车机
    /* ★ v2.45：用户手动标记的车机 —— bda 和 IRK 真身两个都查。
       这条同时挡住「车机链路一直连着 → 判定永远认为人在车上 → 永远不锁车」。 */
    if (cfgCarHas(e.bda)) continue;
    if (e.idOk && cfgCarHas(e.idBda)) continue;
    return true;
  }
  return false;
}

/* ★ v2.45：away 自愈与命令解析用的两个查询。 */
bool hidConnAlive(uint16_t connId) {
  if (connId == 0xFFFF) return false;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (g_peers[i].used && g_peers[i].connId == connId) return true;
  }
  return false;
}

bool hidConnIsCar(uint16_t connId) {
  if (connId == 0xFFFF) return false;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || e.connId != connId) continue;
    if (cfgCarHas(e.bda)) return true;
    if (e.idOk && cfgCarHas(e.idBda)) return true;
  }
  return false;
}

/* ══════════════════════════════════════════════════════════════════════
   ★ v2.45：手机链路的 RSSI 读取（只给 prox 的「提前判离」用）
   ──────────────────────────────────────────────────────────────────────
   白名单车机、我们主动连的车机、以及 carMark 链路一律不算 —— 它们本来
   就不参与解锁/上锁，读它们的 RSSI 只会污染判定。
   ══════════════════════════════════════════════════════════════════════ */
int hidPhoneConnIds(uint16_t* out, int max) {
  int n = 0;
  for (int i = 0; i < HID_MAX_PEER && n < max; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || !e.enc || !e.trusted) continue;
    if (e.carMark || isCarBda(e.bda)) continue;
    /* ★ 监督修正（P3-2）：白名单车机要 bda 和 IRK 真身两个都查，
       和 hidPhoneConnected() / hidConnIsCar() 同一口径。原来只查 e.bda ——
       车机以 RPA 连进来时它在名单里查不到，于是被当成「手机」采样 RSSI，
       而车机就在车内、读数恒定很强 → 判离永远不成立，提前锁车直接失效。 */
    if (cfgCarHas(e.bda)) continue;
    if (e.idOk && cfgCarHas(e.idBda)) continue;
    out[n++] = e.connId;
  }
  return n;
}

bool hidAskRssi(uint16_t connId) {
  if (connId == 0xFFFF) return false;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || e.connId != connId) continue;
    return esp_ble_gap_read_rssi(e.bda) == ESP_OK;
  }
  return false;
}

int hidRssiOf(uint16_t connId) {
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || e.connId != connId) continue;
    return e.rssiMs ? e.rssi : -127;
  }
  return -127;
}

uint16_t hidItvMs() {
  uint16_t v = g_itvActual;
  if (!v) return 0;
  return (uint16_t)(v * 5 / 4);
}
uint32_t hidRssiAgoMs(uint16_t connId) {
  uint32_t now = millis() ? millis() : 1;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || e.connId != connId) continue;
    if (!e.rssiMs) return 0xFFFFFFFFUL;
    return now - e.rssiMs;
  }
  return 0xFFFFFFFFUL;
}

/* ★ 3.21：所有链路里最新一次 RSSI 回包距今多久。只给日志用，不参与判定。 */
uint32_t hidRssiNewestAgoMs() {
  uint32_t now = millis() ? millis() : 1;
  uint32_t best = 0xFFFFFFFFUL;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || !e.rssiMs) continue;
    uint32_t a = (uint32_t)(now - e.rssiMs);
    if (a < best) best = a;
  }
  return best;
}

/* ★ v1.49：按 conn_id 判断「这条链路能不能用控制通道」。
   只读 g_peers 里的 bool，不构造 String、不取锁 —— 这个函数会在 btc_task
   的写回调里被调用（栈只剩两三百字节），任何堆分配都会炸。 */
bool hidConnEncrypted(uint16_t connId) {
  if (connId == 0xFFFF) return false;
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].connId == connId) return g_peers[i].enc;
  return false;
}

/* 可信 = 这条链路经过了认证：本次加密用的是绑定表里已有的 LTK，或是窗口内
   现场新配成功的。★3.52：授权只看「认证过」这件事本身，不再看车机标记 ——
   用户在车机白名单里标过的地址（常常就是自己的手机），enc/ltkOk 都是真的，
   以前 trusted 被 peerIsMarkedCar 强制置 0，连带 A: 命令全部 ERR:auth。 */
bool hidConnTrusted(uint16_t connId) {
  if (connId == 0xFFFF) return false;
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].connId == connId)
      return g_peers[i].enc && (g_peers[i].ltkOk || g_peers[i].trusted);
  return false;
}

/* ★ v2.47：取这条链路的对端地址（瘦身，不做堆分配）。
   blectl 在认证“无秒数 W:away”时用它把对端自动认成车机（自愈白名单）。 */
/* ★ v2.47：地址转字符串（和日志里的口径一致），给 blectl 用。 */
void hidBdaToStr(const uint8_t* b, char* out, size_t cap) { peerToStr(b, out, cap); }

bool hidConnBda(uint16_t connId, uint8_t out[6]) {
  if (connId == 0xFFFF || !out) return false;
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].connId == connId) {
      memcpy(out, g_peers[i].bda, 6);
      return true;
    }
  return false;
}

/* 配对窗口：首次绑定 / 换手机时用户点了「设为我的手机」才会开，窗口内
   新配对的设备才允许写配置、信任、刷机这些高危命令。 */
bool hidPairWindowActive() { return pairWindowOpen(); }

/* 设备有没有指定「我的手机」。读的是主循环维护的缓存，btc_task 里也能安全调。 */

int hidPeerCount() { return peerCount(); }
bool hidAdvOn() { return g_advOn; }
uint8_t hidRunMode() { return g_runMode; }
/* ★ v2.04：广播失败计数 + 配置通道快档是否在跑（心跳里带出来，排障用）。 */
uint32_t hidAdvFailCnt() { return g_advFail; }
bool hidCfgFast() { return g_cfgActMs && (int32_t)(millis() - g_cfgActMs) < 6000; }

/* ★ v1.56：链路连续在线时长（毫秒）。判定层的「到场」只看它。
   0 = 没有可信链路。多台可信设备时取最长的那条（先连上的那条没断，
   就不能因为第二台刚连上把计时打回 0）。 */
/* ★★★ v3.04：改成取**最近**建立的那条可信链路。
   原来是 `d > best`（取最老）—— 手机 HID 主链路开机就连着，另一条车机链路
   十几秒后才连上；解锁/锁车的耗时会被算成主链路那十几秒甚至几十分钟，
   与「手机回来之后多久动作」完全无关。取最短的那条才是「刚连上的那条」。 */
uint32_t hidLinkUpMs() {
  uint32_t now = millis(), best = 0;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used || !g_peers[i].enc || !g_peers[i].trusted) continue;
    uint32_t d = now - g_peers[i].connMs;
    if (d && (!best || d < best)) best = d;
  }
  return best;
}

/* 最后一条可信链路的地址（日志用：谁给的「在场」）。 */
String hidBestPeer() {
  int idx = -1;
  uint32_t newest = 0;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used || !g_peers[i].enc || !g_peers[i].trusted) continue;
    if (idx < 0 || g_peers[i].connMs >= newest) { newest = g_peers[i].connMs; idx = i; }
  }
  if (idx < 0) return String("");
  char s[20];
  peerToStr(g_peers[idx].bda, s, sizeof(s));
  return String(s);
}

// 把「最近完成认证的那台」记成我的手机。
// 只认加密完成的连接：连上但没通过认证的设备不能成为钥匙。
// 顺带排掉车机地址 —— 车机也会绑 CarKeyLink，它比手机先连上时别记错。
// 返回 ""=成功；"bound-no-key"=绑定成功但这次没拿到密钥；其余为失败原因码。
String hidSetTrustHere() {
  int idx = -1;
  uint32_t newest = 0;
  bool anyLink = false, onlyCar = true;

  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used) continue;
    anyLink = true;
    if (isCarBda(g_peers[i].bda)) continue;   // 车机不是手机
    onlyCar = false;
    if (!g_peers[i].enc) continue;
    // 取信号最强的那台（手机就在手上）；同强度时取后连上的
    /* v1.56：没有信号值了，按「最后连上的那台」取（手机就在手上，
       后连上的就是当前这台）。 */
    if (idx < 0 || g_peers[i].connMs >= newest) {
      newest = g_peers[i].connMs;
      idx = i;
    }
  }

  if (idx < 0) {
    if (!anyLink) { logAdd("trust fail: no peer"); return "no-peer"; }
    if (onlyCar) { logAdd("trust fail: car only"); return "car"; }
    // 连上了但没走完加密：不再自动开窗（v1.69），让用户按 BOOT 再来。
    logAdd("trust fail: no encrypted peer");
    return "no-enc";
  }

  char s[20];
  peerToStr(g_peers[idx].bda, s, sizeof(s));
  cfgSetTrustAddr(String(s));
  cfgClearTrustKey();        // 旧版存过的密钥字节作废，别再让它左右判定
  // 这一台从此就是「我的手机」：它刚建的绑定就是以后比对的那把密钥。
  // 本次链路如果是现场刚配的（ltkOk=0），也当场按已验证处理，
  // 否则绑完还要再连一次才生效。
  g_peers[idx].ltkOk = true;
  g_pairUntil = 0;           // 绑定完成就立刻关窗口，别再放行新的配对
  /* ★ v2.07：授权名单 = 绑定表。这里把「此刻已加密、且不是车机」的链路全部
     标可信（手机经常双连：系统 HID 一条、App 数据链路一条，两条都要认）。
     地址不再参与判断，所以地址轮换后照样能点亮。 */
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used) continue;
    /* ★ 3.53：授权只看加密，不看车机白名单（白名单只管别当手机判在场）。 */
    bool ok = g_peers[i].enc;
    g_peers[i].trusted = ok;
    g_peers[i].addrOk = ok;
    if (ok) g_peers[i].ltkOk = true;
  }
  logf("trust set %s ltk=%d bonds=%d", s, (int)g_peers[idx].ltkOk, (int)g_bondCache);
  return String("");
}

/* ★ v1.65：可信自愈。
   有绑定、有已加密的手机链路、但一条都没被标可信 —— 这种状态等于「人在车前，
   设备却认为自己孤独」，表现就是不广播、不解锁、页面一直转。
   成因有三类：① 旧逻辑里双连互踩；② 手机换了随机地址，地址比对失效；
   ③ App 重启后先连上来抢了「最新」，另一条被清。
   这里只做最保守的一件事：恰好只有一条加密手机链路时，把它重新点亮。
   两条以上不猜（可能真有两台设备），留给人按 BOOT 重配。 */
static void trustHealTick() {
  if (!trustSet()) return;
  if (peerAny()) return;                 // 已经有可信链路，什么都不用做
  int cand = -1, n = 0;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || !e.enc) continue;
    n++;
    cand = i;
  }
  if (n != 1 || cand < 0) return;
  HidPeer& e = g_peers[cand];
  if (!e.ltkOk) return;                  // 只认「用已有密钥加密」，现场新配的不自愈
  if ((int32_t)(millis() - e.authMs) < 3000) return;   // 认证刚过，等主循环判完再说
  e.trusted = true;
  e.addrOk = true;
  char b[20];
  peerToStr(e.bda, b, sizeof(b));
  /* v2.07：不再把地址写回配置 —— 地址不是身份（每 15 分钟换一次），
     写进去只会让页面显示一个马上过期的值。 */
  logf("trust heal %s", b);
  refreshTrustCache();
}

void hidClearTrust() {
  cfgClearTrustAddr();
  cfgClearTrustKey();
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used) g_peers[i].trusted = false;
  logAdd("trust cleared");
}

void hidSetOn(bool on) {
  if ((bool)g_on == on) return;
  g_on = on;
  cfgSetHidEn(on);
  logf("HID set on=%d", (int)on);
}

uint32_t hidDiscAgoMs() {
  if (peerAny() || !g_discMs) return 0;
  return millis() - g_discMs;
}

/* ★ v1.94：车机写了 W:away=<sec>,<mode>,<sig> 并通过签名校验 → 标记这条链路。
   之后不再向它催加密（会在车机屏上弹配对框），300ms 后由主循环断开。
   车机播媒体蓝牙时自己的 BLE 广播会被系统掐掉，钥匙端在离开那一拍只开
   0.5 秒×2 的接收窗（现场 adv=0 一帧都听不到）—— 只能让它直接连上来写。 */

void hidRestartAdv() {
  if (g_adv) { g_adv->stop(); }
  g_advOn = false;
  g_advMs = 0;
  logAdd("HID adv restart");
}

/* ★ v2.41：有没有「连着但还没加密完」的对端链路。
   true = SMP 正在走（RPA 解析 / 密钥协商），这段时间整机别去扫车机 ——
   扫描把 SMP 饿死，enc 永远落不了地，宽限一到「kick unenc」把链路踢掉，
   表现就是「链路几秒一断」「OTA 传不动」，车机那边就是「解锁要等十几秒」。
   ★ 3.08：原来这里排除 isCarBda ——「车机不加密，等它没意义」。
   0719 日志推翻：车机是走 SMP 的（auth ok k0），而且它没加密完就一条控车帧
   都发不出去。排除它 = 车机加密期间扫描照样拉满 100% → 车机永远 enc=0。
   现在车机链路算进来：只要它在加密，扫描就让路。 */
bool hidAnyUnenc() {
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || e.enc || e.carMark) continue;
    if (e.blocked) continue;   // ★ 3.54：马上要被断开的链路不让扫描让路
    /* ★ 3.50：用户标成车机的入链不必等它加密（不是手机，加密门也不拦车机）。 */
    if (peerIsMarkedCar(e)) continue;
    /* ★ 3.08：车机只在「已经对它发过加密请求」时才算在加密。
       否则一条没 LTK 的车机（催不动）会让扫描永久停在 30%，
       反而更找不到它、更连不上 —— 那是个死循环。 */
    if (isCarBda(e.bda) && e.tries == 0) continue;
    return true;
  }
  return false;
}

/* ★ 3.54：解析 "AA:BB:CC:DD:EE:FF"（大小写、冒号/短横线都认）。 */
static bool parseMac6Hid(const String& s, uint8_t out[6]) {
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

/* ★ 3.54：只断目标这一台。地址命中 g_peers（GATTS 手机链路）就逐条按地址断；
   一条都没命中时也对目标地址发一次 GAP 断开 —— 可能是我们主动连出去的车机链路
   （不在 g_peers 里），按地址断只影响它自己。
   同时把 MAC 记进禁连名单：直到下一条控制指令之前，它连回来就断、车机也不自动重连。 */
int hidKickMac(const String& macIn) {
  String mac = macIn;
  mac.trim();
  uint8_t m[6];
  if (!parseMac6Hid(mac, m)) return -1;
  hidBlockAdd(m);
  int n = 0;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used) continue;
    bool same = (memcmp(e.bda, m, 6) == 0) || (e.idOk && memcmp(e.idBda, m, 6) == 0);
    if (!same) continue;
    /* 断开事件回来前的这几十毫秒里不能再算「在场/可信」 */
    e.enc = false;
    e.trusted = false;
    esp_ble_gap_disconnect(e.bda);
    n++;
  }
  if (n == 0) esp_ble_gap_disconnect(m);
  logf("HID kick %s n=%d blk=%d", mac.c_str(), n, hidBlockCount());
  return n;
}

int hidKick() {
  int n = 0;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used) continue;
    hidBlockAdd(e.bda);
    e.enc = false;
    e.trusted = false;
    esp_ble_gap_disconnect(e.bda);
    n++;
  }
  if (n) logf("HID kick all n=%d blk=%d", n, hidBlockCount());
  return n;
}

/* ★★★ v2.77：`hidRadioQuiet()` 已删除。
   它做的事是「停广播 + 把所有手机链路全断掉」，给 2.74/2.75/2.76 的
   WiFi 升级腾射频。三次现场崩溃（40056F0D / 40056F90，vaddr=1D，BTC_TASK
   StoreProhibited）全部落在「踢完链路、AP 开关、手机 0.3 秒回连」这条链上：
   协议栈还在消化 disconnect，新连接就进来了。
   2.77 起 AP 开关全程不碰 BLE，这个函数没有调用者，留着迟早被再拿去做
   「射频让路」，所以整段删掉。 */

int hidBonds() { return g_bondCache; }   // 主循环每拍刷新，页面读缓存

/* ★★★ v2.73（用户 2026-12-10「不允许把车蓝牙钥匙设定为临时下车的判据，
   只允许添加的是手机或者媒体蓝牙」）：
   白名单的准入判据从「谁都能写」改成「必须是一台真配对过的对端」。
   手机、车机媒体蓝牙都会走配对，必然在绑定表里；钥匙本机（CarKeyLink
   自己）和随手填进来的地址不在表里，一律进不去。
   这一条同时挡住两种会出大问题的写法：
     · 把钥匙自己标成车机 → 它从此「不参与解锁/上锁」+ 可发 W:away，
       等于把无感解锁整个关掉，还多出一个能拦锁车的来源；
     · 把别的钥匙/陌生设备填进去 → 临时下车判据来自车钥匙，不是人。 */
bool hidBondHas(const uint8_t* bda) {
  if (!bda) return false;
  int n = esp_ble_get_bond_device_num();
  if (n <= 0) return false;
  esp_ble_bond_dev_t* list = (esp_ble_bond_dev_t*)malloc(sizeof(esp_ble_bond_dev_t) * n);
  if (!list) return false;
  int cnt = n;
  bool hit = false;
  if (esp_ble_get_bond_device_list(&cnt, list) == ESP_OK) {
    for (int i = 0; i < cnt && i < n; i++) {
      if (memcmp(list[i].bd_addr, bda, 6) == 0) { hit = true; break; }
    }
  }
  free(list);
  return hit;
}

/* ★ v1.70：手机清单。
   以前页面只能显示「配对 N 条 + 一个地址」，实际有几台手机、哪台在线、
   哪台是「我的手机」全看不到，想撤掉其中一台只能 H:unpair 全清。
   这里返回绑定表 ∪ 当前在线链路：
     mac / bonded（绑定表里有密钥）/ conn（此刻连着）/ enc（这条链路已加密）
     / mine（就是「我的手机」那个地址）
   未绑定的陌生链路也要列出来 —— 不列就永远踢不掉它。 */
String hidPhonesJson() {
  int n = esp_ble_get_bond_device_num();
  if (n < 0) n = 0;
  String out = "[";
  bool first = true;
  bool seen[HID_MAX_PEER] = {false};

  if (n > 0) {
    esp_ble_bond_dev_t* list = (esp_ble_bond_dev_t*)malloc(sizeof(esp_ble_bond_dev_t) * n);
    if (list) {
      int cnt = n;
      if (esp_ble_get_bond_device_list(&cnt, list) == ESP_OK) {
        for (int i = 0; i < cnt; i++) {
          char b[20];
          peerToStr(list[i].bd_addr, b, sizeof(b));
          bool conn = false, enc = false;
          for (int k = 0; k < HID_MAX_PEER; k++) {
            HidPeer& e = g_peers[k];
            if (!e.used) continue;
            if (memcmp(e.bda, list[i].bd_addr, 6) != 0) continue;
            conn = true;
            enc = e.enc;
            seen[k] = true;
            break;
          }
          if (!first) out += ",";
          first = false;
          out += "{\"mac\":\"" + String(b) + "\"";
          out += ",\"bonded\":true";
          out += ",\"conn\":";
          out += conn ? "true" : "false";
          out += ",\"enc\":";
          out += enc ? "true" : "false";
          out += ",\"mine\":";
          /* v2.07：绑定表就是授权名单 —— 表里的每一条都是「已授权」，
             不再有「只有某一个地址算主人」这回事（地址每 15 分钟换一次）。 */
          out += "true";
          /* ★ v2.47：告诉前端“这条已经被标成车机”—— 前端不再靠自己缓存的
             白名单去比对（地址一换就对不上，车机行会被画成「离线且未标记」）。 */
          out += ",\"car\":";
          out += cfgCarHas(list[i].bd_addr) ? "true" : "false";
          out += ",\"blk\":";
          out += hidConnBlocked(list[i].bd_addr) ? "true" : "false";
          out += "}";
        }
      }
      free(list);
    }
  }

  /* 在线但不在绑定表里的链路（陌生人 / 手机侧留了旧绑定但设备侧没有）。 */
  for (int k = 0; k < HID_MAX_PEER; k++) {
    HidPeer& e = g_peers[k];
    if (!e.used || seen[k]) continue;
    char b[20];
    peerToStr(e.bda, b, sizeof(b));
    if (!first) out += ",";
    first = false;
    out += "{\"mac\":\"" + String(b) + "\"";
    out += ",\"bonded\":false";
    out += ",\"conn\":true";
    out += ",\"enc\":";
    out += e.enc ? "true" : "false";
    out += ",\"mine\":false";
    out += ",\"car\":";
    out += (cfgCarHas(e.bda) || (e.idOk && cfgCarHas(e.idBda))) ? "true" : "false";
    out += ",\"blk\":";
    out += hidConnBlocked(e.bda) ? "true" : "false";
    out += "}";
  }

  out += "]";
  return out;
}

/* ★ v1.70：按地址取消单台授权。
   绑定了 → 删这条绑定；同时是「我的手机」→ 信任地址一起清掉
   （否则地址留着、密钥没了，设备会一直「已指定我的手机但 0 条绑定」）。
   在线就顺手断开，下一次回连没有密钥自然进不来。 */
int hidRemoveBondMac(const String& mac) {
  uint8_t m[6];
  if (sscanf(mac.c_str(), "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx",
             &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6) return 0;

  bool wasMine = cfgTrustAddr().equalsIgnoreCase(mac);
  int done = (esp_ble_remove_bond_device(m) == ESP_OK) ? 1 : 0;

  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used) continue;
    if (memcmp(e.bda, m, 6) != 0) continue;
    e.trusted = false;
    e.addrOk = false;
    e.ltkOk = false;
    esp_ble_gap_disconnect(e.bda);
  }

  if (wasMine) {
    cfgClearTrustAddr();
    cfgClearTrustKey();
    g_peerStr[0] = 0;
  }
  g_bondCache = esp_ble_get_bond_device_num();
  if (g_bondCache < 0) g_bondCache = 0;
  logf("unbond %s done=%d mine=%d bonds=%d", mac.c_str(), done, (int)wasMine, (int)g_bondCache);
  return done;
}

int hidClearBonds() {
  int n = esp_ble_get_bond_device_num();
  if (n <= 0) return 0;
  esp_ble_bond_dev_t* list = (esp_ble_bond_dev_t*)malloc(sizeof(esp_ble_bond_dev_t) * n);
  if (!list) return 0;
  int cnt = n;
  int done = 0;
  if (esp_ble_get_bond_device_list(&cnt, list) == ESP_OK) {
    for (int i = 0; i < cnt; i++) {
      if (esp_ble_remove_bond_device(list[i].bd_addr) == ESP_OK) done++;
    }
  }
  free(list);
  g_peerStr[0] = 0;
  cfgClearTrustAddr();
  cfgClearTrustKey();
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used) continue;
    g_peers[i].trusted = false;
    g_peers[i].addrOk = false;
  }
  /* ★ v1.69：这里原来会自动开 5 分钟窗口（「清完就是准备重配」）。
     结果就是 App 里点一下「重新配对」，不按 BOOT 也能在系统蓝牙里直接配对、
     直接控车 —— 物理授权被绕过了。现在清完只留一句日志，等用户按 BOOT。
     App 的提示文案本来就是「按一下设备上的 BOOT 键（灯闪 60 秒）」，
     是代码在偷偷放水。 */
  g_bondCache = 0;
  logAdd("bonds cleared -> press BOOT");
  logf("HID bonds cleared %d", done);
  return done;
}

/* ★ v1.20：键盘 input report 当前 8 字节，hex。
   作用只有一个 —— 「屏幕自己动」到底是不是这台设备发按键，看这里是不是全 00。 */
String hidKeysHex() {
  if (!g_inReport) return String("-");
  std::string v = g_inReport->getValue();
  String s = "";
  char hb[4];
  for (size_t i = 0; i < v.size() && i < 8; i++) {
    snprintf(hb, sizeof(hb), "%02X", (uint8_t)v[i]);
    s += hb;
  }
  return s.length() ? s : String("-");
}

String hidStatusJson() {
  String keysHex = hidKeysHex();

  String j = "{";
  j += "\"on\":" + String(g_on ? "true" : "false") + ",";
  j += "\"keys\":\"" + keysHex + "\",";
  j += "\"conn\":" + String(peerAny() ? "true" : "false") + ",";
  j += "\"link\":" + String(peerLinkCount()) + ",";
  j += "\"encN\":" + String(peerEncCount()) + ",";
  j += "\"peers\":" + String(peerCount()) + ",";
  j += "\"linkMs\":" + String(hidLinkUpMs()) + ",";
  j += "\"links\":" + String(g_links) + ",";
  j += "\"bonds\":" + String(hidBonds()) + ",";
  j += "\"peer\":\"" + String(g_peerStr) + "\",";
  j += "\"best\":\"" + hidBestPeer() + "\",";
  j += "\"trust\":\"" + cfgTrustAddr() + "\",";
  j += "\"ltk\":" + String(peerLtkAny() ? "true" : "false") + ",";
  j += "\"adv\":" + String(g_advOn ? "true" : "false") + ",";
  j += "\"advFail\":" + String(g_advFail) + ",";
  /* v1.64：回连诊断。advInt = 当前广播间隔(ms)，itv = 手机实际给的连接间隔(ms)，
     kick = 因「未加密超时」被踢的次数（iPhone 回连失败时会一直涨）。 */
  j += "\"advInt\":" + String((unsigned)(g_advItv * 5 / 8)) + ",";
  j += "\"itv\":" + String((unsigned)(g_itvActual * 5 / 4)) + ",";
  j += "\"kick\":" + String(g_kickUnenc) + ",";
  /* v1.63：modem sleep 状态。slp = esp_bt_sleep_enable() 返回码（0 = 已开，
     0x106 = 控制器不支持，-1 = 还没调），slpOn = 目前是否允许睡。 */
  j += "\"slp\":" + String(g_slpRet) + ",";
  j += "\"slpOn\":" + String(g_slpOn ? "true" : "false") + ",";
  j += "\"discAgo\":" + String(hidDiscAgoMs() / 1000);
  j += "}";
  return j;
}

/* ★ v2.42：给 prox 判定用 —— 最近一次手机链路断开的原因码与时刻。
   0x08 = 连接超时（人走出射频范围，控制器丢满 6 秒包才宣告断链）
   0x16/0x13 = 对端主动断（手机自己断的，没有那 6 秒延迟） */
uint8_t  hidLastGoneReason()      { return g_lastGoneReason; }
uint32_t hidLastGoneMs()          { return g_lastGoneMs; }
/* 连接超时窗口（毫秒）：LINK_SUP_TOUT 单位 10ms，这里是被控制器真正等待的时长。 */
uint32_t hidLinkTimeoutMs()       { return (uint32_t)LINK_SUP_TOUT * 10UL; }
