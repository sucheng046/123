#ifndef RPA_H
#define RPA_H

#include <stdint.h>

/* ══════════════════════════════════════════════════════════════════
   ★★★ v2.09：手机 RPA → 真身（IRK 解析）

   iOS 每 15 分钟换一次广播地址（RPA），Bluedroid 的绑定条目按「配对那天的
   地址」存，地址一换就查不到密钥 —— 手机表现是连上后加密起不来、秒断循环。
   配对时手机会把 IRK + 真身地址（identity）交给我们（SMP ID key）；
   拿 IRK 做一次 AES 就能把任意新 RPA 解析回真身 —— 这和主线 App 认车用
   「广播厂商数据真身」（BydBleSignClient.mfrIdentityMac）是同一个思路：
   地址会变，真身不变。

   全部纯软件实现，不碰协议栈的隐私/解析开关（那会改变本机广播地址行为，
   有把老安卓用户挡在门外的风险）——安卓稳定地址走原有字符串路径，零变化。 */

#define RPA_IRK_MAX 8   // 真身表容量（绑定表上限 15，实际每家 ≤3 台手机）

bool rpaIsRpa(const uint8_t bda[6]);   // 首字节高两位 = 01（RPA 型地址）

// 启动时从 NVS 载入真身表
void rpaIrkLoad();

// 记录/更新一条真身（id=真身地址，irk=配对时手机分发的 IRK）。内存立即生效，
// 落盘走脏标记，由主循环节流执行（别在蓝牙回调里写 NVS）。true=有变化。
bool rpaIrkRecord(const uint8_t id[6], const uint8_t irk[16]);

// 脏标记落盘（主循环调用，10s 节流）
void rpaFlush();

int rpaIrkCount();

/* RPA → 真身。bda 是本轮连接的地址，outId 返回绑定表里那条真身。
   返回 false = 表里没人认识这个 RPA（维持原样处理，失败方向是「不认」，不误认）。 */
bool rpaResolve(const uint8_t bda[6], uint8_t outId[6]);

/* ★ v2.10：自检用 —— 当前已验证的 ah() 字节序口径（-1 = 还没验证过）。
   绑定条目里 bd_addr 是 RPA、static_addr 是真身时，rpaResolve(bd_addr)
   应该正好还原出 static_addr；对不上就说明 IRK 或口径有问题，日志里直接看得见。 */
int rpaAhMode();

#endif
