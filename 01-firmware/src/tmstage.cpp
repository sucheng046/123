#include "tmstage.h"
#include <Arduino.h>

/* 0 表示「本次开机没发生过」。millis() 恰好为 0 的极端情形按 1 记。 */
static uint32_t g_tms[TMS_N];

void tmsMark(uint8_t st) {
  if (st >= TMS_N) return;
  uint32_t now = millis();
  g_tms[st] = now ? now : 1;
}

uint32_t tmsAt(uint8_t st) {
  if (st >= TMS_N) return 0;
  return g_tms[st];
}

void tmsClear() {
  for (int i = 0; i < TMS_N; i++) g_tms[i] = 0;
}

const char* tmsName(uint8_t st) {
  switch (st) {
    case TMS_PH_CONN:  return "phone_conn";
    case TMS_PH_ENC:   return "phone_enc";
    case TMS_TRUST:    return "trust";
    case TMS_ARRIVE:   return "arrive";
    case TMS_CAR_CONN: return "car_conn";
    case TMS_CAR_AUTH: return "car_auth";
    case TMS_TX:       return "tx";
    case TMS_ACK:      return "ack";
    case TMS_THR:      return "thr";
    case TMS_AWAY:     return "away";
  }
  return "?";
}
