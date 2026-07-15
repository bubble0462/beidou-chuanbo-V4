/*
 * test_bd2_parser.c
 * bd2_parser 的 $BDFKI 应答帧解析单元测试。
 * 编译：
 *   gcc -std=c99 -Wall -Wextra -I Tests/stubs -I Protocol/Inc -I Bsp/Inc \
 *       Tests/test_bd2_parser.c Protocol/Src/bd2_parser.c Protocol/Src/bd2_frame.c \
 *       -o test_bd2_parser
 *
 * 桩：App_FinishBd2Tx（返回可控 kind + 计数）、StatusLed_NotifyBdfkiResult
 * （计数 + 记录 result）。App_IsValidNmeaChecksum 用真实实现（bd2_frame.c），
 * 故测试帧必须带正确 NMEA 校验和才能进入解析分支。
 */
#include "bd2_parser.h"
#include "bd2_tx.h"
#include "uart_line.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* ---------- 桩 ---------- */
static app_bd2_tx_kind_t g_finishReturnKind = APP_BD2_TX_NONE;
static int g_finishCallCount = 0;
static int g_notifyCallCount = 0;
static uint8_t g_lastNotifyResult = 0xFFU;

app_bd2_tx_kind_t App_FinishBd2Tx(void)
{
  g_finishCallCount++;
  return g_finishReturnKind;
}
void StatusLed_NotifyBdfkiResult(uint8_t result)
{
  g_notifyCallCount++;
  g_lastNotifyResult = result;
}

/* ---------- 辅助：构造带正确校验和的 BDFKI 帧 ---------- */
static uint8_t Ref_Xor(const char *s)
{
  uint8_t cs = 0U;
  while (*s != '\0') { cs ^= (uint8_t)((unsigned char)*s); s++; }
  return cs;
}

/* 构造 "$BDFKI,130727,1,<rc>,<tail>*CS" 形式的合法帧 */
static void Make_Bdfki(char rc, const char *tail, char *out, size_t outSize)
{
  char body[160];
  uint8_t cs;
  snprintf(body, sizeof(body), "BDFKI,130727,1,%c,%s", rc, tail);
  cs = Ref_Xor(body);
  snprintf(out, outSize, "$%s*%02X", body, cs);
}

static void Fill_Msg(app_line_msg_t *msg, const char *frame)
{
  memset(msg, 0, sizeof(*msg));
  msg->source = (uint8_t)APP_UART_SOURCE_RD;
  msg->length = (uint16_t)strlen(frame);
  strncpy((char *)msg->data, frame, APP_MAX_LINE_SIZE);
}

static void Reset_Counters(void)
{
  g_finishReturnKind = APP_BD2_TX_NONE;
  g_finishCallCount = 0;
  g_notifyCallCount = 0;
  g_lastNotifyResult = 0xFFU;
}

/* 测试 1：非 RD 来源忽略 */
static void test_ignores_non_rd_source(void)
{
  app_line_msg_t msg;
  char frame[128];
  Reset_Counters();
  Make_Bdfki('Y', "0", frame, sizeof(frame));
  Fill_Msg(&msg, frame);
  msg.source = (uint8_t)APP_UART_SOURCE_BT;
  App_ProcessBdfkiStatus(&msg);
  assert(g_finishCallCount == 0);
  assert(g_notifyCallCount == 0);
}

/* 测试 2：非 BDFKI 前缀忽略 */
static void test_ignores_non_bdfki_prefix(void)
{
  app_line_msg_t msg;
  char frame[128];
  Reset_Counters();
  snprintf(frame, sizeof(frame), "$BDTXR,xxx*%02X", Ref_Xor("BDTXR,xxx"));
  Fill_Msg(&msg, frame);
  App_ProcessBdfkiStatus(&msg);
  assert(g_finishCallCount == 0);
  assert(g_notifyCallCount == 0);
}

/* 测试 3：BDFKI 前缀但校验和错忽略 */
static void test_ignores_bad_checksum(void)
{
  app_line_msg_t msg;
  char frame[128];
  size_t n;
  Reset_Counters();
  Make_Bdfki('Y', "0", frame, sizeof(frame));
  n = strlen(frame);
  /* 翻转校验和末位字符，必导致校验失败 */
  frame[n - 1U] = (frame[n - 1U] == 'A') ? 'B' : 'A';
  Fill_Msg(&msg, frame);
  App_ProcessBdfkiStatus(&msg);
  assert(g_finishCallCount == 0);
  assert(g_notifyCallCount == 0);
}

/* 测试 4：Y 应答 + SAFE 事务 → 通知 result=1 */
static void test_accepts_Y_notifies_safe(void)
{
  app_line_msg_t msg;
  char frame[128];
  Reset_Counters();
  g_finishReturnKind = APP_BD2_TX_SAFE;
  Make_Bdfki('Y', "0", frame, sizeof(frame));
  Fill_Msg(&msg, frame);
  App_ProcessBdfkiStatus(&msg);
  assert(g_finishCallCount == 1);
  assert(g_notifyCallCount == 1);
  assert(g_lastNotifyResult == 1U);
}

/* 测试 5：N 应答 + SOS 事务 → 通知 result=0 */
static void test_accepts_N_notifies_sos(void)
{
  app_line_msg_t msg;
  char frame[128];
  Reset_Counters();
  g_finishReturnKind = APP_BD2_TX_SOS;
  Make_Bdfki('N', "1", frame, sizeof(frame));
  Fill_Msg(&msg, frame);
  App_ProcessBdfkiStatus(&msg);
  assert(g_finishCallCount == 1);
  assert(g_notifyCallCount == 1);
  assert(g_lastNotifyResult == 0U);
}

/* 测试 6：OTHER 事务 → 调 Finish 但不通知 LED */
static void test_other_kind_finishes_without_notify(void)
{
  app_line_msg_t msg;
  char frame[128];
  Reset_Counters();
  g_finishReturnKind = APP_BD2_TX_OTHER;
  Make_Bdfki('Y', "0", frame, sizeof(frame));
  Fill_Msg(&msg, frame);
  App_ProcessBdfkiStatus(&msg);
  assert(g_finishCallCount == 1);
  assert(g_notifyCallCount == 0);
}

/* 测试 7：NONE（空闲）→ 调 Finish 但不通知 */
static void test_none_kind_finishes_without_notify(void)
{
  app_line_msg_t msg;
  char frame[128];
  Reset_Counters();
  g_finishReturnKind = APP_BD2_TX_NONE;
  Make_Bdfki('Y', "0", frame, sizeof(frame));
  Fill_Msg(&msg, frame);
  App_ProcessBdfkiStatus(&msg);
  assert(g_finishCallCount == 1);
  assert(g_notifyCallCount == 0);
}

/* 测试 8：小写 y 接受 */
static void test_accepts_lowercase_y(void)
{
  app_line_msg_t msg;
  char frame[128];
  Reset_Counters();
  g_finishReturnKind = APP_BD2_TX_SAFE;
  Make_Bdfki('y', "0", frame, sizeof(frame));
  Fill_Msg(&msg, frame);
  App_ProcessBdfkiStatus(&msg);
  assert(g_notifyCallCount == 1);
  assert(g_lastNotifyResult == 1U);
}

/* 测试 9：第3逗号后非 Y/N → 不 Finish 不通知 */
static void test_rejects_unknown_third_field(void)
{
  app_line_msg_t msg;
  char frame[128];
  Reset_Counters();
  g_finishReturnKind = APP_BD2_TX_SAFE;
  Make_Bdfki('X', "0", frame, sizeof(frame));
  Fill_Msg(&msg, frame);
  App_ProcessBdfkiStatus(&msg);
  assert(g_finishCallCount == 0);
  assert(g_notifyCallCount == 0);
}

/* 测试 10：前导空白/\r\n 被跳过后仍识别 */
static void test_skips_leading_whitespace(void)
{
  app_line_msg_t msg;
  char frame[140];
  char bdfki[128];
  Reset_Counters();
  g_finishReturnKind = APP_BD2_TX_SOS;
  Make_Bdfki('N', "1", bdfki, sizeof(bdfki));
  snprintf(frame, sizeof(frame), " \r\n%s", bdfki);
  Fill_Msg(&msg, frame);
  App_ProcessBdfkiStatus(&msg);
  assert(g_notifyCallCount == 1);
  assert(g_lastNotifyResult == 0U);
}

/* 测试 11：Y 后直接 '*'（无第4逗号）接受 */
static void test_y_followed_by_asterisk(void)
{
  app_line_msg_t msg;
  char body[160];
  char frame[170];
  uint8_t cs;
  Reset_Counters();
  g_finishReturnKind = APP_BD2_TX_SAFE;
  snprintf(body, sizeof(body), "BDFKI,130727,1,Y");   /* 无尾逗号 */
  cs = Ref_Xor(body);
  snprintf(frame, sizeof(frame), "$%s*%02X", body, cs);
  Fill_Msg(&msg, frame);
  App_ProcessBdfkiStatus(&msg);
  assert(g_notifyCallCount == 1);
  assert(g_lastNotifyResult == 1U);
}

/* 测试 12：NULL msg 忽略 */
static void test_null_msg_ignored(void)
{
  Reset_Counters();
  App_ProcessBdfkiStatus(NULL);
  assert(g_finishCallCount == 0);
  assert(g_notifyCallCount == 0);
}

int main(void)
{
  test_ignores_non_rd_source();             puts("[PASS] ignores_non_rd_source");
  test_ignores_non_bdfki_prefix();          puts("[PASS] ignores_non_bdfki_prefix");
  test_ignores_bad_checksum();              puts("[PASS] ignores_bad_checksum");
  test_accepts_Y_notifies_safe();           puts("[PASS] accepts_Y_notifies_safe");
  test_accepts_N_notifies_sos();            puts("[PASS] accepts_N_notifies_sos");
  test_other_kind_finishes_without_notify(); puts("[PASS] other_kind_finishes_without_notify");
  test_none_kind_finishes_without_notify(); puts("[PASS] none_kind_finishes_without_notify");
  test_accepts_lowercase_y();               puts("[PASS] accepts_lowercase_y");
  test_rejects_unknown_third_field();       puts("[PASS] rejects_unknown_third_field");
  test_skips_leading_whitespace();          puts("[PASS] skips_leading_whitespace");
  test_y_followed_by_asterisk();            puts("[PASS] y_followed_by_asterisk");
  test_null_msg_ignored();                  puts("[PASS] null_msg_ignored");

  puts("\n=== all 12 bd2_parser tests passed ===");
  return 0;
}
