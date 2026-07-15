/*
 * test_bd2_tx.c
 * bd2_tx 单槽事务状态机单元测试。
 * 编译：
 *   gcc -std=c99 -Wall -Wextra -I Tests/stubs -I Protocol/Inc \
 *       Tests/test_bd2_tx.c Protocol/Src/bd2_tx.c -o test_bd2_tx
 *
 * 桩（Tests/stubs/）：taskENTER/EXIT_CRITICAL（空操作）、main.h 的 HAL_GetTick
 * （返回可控 g_testTick）、status_led.h 的 Notify*（计数器）。
 *
 * 局限说明：单线程 host 测试无法捕获真正的 TOCTOU 竞态（需多线程抢占临界区）。
 * 本测试保证事务槽状态机的功能性正确（互斥/清槽/超时/通知/复用），作为回归
 * 保护；TOCTOU 防护本身靠 bd2_tx.c 内 check+finish 合并进同一临界区，已由
 * 代码审查确认（见 .ai/IMPLEMENTATION.md 与 memory v4-status-led-transaction）。
 */
#include "bd2_tx.h"

#include <assert.h>
#include <stdio.h>
#include <stdint.h>

/* ---------- 桩实现 ---------- */
static uint32_t g_testTick = 0U;
static uint32_t g_safeFailCount = 0U;
static uint32_t g_sosFailCount = 0U;

uint32_t HAL_GetTick(void) { return g_testTick; }
void StatusLed_NotifySafeDispatchFailed(void) { g_safeFailCount++; }
void StatusLed_NotifySosDispatchFailed(void) { g_sosFailCount++; }
void StatusLed_NotifyBdfkiResult(uint8_t result) { (void)result; /* parser 测试用 */ }

/* bd2_tx.c 内部 ACK 超时（未导出，测试侧硬编码须与实现一致 = 30000ms） */
#define TEST_ACK_TIMEOUT_MS 30000U

static void Reset_State(void)
{
  App_FinishBd2Tx();   /* 幂等清槽 */
  g_safeFailCount = 0U;
  g_sosFailCount = 0U;
  g_testTick = 0U;
}

/* 测试 1：空闲时 Begin 成功 */
static void test_begin_succeeds_on_idle(void)
{
  Reset_State();
  assert(App_BeginBd2Tx(APP_BD2_TX_SAFE) == 1U);
  assert(App_CurrentBd2TxKind() == APP_BD2_TX_SAFE);
}

/* 测试 2：已有事务时 Begin 被拒，原事务不受影响 */
static void test_begin_rejected_when_busy(void)
{
  Reset_State();
  assert(App_BeginBd2Tx(APP_BD2_TX_OTHER) == 1U);
  assert(App_BeginBd2Tx(APP_BD2_TX_SOS) == 0U);
  assert(App_CurrentBd2TxKind() == APP_BD2_TX_OTHER);
}

/* 测试 3：Finish 返回当前 kind 并清槽 */
static void test_finish_returns_kind_and_clears(void)
{
  Reset_State();
  App_BeginBd2Tx(APP_BD2_TX_SOS);
  assert(App_FinishBd2Tx() == APP_BD2_TX_SOS);
  assert(App_CurrentBd2TxKind() == APP_BD2_TX_NONE);
}

/* 测试 4：空闲 Finish 返回 NONE */
static void test_finish_on_idle_returns_none(void)
{
  Reset_State();
  assert(App_FinishBd2Tx() == APP_BD2_TX_NONE);
}

/* 测试 5：未到超时（差 1ms）Expire 不动槽、不通知 */
static void test_expire_before_timeout_keeps_slot(void)
{
  Reset_State();
  g_testTick = 1000U;
  assert(App_BeginBd2Tx(APP_BD2_TX_SAFE) == 1U);
  g_testTick = 1000U + TEST_ACK_TIMEOUT_MS - 1U;   /* 差 29999 */
  App_ExpireBd2Tx();
  assert(App_CurrentBd2TxKind() == APP_BD2_TX_SAFE);
  assert(g_safeFailCount == 0U);
}

/* 测试 6：到超时 Expire 清 SAFE 槽并通知 SAFE 失败 */
static void test_expire_timeout_safe_notifies(void)
{
  Reset_State();
  g_testTick = 1000U;
  App_BeginBd2Tx(APP_BD2_TX_SAFE);
  g_testTick = 1000U + TEST_ACK_TIMEOUT_MS;        /* 差 30000 */
  App_ExpireBd2Tx();
  assert(App_CurrentBd2TxKind() == APP_BD2_TX_NONE);
  assert(g_safeFailCount == 1U);
  assert(g_sosFailCount == 0U);
}

/* 测试 7：到超时 Expire 清 SOS 槽并通知 SOS 失败 */
static void test_expire_timeout_sos_notifies(void)
{
  Reset_State();
  g_testTick = 5000U;
  App_BeginBd2Tx(APP_BD2_TX_SOS);
  g_testTick = 5000U + TEST_ACK_TIMEOUT_MS + 1000U; /* 远超 */
  App_ExpireBd2Tx();
  assert(App_CurrentBd2TxKind() == APP_BD2_TX_NONE);
  assert(g_sosFailCount == 1U);
  assert(g_safeFailCount == 0U);
}

/* 测试 8：OTHER 事务超时静默清槽（不通知 LED） */
static void test_expire_timeout_other_silent(void)
{
  Reset_State();
  g_testTick = 0U;
  App_BeginBd2Tx(APP_BD2_TX_OTHER);
  g_testTick = TEST_ACK_TIMEOUT_MS + 1U;
  App_ExpireBd2Tx();
  assert(App_CurrentBd2TxKind() == APP_BD2_TX_NONE);
  assert(g_safeFailCount == 0U);
  assert(g_sosFailCount == 0U);
}

/* 测试 9：Expire 幂等 —— 清槽后再调无副作用，通知只触发一次 */
static void test_expire_idempotent_after_clear(void)
{
  Reset_State();
  g_testTick = 0U;
  App_BeginBd2Tx(APP_BD2_TX_SAFE);
  g_testTick = TEST_ACK_TIMEOUT_MS;
  App_ExpireBd2Tx();
  App_ExpireBd2Tx();   /* 槽已空，二次调用 */
  assert(g_safeFailCount == 1U);
}

/* 测试 10：超时清槽后槽可立即复用 */
static void test_slot_reusable_after_expire(void)
{
  Reset_State();
  g_testTick = 0U;
  App_BeginBd2Tx(APP_BD2_TX_SAFE);
  g_testTick = TEST_ACK_TIMEOUT_MS;
  App_ExpireBd2Tx();
  assert(App_BeginBd2Tx(APP_BD2_TX_SOS) == 1U);
  assert(App_CurrentBd2TxKind() == APP_BD2_TX_SOS);
}

int main(void)
{
  test_begin_succeeds_on_idle();           puts("[PASS] begin_succeeds_on_idle");
  test_begin_rejected_when_busy();         puts("[PASS] begin_rejected_when_busy");
  test_finish_returns_kind_and_clears();   puts("[PASS] finish_returns_kind_and_clears");
  test_finish_on_idle_returns_none();      puts("[PASS] finish_on_idle_returns_none");
  test_expire_before_timeout_keeps_slot(); puts("[PASS] expire_before_timeout_keeps_slot");
  test_expire_timeout_safe_notifies();     puts("[PASS] expire_timeout_safe_notifies");
  test_expire_timeout_sos_notifies();      puts("[PASS] expire_timeout_sos_notifies");
  test_expire_timeout_other_silent();      puts("[PASS] expire_timeout_other_silent");
  test_expire_idempotent_after_clear();    puts("[PASS] expire_idempotent_after_clear");
  test_slot_reusable_after_expire();       puts("[PASS] slot_reusable_after_expire");

  puts("\n=== all 10 bd2_tx tests passed ===");
  return 0;
}
