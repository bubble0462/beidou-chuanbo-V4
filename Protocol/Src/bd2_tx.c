/*
 * bd2_tx.c
 * BD2 CCTXA 单槽事务追踪。从 freertos.c 抽出，行为不变。
 * g_bd2TxState 收口为本模块 static，所有临界区集中在此。
 */

#include "bd2_tx.h"
#include "status_led.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

#define APP_BD2_TX_ACK_TIMEOUT_MS    30000U
/* 预留：超时后的响应隔离窗口，用于将来区分迟到旧应答与新事务，暂未启用。 */
#define APP_BD2_TX_RESPONSE_GUARD_MS 500U

typedef struct
{
  volatile app_bd2_tx_kind_t kind;
  volatile uint32_t startedTick;
} app_bd2_tx_state_t;

static app_bd2_tx_state_t g_bd2TxState = {APP_BD2_TX_NONE, 0U};

uint8_t App_BeginBd2Tx(app_bd2_tx_kind_t kind)
{
  uint8_t accepted = 0U;

  taskENTER_CRITICAL();
  if (g_bd2TxState.kind == APP_BD2_TX_NONE)
  {
    g_bd2TxState.startedTick = HAL_GetTick();
    g_bd2TxState.kind = kind;
    accepted = 1U;
  }
  taskEXIT_CRITICAL();

  return accepted;
}

app_bd2_tx_kind_t App_FinishBd2Tx(void)
{
  app_bd2_tx_kind_t kind;

  taskENTER_CRITICAL();
  kind = g_bd2TxState.kind;
  g_bd2TxState.kind = APP_BD2_TX_NONE;
  g_bd2TxState.startedTick = 0U;
  taskEXIT_CRITICAL();

  return kind;
}

app_bd2_tx_kind_t App_CurrentBd2TxKind(void)
{
  app_bd2_tx_kind_t kind;

  taskENTER_CRITICAL();
  kind = g_bd2TxState.kind;
  taskEXIT_CRITICAL();

  return kind;
}

void App_ExpireBd2Tx(void)
{
  app_bd2_tx_kind_t kind = APP_BD2_TX_NONE;

  /* 超时判断与清槽合并进同一个临界区：否则 moduleTask 可能在两步之间因迟到的
   * BDFKI 完成旧事务、另一任务又开了新事务，导致本函数误杀全新事务。 */
  taskENTER_CRITICAL();
  if ((g_bd2TxState.kind != APP_BD2_TX_NONE) &&
      ((uint32_t)(HAL_GetTick() - g_bd2TxState.startedTick) >= APP_BD2_TX_ACK_TIMEOUT_MS))
  {
    kind = g_bd2TxState.kind;
    g_bd2TxState.kind = APP_BD2_TX_NONE;
    g_bd2TxState.startedTick = 0U;
  }
  taskEXIT_CRITICAL();

  if (kind == APP_BD2_TX_SAFE)
  {
    StatusLed_NotifySafeDispatchFailed();
  }
  else if (kind == APP_BD2_TX_SOS)
  {
    StatusLed_NotifySosDispatchFailed();
  }
}
