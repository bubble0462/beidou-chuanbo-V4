/*
 * app.c
 * 应用业务层：命令分发、SAFE/SOS、模式管理、卡号、循环发送、围栏命令。
 * 从 freertos.c 抽出，行为不变。本模块不直接操作 UART 寄存器或 BD2 原始字节流，
 * 经 Protocol/Bsp 层接口收发。
 */

#include "app.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

#include "uart_line.h"
#include "uart_transport.h"
#include "bd2_frame.h"
#include "bd2_tx.h"
#include "bd2_parser.h"
#include "status_led.h"
#include "fence_manager.h"
#include "app_location_report.h"
#include "usart.h"
#include "adc.h"
#include "tim.h"
#include "input.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>

/* RTOS 对象句柄由 freertos.c 创建。 */
extern osSemaphoreId_t rdModeSemaphoreHandle;
extern osSemaphoreId_t rnModeSemaphoreHandle;
extern osSemaphoreId_t safeSemaphoreHandle;
extern osSemaphoreId_t sosSemaphoreHandle;
extern osMessageQueueId_t btQueueHandle;
extern osMessageQueueId_t moduleQueueHandle;
extern osMutexId_t btTxMutexHandle;
extern osMutexId_t rdTxMutexHandle;

/* 内部静态函数前置声明（使用先于定义）。 */
static void App_ReportBattery(void);
static size_t App_NormalizeCommand(const app_line_msg_t *msg, char *command, size_t commandSize);
static uint8_t App_CommandEquals(const char *left, const char *right);
static uint8_t App_TryDecodeBdTci(const app_line_msg_t *msg, uint8_t *decoded, uint16_t *decodedLength);
static uint8_t App_TryDecodeBdTxr(const app_line_msg_t *msg, uint8_t *decoded, uint16_t *decodedLength);
static uint8_t App_IsGnrmcSentence(const app_line_msg_t *msg);
static uint8_t App_SetCardId(char *dest, size_t destSize, const char *src);
static uint8_t App_IsCardIdValid(const char *cardId);
static uint8_t App_SendBd2Frame(const uint8_t *frame, uint16_t frameLength, app_bd2_tx_kind_t kind);
static uint8_t App_SendBd2MessageTagged(const char *targetCardId, const char *text, app_bd2_tx_kind_t kind);
static uint8_t App_SendBd2FrameActiveTx(const uint8_t *frame, uint16_t frameLength);
static uint8_t App_SendBd2MessageActiveTx(const char *targetCardId, const char *text);
static uint8_t App_SendRnLocationReport(const char *text);
static const char *App_FindPresetMessage(const char *name);
static void App_HandleSendCommand(const char *command);
static void App_HandleReportCommand(const char *command);
static void App_HandleLoopCommand(const char *command);
static void App_HandleFenceSetCommand(const char *params);
static void App_HandleFenceDelCommand(const char *params);
static uint8_t App_HandleCompactFenceCmd(const char *text);
static double App_PaddedNmeaToDec(uint32_t raw, int digits, char dir);
static const char *App_ParseNextInt(const char *p, int32_t *out);
static const char *App_ParseNextUint(const char *p, uint32_t *out);

/* ===================== 应用状态（从 freertos.c 迁入） ===================== */

/* 北斗二号 RDSS 2.1 读卡指令：$CCICA,0,00*7B，预期模块回复 $BDICI,<卡号>,...
 * （曾误用北斗三号 $CCICR，无法得到北二卡号，已按用户确认改正。） */
static const uint8_t kCardQueryCommand[] = "$CCICA,0,00*7B\r\n";
/* Keep one-second power/status output visible in the App raw log. */
static const uint8_t kPwiOutputCommand[] = "$CCRMO,PWI,2,1*31\r\n";
static const uint8_t kBsiOutputCommand[] = "$CCRMO,BSI,2,3*25\r\n";

/* 北斗短报文卡号存储（可通过蓝牙设置）。g_targetCardId 被 fence_manager extern 引用。 */
static char g_selfCardId[16] = "0365966";
char g_targetCardId[16] = "0362746";

/* 预设常用消息 */
typedef struct
{
  const char *name;
  const char *text;
} app_preset_msg_t;

static const app_preset_msg_t kPresetMessages[] =
{
  {"hello", "hello"},
  {"sos",   "SOS"},
  {"help",  "help"},
  {"ok",    "ok"},
  {"test",  "test"},
};
static const uint8_t kPresetMessageCount = sizeof(kPresetMessages) / sizeof(kPresetMessages[0]);

static volatile app_mode_t g_currentMode = APP_MODE_RD;
static uint8_t g_runtimeStarted = 0U;
static app_location_reporter_t g_locationReporter;

/* 循环发送状态 */
#define APP_LOOP_SEND_MSG_MAX_LEN 32U
#define APP_RD_MODE_SETTLE_MS          1000U
#define APP_RN_RD_READY_DELAY_MS       2000U
static uint8_t g_loopSendEnabled = 0U;
static uint32_t g_loopSendIntervalMs = 120000UL;
static uint32_t g_loopSendLastTick = 0U;
static char g_loopSendMessage[APP_LOOP_SEND_MSG_MAX_LEN + 1U] = "SAFE";

/**
 * @brief  Read battery voltage and report via Bluetooth
 * @note   3600mV = 0%, 4100mV = 100%, linear interpolation, clamped
 */
static void App_ReportBattery(void)
{
  uint32_t vbat_mV = App_ReadVbat_mV();
  uint8_t pct = 0U;
  if (vbat_mV >= 4100U)
  {
    pct = 100U;
  }
  else if (vbat_mV > 3600U)
  {
    pct = (uint8_t)((vbat_mV - 3600U) * 100U / 500U);
  }
  else
  {
    pct = 0U;
  }
  char buf[48];
  (void)snprintf(buf, sizeof(buf), "Battery: %lumV %u%%\r\n",
                 (unsigned long)vbat_mV, (unsigned)pct);
  App_SendBtText(buf);
}

void App_StartRuntime(void)
{
  if (g_runtimeStarted != 0U)
  {
    return;
  }

  g_runtimeStarted = 1U;

  HAL_GPIO_WritePin(POWER_KEEP_GPIO_Port, POWER_KEEP_Pin, GPIO_PIN_SET);

  /* Wait for power supply to stabilize after POWER_KEEP latch */
  osDelay(500U);

  App_ResetRxState(APP_UART_SOURCE_BT);
  App_ResetRxState(APP_UART_SOURCE_RD);
  App_ResetRxState(APP_UART_SOURCE_GNSS);

  if (rdModeSemaphoreHandle != NULL)
  {
    while (osSemaphoreAcquire(rdModeSemaphoreHandle, 0U) == osOK) {}
  }

  if (rnModeSemaphoreHandle != NULL)
  {
    while (osSemaphoreAcquire(rnModeSemaphoreHandle, 0U) == osOK) {}
  }

  if (safeSemaphoreHandle != NULL)
  {
    while (osSemaphoreAcquire(safeSemaphoreHandle, 0U) == osOK) {}
  }

  if (sosSemaphoreHandle != NULL)
  {
    while (osSemaphoreAcquire(sosSemaphoreHandle, 0U) == osOK) {}
  }

  (void)HAL_TIM_Base_Start_IT(&htim16);
  StatusLed_Start();
  AppLocationReport_Init(&g_locationReporter, HAL_GetTick());
  UartTransport_Init(btQueueHandle, moduleQueueHandle, btTxMutexHandle, rdTxMutexHandle);
  Input_Init(safeSemaphoreHandle, sosSemaphoreHandle);
  UartTransport_StartRx();

  g_currentMode = APP_MODE_RN;
  App_SwitchMode(APP_MODE_RD);
  /* 与岸基 BD_Init 对齐：上电即发 $CCICA 读一次本机卡。
   * 模块必须读过 IC 卡、获知本机卡号后，才能接收发往本卡的短报文；
   * 否则自发自收时只能发出(BDFKI)、收不到(BDTXR)。读到的 $BDICI 由 App 解析回填。 */
  App_SendRd(kCardQueryCommand, (uint16_t)(sizeof(kCardQueryCommand) - 1U));
  osDelay(800U);
  App_SendRd(kPwiOutputCommand, (uint16_t)(sizeof(kPwiOutputCommand) - 1U));
  osDelay(800U);
  App_SendRd(kBsiOutputCommand, (uint16_t)(sizeof(kBsiOutputCommand) - 1U));
  App_SendBtText("System ready. Default mode: RD\r\n");

  /* Report battery status after power stabilized */
  App_ReportBattery();
}

void App_ControlInit(void)
{
  App_StartRuntime();
}

void App_HandleBtMessage(const app_line_msg_t *msg)
{
  char command[APP_MAX_LINE_SIZE + 1U];

  if (msg == NULL)
  {
    return;
  }

  if (App_NormalizeCommand(msg, command, sizeof(command)) == 0U)
  {
    return;
  }

  /* 只读查询当前通信模式：不切换模式、不触发 TXR 使能，供 App 连接后同步真实 RD/RN。
   * 区别于 "rd mode"/"rn mode"（会切换并重新使能 TXR）。 */
  if (App_CommandEquals(command, "mode get") != 0U)
  {
    App_SendBtText((g_currentMode == APP_MODE_RD) ? "Current mode: RD\r\n"
                                                  : "Current mode: RN\r\n");
    return;
  }

  if (App_CommandEquals(command, "rd diag") != 0U)
  {
    App_SendRdDiagnostics();
    return;
  }

  if (App_CommandEquals(command, "rd diag reset") != 0U)
  {
    UartTransport_ResetRdStats();
    App_SendBtText("RD diagnostics reset\r\n");
    return;
  }

  if (App_CommandEquals(command, "rd mode") != 0U)
  {
    if (rdModeSemaphoreHandle != NULL)
    {
      (void)osSemaphoreRelease(rdModeSemaphoreHandle);
    }
    return;
  }

  if (App_CommandEquals(command, "rn mode") != 0U)
  {
    if (rnModeSemaphoreHandle != NULL)
    {
      (void)osSemaphoreRelease(rnModeSemaphoreHandle);
    }
    return;
  }

  /* 卡号查询：兼容手工输入的 "cardword" 与 "card word" 两种写法（App 规范发送 cardword）。
   * 仅 RD 模式向模块发起 CCICA 查询；RN 模式返回明确提示，不静默失败。 */
  if ((App_CommandEquals(command, "cardword") != 0U) ||
      (App_CommandEquals(command, "card word") != 0U))
  {
    if (g_currentMode == APP_MODE_RD)
    {
      App_SendRd(kCardQueryCommand, (uint16_t)(sizeof(kCardQueryCommand) - 1U));
    }
    else
    {
      App_SendBtText("cardword is only available in RD mode\r\n");
    }
    return;
  }

  /* 目标卡号设置: target <卡号> */
  if ((App_CommandEquals(command, "report get") != 0U) ||
      (App_CommandEquals(command, "report off") != 0U) ||
      (strncmp(command, "report time ", 12) == 0) ||
      (strncmp(command, "report sec ", 11) == 0) ||
      (strncmp(command, "report dist ", 12) == 0))
  {
    App_HandleReportCommand(command);
    return;
  }

  if ((App_CommandEquals(command, "loop on") != 0U) ||
      (App_CommandEquals(command, "loop off") != 0U) ||
      (App_CommandEquals(command, "loop get") != 0U) ||
      (strncmp(command, "loop on ", 8) == 0) ||
      (strncmp(command, "loop time ", 10) == 0))
  {
    App_HandleLoopCommand(command);
    return;
  }

  if ((strncmp(command, "target ", 7) == 0) && (strlen(command) > 7U))
  {
    if (App_SetCardId(g_targetCardId, sizeof(g_targetCardId), command + 7) != 0U)
    {
      char buf[48];
      (void)snprintf(buf, sizeof(buf), "Target card set: %s\r\n", g_targetCardId);
      App_SendBtText(buf);
    }
    else
    {
      App_SendBtText("Invalid target card ID\r\n");
    }
    return;
  }

  /* 自身卡号设置: self <卡号> */
  if ((strncmp(command, "self ", 5) == 0) && (strlen(command) > 5U))
  {
    if (App_SetCardId(g_selfCardId, sizeof(g_selfCardId), command + 5) != 0U)
    {
      char buf[48];
      (void)snprintf(buf, sizeof(buf), "Self card set: %s\r\n", g_selfCardId);
      App_SendBtText(buf);
    }
    else
    {
      App_SendBtText("Invalid self card ID\r\n");
    }
    return;
  }

  /* 查询目标卡号 */
  if (App_CommandEquals(command, "get target") != 0U)
  {
    char buf[48];
    if (g_targetCardId[0] != '\0')
    {
      (void)snprintf(buf, sizeof(buf), "Target card: %s\r\n", g_targetCardId);
    }
    else
    {
      (void)snprintf(buf, sizeof(buf), "Target card: not set\r\n");
    }
    App_SendBtText(buf);
    return;
  }

  /* 查询自身卡号 */
  if (App_CommandEquals(command, "get self") != 0U)
  {
    char buf[48];
    if (g_selfCardId[0] != '\0')
    {
      (void)snprintf(buf, sizeof(buf), "Self card: %s\r\n", g_selfCardId);
    }
    else
    {
      (void)snprintf(buf, sizeof(buf), "Self card: not set\r\n");
    }
    App_SendBtText(buf);
    return;
  }

  /* 发送自定义内容: send <内容> */
  if ((strncmp(command, "send ", 5) == 0) && (strlen(command) > 5U))
  {
    App_HandleSendCommand(command + 5);
    return;
  }

  /* SOS / 一键报平安 -> 发送 SOS 给目标卡号 */
  if (App_CommandEquals(command, "sos") != 0U)
  {
    App_HandleSosAction();
    return;
  }

  if (App_CommandEquals(command, "battery") != 0U)
  {
    App_ReportBattery();
    return;
  }

  /* 围栏命令 */
  if (strncmp(command, "set_fence:", 10) == 0)
  {
    App_HandleFenceSetCommand(command + 10);
    return;
  }

  if (strncmp(command, "del_fence:", 10) == 0)
  {
    App_HandleFenceDelCommand(command + 10);
    return;
  }

  if (App_CommandEquals(command, "list_fence") != 0U)
  {
    fence_list_all();
    return;
  }

  /* 预设消息快捷命令 */
  {
    const char *preset = App_FindPresetMessage(command);
    if (preset != NULL)
    {
      App_HandleSendCommand(preset);
      return;
    }
  }

  if (g_currentMode == APP_MODE_RD)
  {
    if ((strncmp(command, "$cctxa", 6) == 0) || (strncmp(command, "cctxa", 5) == 0))
    {
      /* 原始 CCTXA 也必须取得唯一的终端应答槽，避免它的 BDFKI
       * 被错误归属给正在等待确认的 SAFE/SOS。 */
      if (App_SendBd2Frame(msg->data, msg->length, APP_BD2_TX_OTHER) == 0U)
      {
        App_SendBtText("CCTXA busy or send failed\r\n");
      }
    }
    else
    {
      (void)App_SendRd(msg->data, msg->length);
    }
  }
  else if ((strncmp(command, "$cctxa", 6) == 0) || (strncmp(command, "cctxa", 5) == 0))
  {
    /* RN 模式下收到原始短报文发送请求：返回明确错误，不再静默丢弃。 */
    App_SendBtText("CCTXA requires RD mode\r\n");
  }
}

void App_HandleModuleMessage(const app_line_msg_t *msg)
{
  uint8_t decoded[APP_MAX_LINE_SIZE + 1U];
  uint16_t decodedLen = 0U;

  if ((msg == NULL) || (msg->length == 0U))
  {
    return;
  }

  /* 尝试解码北斗短报文，如果是岸基围栏配置则额外转发给App */
  if ((App_TryDecodeBdTci(msg, decoded, &decodedLen) != 0U) ||
      (App_TryDecodeBdTxr(msg, decoded, &decodedLen) != 0U))
  {
    decoded[decodedLen] = '\0';

    if (strncmp((const char *)decoded, "SET_FENCE:", 10) == 0)
    {
      /* 旧格式兼容 */
      char buf[256];
      (void)snprintf(buf, sizeof(buf), "FENCE_CFG:%s\r\n", (const char *)decoded + 10);
      App_SendBtText(buf);
    }
    else if (App_HandleCompactFenceCmd((const char *)decoded) != 0U)
    {
      /* 新紧凑格式 FC/FP/FQ 已在函数内部处理 */
    }
  }

  if (msg->source == APP_UART_SOURCE_RD)
  {
    App_ProcessBdfkiStatus(msg);
    App_SendBtLine(msg->data, msg->length);
  }
  else
  {
    App_SendBt(msg->data, msg->length);
  }
}

void App_SwitchMode(app_mode_t mode)
{
  app_mode_t previousMode = g_currentMode;

  g_currentMode = mode;
  App_ResetRxState(APP_UART_SOURCE_RD);
  App_ResetRxState(APP_UART_SOURCE_GNSS);
  /* GNSS 接收仅在 RN 模式使能；uart_transport 不直接判断业务模式。 */
  UartTransport_SetGnssRxEnabled((mode == APP_MODE_RN) ? 1U : 0U);

  if (mode == APP_MODE_RD)
  {
    HAL_GPIO_WritePin(EN_5V_GPIO_Port, EN_5V_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(ENRD_GPIO_Port, ENRD_Pin, GPIO_PIN_SET);

    if (previousMode == APP_MODE_RD)
    {
      App_SendBtText("Already in RD mode\r\n");
    }
    else
    {
      App_SendBtText("Switched to RD mode\r\n");
    }

    osDelay(APP_RD_MODE_SETTLE_MS);
    /* 不发 $CCRMO,TXR：参照岸基 BD.c，模块默认就会自动输出收到的 $BDTXR/$BDTCI；
     * 主动发 CCRMO,TXR 反而可能把模块切到“只输出 TX 上报”模式，抑制接收消息输出，
     * 导致自发自收时只有 BDFKI、没有 BDTXR。$BDFKI 是 $CCTXA 的直接回包，不受影响。
     * 下方字符串仅作 App 的 RD 就绪标记（App 依赖它解锁发送）。 */
    App_SendBtText("RD TXR output enabled\r\n");
  }
  else
  {
    HAL_GPIO_WritePin(EN_5V_GPIO_Port, EN_5V_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(ENRD_GPIO_Port, ENRD_Pin, GPIO_PIN_SET);

    if (previousMode == APP_MODE_RN)
    {
      App_SendBtText("Already in RN mode\r\n");
    }
    else
    {
      App_SendBtText("Switched to RN mode\r\n");
      osDelay(APP_RN_RD_READY_DELAY_MS);
      App_SendBtText("RN RD standby ready\r\n");
    }
  }
}

void App_HandleSafeAction(void)
{
  if (g_currentMode != APP_MODE_RD)
  {
    App_SendBtText("SAFE requires RD mode\r\n");
    return;
  }

  if (g_targetCardId[0] == '\0')
  {
    App_SendBtText("Target card not set\r\n");
    return;
  }

  if (StatusLed_CanBeginSafeSend() == 0U)
  {
    App_SendBtText("SAFE not sent: SOS indication active\r\n");
    return;
  }

  if (App_BeginBd2Tx(APP_BD2_TX_SAFE) == 0U)
  {
    App_SendBtText("SAFE not sent: terminal busy\r\n");
    return;
  }

  if (StatusLed_BeginSafeSend() == 0U)
  {
    /* We hold the BD2 slot but the LED owner refused (e.g. an SOS indication
     * just became active).  Release the slot so the next send is not blocked. */
    (void)App_FinishBd2Tx();
    App_SendBtText("SAFE not sent: SOS indication active\r\n");
    return;
  }

  if (App_SendBd2MessageActiveTx(g_targetCardId, "SAFE") == 0U)
  {
    App_SendBtText("BD2 SAFE send failed\r\n");
    StatusLed_NotifySafeDispatchFailed();
    return;
  }

  {
    char buf[64];
    (void)snprintf(buf, sizeof(buf), "BD2 SAFE sent to %s\r\n", g_targetCardId);
    App_SendBtText(buf);
  }
}

void App_HandleSosAction(void)
{
  if (g_currentMode != APP_MODE_RD)
  {
    App_SendBtText("SOS requires RD mode\r\n");
    return;
  }

  if (g_targetCardId[0] == '\0')
  {
    App_SendBtText("Target card not set\r\n");
    return;
  }

  if (App_BeginBd2Tx(APP_BD2_TX_SOS) == 0U)
  {
    /* No queue: the SOS request is dropped.  Tell the user clearly so they
     * know to press again once the terminal is free. */
    App_SendBtText("SOS not sent: terminal busy, press again\r\n");
    return;
  }

  StatusLed_BeginSosSend();

  if (App_SendBd2MessageActiveTx(g_targetCardId, "SOS") == 0U)
  {
    App_SendBtText("BD2 SOS send failed\r\n");
    StatusLed_NotifySosDispatchFailed();
    return;
  }

  {
    char buf[64];
    (void)snprintf(buf, sizeof(buf), "BD2 SOS sent to %s\r\n", g_targetCardId);
    App_SendBtText(buf);
  }
}

static size_t App_NormalizeCommand(const app_line_msg_t *msg, char *command, size_t commandSize)
{
  size_t start = 0U;
  size_t end = 0U;
  size_t out = 0U;
  size_t i = 0U;
  char current = 0;

  if ((msg == NULL) || (command == NULL) || (commandSize == 0U))
  {
    return 0U;
  }

  end = msg->length;

  while ((start < end) &&
         ((msg->data[start] == ' ') || (msg->data[start] == '\t') ||
          (msg->data[start] == '\r') || (msg->data[start] == '\n')))
  {
    start++;
  }

  while ((end > start) &&
         ((msg->data[end - 1U] == ' ') || (msg->data[end - 1U] == '\t') ||
          (msg->data[end - 1U] == '\r') || (msg->data[end - 1U] == '\n')))
  {
    end--;
  }

  for (i = start; (i < end) && (out < (commandSize - 1U)); i++)
  {
    current = (char)msg->data[i];
    if ((current >= 'A') && (current <= 'Z'))
    {
      current = (char)(current - 'A' + 'a');
    }
    command[out++] = current;
  }

  command[out] = '\0';
  return out;
}

static uint8_t App_CommandEquals(const char *left, const char *right)
{
  if ((left == NULL) || (right == NULL))
  {
    return 0U;
  }

  return (strcmp(left, right) == 0) ? 1U : 0U;
}

static uint8_t App_TryDecodeBdTci(const app_line_msg_t *msg, uint8_t *decoded, uint16_t *decodedLength)
{
  const char *payload = NULL;
  uint16_t commaCount = 0U;
  uint16_t beginIndex = 0U;
  uint16_t endIndex = 0U;
  uint16_t i = 0U;
  uint16_t out = 0U;
  uint8_t codingOffset = 0U;
  int8_t high = 0;
  int8_t low = 0;

  if ((msg == NULL) || (decoded == NULL) || (decodedLength == NULL))
  {
    return 0U;
  }

  *decodedLength = 0U;
  payload = strstr((const char *)msg->data, "BDTCI");
  if (payload == NULL)
  {
    return 0U;
  }

  for (i = 0U; payload[i] != '\0'; i++)
  {
    if (payload[i] == ',')
    {
      commaCount++;

      if ((commaCount == 5U) && (payload[i + 1U] == '3'))
      {
        codingOffset = 1U;
      }

      if (commaCount == 7U)
      {
        beginIndex = i + 1U;
      }
    }
    else if (payload[i] == '*')
    {
      endIndex = i;
      break;
    }
  }

  if ((beginIndex == 0U) || (endIndex <= beginIndex))
  {
    return 0U;
  }

  for (i = (uint16_t)(beginIndex + codingOffset);
       (i + 1U) < endIndex && (out < APP_MAX_LINE_SIZE);
       i = (uint16_t)(i + 2U))
  {
    high = App_HexNibble(payload[i]);
    low = App_HexNibble(payload[i + 1U]);
    if ((high < 0) || (low < 0))
    {
      return 0U;
    }

    decoded[out++] = (uint8_t)(((uint8_t)high << 4) | (uint8_t)low);
  }

  *decodedLength = out;
  return (out > 0U) ? 1U : 0U;
}

static uint8_t App_TryDecodeBdTxr(const app_line_msg_t *msg, uint8_t *decoded, uint16_t *decodedLength)
{
  const char *payload = NULL;
  const char *asterisk = NULL;
  const char *lastComma = NULL;
  const char *cursor = NULL;
  uint16_t out = 0U;
  int8_t high = 0;
  int8_t low = 0;

  if ((msg == NULL) || (decoded == NULL) || (decodedLength == NULL))
  {
    return 0U;
  }

  *decodedLength = 0U;
  payload = strstr((const char *)msg->data, "BDTXR");
  if (payload == NULL)
  {
    return 0U;
  }

  asterisk = strchr(payload, '*');
  if (asterisk == NULL)
  {
    return 0U;
  }

  for (cursor = asterisk; cursor > payload; cursor--)
  {
    if (*(cursor - 1) == ',')
    {
      lastComma = cursor - 1;
      break;
    }
  }

  if ((lastComma == NULL) || ((lastComma + 1) >= asterisk) ||
      ((((size_t)(asterisk - (lastComma + 1))) % 2U) != 0U))
  {
    return 0U;
  }

  for (cursor = (lastComma + 1); ((cursor + 1) < asterisk) && (out < APP_MAX_LINE_SIZE); cursor += 2)
  {
    high = App_HexNibble(*cursor);
    low = App_HexNibble(*(cursor + 1));
    if ((high < 0) || (low < 0))
    {
      return 0U;
    }

    decoded[out++] = (uint8_t)(((uint8_t)high << 4) | (uint8_t)low);
  }

  *decodedLength = out;
  return (out > 0U) ? 1U : 0U;
}

static uint8_t App_IsGnrmcSentence(const app_line_msg_t *msg)
{
  const char *sentence = NULL;

  if ((msg == NULL) || (msg->length == 0U))
  {
    return 0U;
  }

  sentence = (const char *)msg->data;
  while ((*sentence == ' ') || (*sentence == '\r') || (*sentence == '\n'))
  {
    sentence++;
  }

  if (*sentence == '$')
  {
    sentence++;
  }

  if ((sentence[0] != '\0') &&
      (sentence[1] != '\0') &&
      ((sentence[2] == 'R') || (sentence[2] == 'r')) &&
      ((sentence[3] == 'M') || (sentence[3] == 'm')) &&
      ((sentence[4] == 'C') || (sentence[4] == 'c')))
  {
    return 1U;
  }

  if (strstr((const char *)msg->data, "RMC,") != NULL)
  {
    return 1U;
  }

  return 0U;
}

/* -------------------------------------------------------------------------- */
/* 卡号设置与消息发送辅助函数                                                  */
/* -------------------------------------------------------------------------- */

static uint8_t App_IsCardIdValid(const char *cardId)
{
  size_t len = 0U;
  size_t i = 0U;

  if ((cardId == NULL) || (cardId[0] == '\0'))
  {
    return 0U;
  }

  len = strlen(cardId);
  if ((len < 4U) || (len > 12U))
  {
    return 0U;
  }

  for (i = 0U; i < len; i++)
  {
    if ((cardId[i] < '0') || (cardId[i] > '9'))
    {
      return 0U;
    }
  }

  return 1U;
}

static uint8_t App_SetCardId(char *dest, size_t destSize, const char *src)
{
  size_t len = 0U;

  if ((dest == NULL) || (destSize == 0U) || (src == NULL))
  {
    return 0U;
  }

  len = strlen(src);
  if ((len == 0U) || (len >= destSize))
  {
    return 0U;
  }

  if (App_IsCardIdValid(src) == 0U)
  {
    return 0U;
  }

  (void)strncpy(dest, src, destSize - 1U);
  dest[destSize - 1U] = '\0';
  return 1U;
}

static const char *App_FindPresetMessage(const char *name)
{
  if (name == NULL)
  {
    return NULL;
  }

  for (uint8_t i = 0U; i < kPresetMessageCount; i++)
  {
    if (strcmp(name, kPresetMessages[i].name) == 0)
    {
      return kPresetMessages[i].text;
    }
  }

  return NULL;
}

static uint8_t App_SendBd2Frame(const uint8_t *frame, uint16_t frameLength,
                                 app_bd2_tx_kind_t kind)
{
  if ((frame == NULL) || (frameLength == 0U) || (App_BeginBd2Tx(kind) == 0U))
  {
    return 0U;
  }

  if (App_SendRd(frame, frameLength) != HAL_OK)
  {
    (void)App_FinishBd2Tx();
    return 0U;
  }

  App_SendBt(frame, frameLength);
  App_SendBtText("\r\n");
  return 1U;
}

static uint8_t App_SendBd2MessageTagged(const char *targetCardId, const char *text,
                                        app_bd2_tx_kind_t kind)
{
  uint8_t frame[APP_BD2_FRAME_MAX_LEN];
  uint16_t frameLength = 0U;

  if ((targetCardId == NULL) || (text == NULL) ||
      (App_BuildBd2ShortMessage(targetCardId, text, frame, &frameLength) == 0U))
  {
    return 0U;
  }

  return App_SendBd2Frame(frame, frameLength, kind);
}

static uint8_t App_SendBd2FrameActiveTx(const uint8_t *frame, uint16_t frameLength)
{
  if ((frame == NULL) || (frameLength == 0U) ||
      (App_CurrentBd2TxKind() == APP_BD2_TX_NONE))
  {
    return 0U;
  }

  if (App_SendRd(frame, frameLength) != HAL_OK)
  {
    (void)App_FinishBd2Tx();
    return 0U;
  }

  App_SendBt(frame, frameLength);
  App_SendBtText("\r\n");
  return 1U;
}

static uint8_t App_SendBd2MessageActiveTx(const char *targetCardId, const char *text)
{
  uint8_t frame[APP_BD2_FRAME_MAX_LEN];
  uint16_t frameLength = 0U;

  if ((targetCardId == NULL) || (text == NULL) ||
      (App_BuildBd2ShortMessage(targetCardId, text, frame, &frameLength) == 0U))
  {
    return 0U;
  }

  return App_SendBd2FrameActiveTx(frame, frameLength);
}

uint8_t App_SendBd2Message(const char *targetCardId, const char *text)
{
  return App_SendBd2MessageTagged(targetCardId, text, APP_BD2_TX_OTHER);
}

static uint8_t App_SendRnLocationReport(const char *text)
{
  uint8_t frame[APP_BD2_FRAME_MAX_LEN];
  uint16_t frameLength = 0U;

  if ((text == NULL) || (text[0] == '\0'))
  {
    return 0U;
  }

  if (g_currentMode != APP_MODE_RN)
  {
    return 0U;
  }

  if (g_targetCardId[0] == '\0')
  {
    App_SendBtText("Location report target not set\r\n");
    return 0U;
  }

  if (App_BuildBd2ShortMessage(g_targetCardId, text, frame, &frameLength) == 0U)
  {
    App_SendBtText("Location report build failed\r\n");
    return 0U;
  }

  App_SendBtText("RN report frame: ");
  if (App_SendBd2Frame(frame, frameLength, APP_BD2_TX_OTHER) == 0U)
  {
    App_SendBtText("RN report busy or send failed\r\n");
    return 0U;
  }

  App_ResetRxState(APP_UART_SOURCE_RD);
  App_RestartRx(&huart1);
  App_RestartRx(&huart3);

  App_SendBtText("RN report sent: ");
  App_SendBtText(text);
  App_SendBtText("\r\n");
  return 1U;
}

static void App_HandleSendCommand(const char *text)
{
  const char *message = NULL;

  if ((text == NULL) || (text[0] == '\0'))
  {
    App_SendBtText("Empty message\r\n");
    return;
  }

  if (g_currentMode != APP_MODE_RD)
  {
    App_SendBtText("Send requires RD mode\r\n");
    return;
  }

  if (g_targetCardId[0] == '\0')
  {
    App_SendBtText("Target card not set\r\n");
    return;
  }

  /* 先尝试匹配预设消息 */
  message = App_FindPresetMessage(text);
  if (message == NULL)
  {
    message = text;
  }

  if (App_SendBd2Message(g_targetCardId, message) == 0U)
  {
    App_SendBtText("BD2 message build failed\r\n");
    return;
  }

  {
    char buf[80];
    (void)snprintf(buf, sizeof(buf), "BD2 sent [%s] to %s\r\n", message, g_targetCardId);
    App_SendBtText(buf);
  }
}

static void App_HandleReportCommand(const char *command)
{
  char buf[96];
  char *end = NULL;
  unsigned long value = 0UL;
  uint32_t now = HAL_GetTick();

  if (command == NULL)
  {
    return;
  }

  if (App_CommandEquals(command, "report get") != 0U)
  {
    uint32_t elapsed_s = (uint32_t)(now - g_locationReporter.last_report_ms) / 1000U;
    uint32_t interval_s = g_locationReporter.interval_ms / 1000U;
    AppLocationReport_FormatStatus(&g_locationReporter, buf, sizeof(buf));
    App_SendBtText(buf);
    (void)snprintf(buf, sizeof(buf), "Points: %u, elapsed: %lus, interval: %lus\r\n",
                   (unsigned)g_locationReporter.point_count,
                   (unsigned long)elapsed_s,
                   (unsigned long)interval_s);
    App_SendBtText(buf);
    return;
  }

  if (App_CommandEquals(command, "report off") != 0U)
  {
    (void)AppLocationReport_SetDefault(&g_locationReporter, now);
    App_SendBtText("Report default: 2 min\r\n");
    return;
  }

  if (strncmp(command, "report time ", 12) == 0)
  {
    value = strtoul(command + 12, &end, 10);
    if ((end == (command + 12)) || (*end != '\0') ||
        (value > 65535UL) ||
        (AppLocationReport_SetTimeMinutes(&g_locationReporter, (uint16_t)value, now) == 0U))
    {
      App_SendBtText("Invalid report time, must be >= 1 min\r\n");
      return;
    }

    (void)snprintf(buf, sizeof(buf), "Report time set: %lu min\r\n", value);
    App_SendBtText(buf);
    return;
  }

  if (strncmp(command, "report sec ", 11) == 0)
  {
    value = strtoul(command + 11, &end, 10);
    if ((end == (command + 11)) || (*end != '\0') ||
        (value > 4294967UL) ||
        (AppLocationReport_SetTimeSeconds(&g_locationReporter, (uint32_t)value, now) == 0U))
    {
      App_SendBtText("Invalid report sec, must be >= 60 s\r\n");
      return;
    }

    (void)snprintf(buf, sizeof(buf), "Report time set: %lu s\r\n", value);
    App_SendBtText(buf);
    return;
  }

  if (strncmp(command, "report dist ", 12) == 0)
  {
    value = strtoul(command + 12, &end, 10);
    if ((end == (command + 12)) || (*end != '\0') ||
        (value > 4294967295UL) ||
        (AppLocationReport_SetDistanceMeters(&g_locationReporter, (uint32_t)value, now) == 0U))
    {
      App_SendBtText("Invalid report distance, must be >= 500 m\r\n");
      return;
    }

    (void)snprintf(buf, sizeof(buf), "Report distance set: %lu m\r\n", value);
    App_SendBtText(buf);
    return;
  }

  App_SendBtText("Unknown report command\r\n");
}

static void App_HandleLoopCommand(const char *command)
{
  char buf[80];
  char *end = NULL;
  unsigned long value = 0UL;

  if (command == NULL)
  {
    return;
  }

  if (App_CommandEquals(command, "loop off") != 0U)
  {
    g_loopSendEnabled = 0U;
    App_SendBtText("Loop send disabled\r\n");
    return;
  }

  if (App_CommandEquals(command, "loop get") != 0U)
  {
    if (g_loopSendEnabled != 0U)
    {
      (void)snprintf(buf, sizeof(buf), "Loop: on, msg: %s, interval: %lu min\r\n",
                     g_loopSendMessage, (unsigned long)(g_loopSendIntervalMs / 60000UL));
    }
    else
    {
      (void)snprintf(buf, sizeof(buf), "Loop: off\r\n");
    }
    App_SendBtText(buf);
    return;
  }

  if (strncmp(command, "loop time ", 10) == 0)
  {
    value = strtoul(command + 10, &end, 10);
    if ((end == (command + 10)) || (*end != '\0') ||
        (value < 1UL) || (value > 65535UL))
    {
      App_SendBtText("Invalid loop time, must be >= 1 min\r\n");
      return;
    }

    g_loopSendIntervalMs = (uint32_t)value * 60000UL;
    (void)snprintf(buf, sizeof(buf), "Loop interval: %lu min\r\n", value);
    App_SendBtText(buf);
    return;
  }

  if ((strncmp(command, "loop on ", 8) == 0) && (strlen(command) > 8U))
  {
    const char *msg = command + 8;
    size_t msgLen = strlen(msg);

    if ((msgLen == 0U) || (msgLen > APP_LOOP_SEND_MSG_MAX_LEN))
    {
      App_SendBtText("Loop message too long\r\n");
      return;
    }

    (void)strncpy(g_loopSendMessage, msg, sizeof(g_loopSendMessage) - 1U);
    g_loopSendMessage[sizeof(g_loopSendMessage) - 1U] = '\0';
    g_loopSendEnabled = 1U;
    g_loopSendLastTick = HAL_GetTick();
    (void)snprintf(buf, sizeof(buf), "Loop send enabled: %s\r\n", g_loopSendMessage);
    App_SendBtText(buf);
    return;
  }

  if (App_CommandEquals(command, "loop on") != 0U)
  {
    g_loopSendEnabled = 1U;
    g_loopSendLastTick = HAL_GetTick();
    (void)snprintf(buf, sizeof(buf), "Loop send enabled: %s\r\n", g_loopSendMessage);
    App_SendBtText(buf);
    return;
  }

  App_SendBtText("Unknown loop command\r\n");
}

/* ==========================================================
 * 围栏命令处理
 * ========================================================== */

static void App_HandleFenceSetCommand(const char *params)
{
  char buf[64];

  if ((params == NULL) || (params[0] == '\0'))
  {
    App_SendBtText("Invalid fence params\r\n");
    return;
  }

  /* 圆形: set_fence:c,id,lat,lng,radius */
  if ((params[0] == 'c') && (params[1] == ','))
  {
    uint32_t id = 0U;
    double lat = 0.0;
    double lng = 0.0;
    double radius = 0.0;

    if (sscanf(params + 2, "%lu,%lf,%lf,%lf", &id, &lat, &lng, &radius) == 4)
    {
      if (fence_add_circle(id, lat, lng, radius))
      {
        (void)snprintf(buf, sizeof(buf), "Fence set: C ID=%lu\r\n", id);
      }
      else
      {
        (void)snprintf(buf, sizeof(buf), "Fence set FAILED: C ID=%lu\r\n", id);
      }
      App_SendBtText(buf);
    }
    else
    {
      App_SendBtText("Invalid circle fence params\r\n");
    }
    return;
  }

  /* 多边形: set_fence:p,id,vertex_count,lat1,lng1,lat2,lng2,... */
  if ((params[0] == 'p') && (params[1] == ','))
  {
    uint32_t id = 0U;
    int vertex_count = 0;
    double vertices[FENCE_MAX_VERTICES][2];
    const char *p = params + 2;
    int parsed = 0;
    int i;

    if (sscanf(p, "%lu,%d", &id, &vertex_count) != 2)
    {
      App_SendBtText("Invalid polygon fence params\r\n");
      return;
    }

    if ((vertex_count < 3) || (vertex_count > FENCE_MAX_VERTICES))
    {
      App_SendBtText("Invalid vertex count\r\n");
      return;
    }

    /* 跳过 id,vertex_count 部分，定位到第一个坐标 */
    {
      int comma_count = 0;
      while ((*p != '\0') && (comma_count < 2))
      {
        if (*p == ',')
        {
          comma_count++;
        }
        p++;
      }
    }

    for (i = 0; (i < vertex_count) && (*p != '\0'); i++)
    {
      double lat = 0.0;
      double lng = 0.0;
      int n = 0;

      n = sscanf(p, "%lf,%lf", &lat, &lng);
      if (n != 2)
      {
        break;
      }
      vertices[i][0] = lng;  /* 经度 */
      vertices[i][1] = lat;  /* 纬度 */
      parsed++;

      /* 跳过这对坐标 */
      {
        int comma_count = 0;
        while ((*p != '\0') && (comma_count < 2))
        {
          if (*p == ',')
          {
            comma_count++;
          }
          p++;
        }
      }
    }

    if (parsed == vertex_count)
    {
      if (fence_add_polygon(id, (const double (*)[2])vertices, vertex_count))
      {
        (void)snprintf(buf, sizeof(buf), "Fence set: P ID=%lu N=%d\r\n", id, vertex_count);
      }
      else
      {
        (void)snprintf(buf, sizeof(buf), "Fence set FAILED: P ID=%lu N=%d\r\n", id, vertex_count);
      }
      App_SendBtText(buf);
    }
    else
    {
      App_SendBtText("Invalid polygon vertex data\r\n");
    }
    return;
  }

  App_SendBtText("Unknown fence type, use c or p\r\n");
}

static void App_HandleFenceDelCommand(const char *params)
{
  char buf[48];
  uint32_t id = 0U;

  if ((params == NULL) || (params[0] == '\0'))
  {
    App_SendBtText("Invalid fence ID\r\n");
    return;
  }

  id = strtoul(params, NULL, 10);
  fence_remove(id);
  (void)snprintf(buf, sizeof(buf), "Fence removed: ID=%" PRIu32 "\r\n", id);
  App_SendBtText(buf);
}

/* ==========================================================
 * 辅助函数：将6位纬度raw补零为9位(NMEA 5dp)，7位经度raw补零为10位
 * 然后调用 fence_nmea_to_decimal_deg 转换
 * ========================================================== */
static double App_PaddedNmeaToDec(uint32_t raw, int digits, char dir)
{
  /* 补零到标准 NMEA 位数（纬度9位，经度10位） */
  int target = (dir != '\0') ? 9 : 10; /* 不使用 dir 区分，用 digits */
  (void)target;
  (void)digits;

  /* 纬度补3个0(6→9位)，经度补3个0(7→10位) */
  raw = raw * 1000U;

  return fence_nmea_to_decimal_deg(raw, dir);
}

/* ==========================================================
 * 从逗号分隔字符串中解析下一个整数字段，返回指针偏移
 * ========================================================== */
static const char *App_ParseNextInt(const char *p, int32_t *out)
{
  char *end = NULL;
  long val = strtol(p, &end, 10);
  if (end == p)
  {
    return NULL;
  }
  *out = (int32_t)val;
  /* 跳过逗号 */
  if (*end == ',')
  {
    end++;
  }
  return (const char *)end;
}

static const char *App_ParseNextUint(const char *p, uint32_t *out)
{
  char *end = NULL;
  unsigned long val = strtoul(p, &end, 10);
  if (end == p)
  {
    return NULL;
  }
  *out = (uint32_t)val;
  if (*end == ',')
  {
    end++;
  }
  return (const char *)end;
}

/* ==========================================================
 * 紧凑围栏命令解析（FC/FP/FQ）
 * 由 App_HandleModuleMessage 中解码短报文后调用
 * 返回 1 表示已处理，0 表示不匹配
 * ========================================================== */
static uint8_t App_HandleCompactFenceCmd(const char *text)
{
  char bt_buf[256];
  const char *p;

  if ((text == NULL) || (text[0] != 'F'))
  {
    return 0U;
  }

  /* ---- FC: 圆形围栏 ---- FC<id>,<lat6>,<lng7>,<radius> */
  if ((text[1] == 'C') && (text[2] >= '0') && (text[2] <= '9'))
  {
    uint32_t id = 0U;
    uint32_t lat_raw = 0U;
    uint32_t lng_raw = 0U;
    uint32_t radius = 0U;

    p = &text[2];
    p = App_ParseNextUint(p, &id);
    if (p == NULL) { return 0U; }
    p = App_ParseNextUint(p, &lat_raw);
    if (p == NULL) { return 0U; }
    p = App_ParseNextUint(p, &lng_raw);
    if (p == NULL) { return 0U; }
    p = App_ParseNextUint(p, &radius);
    if (p == NULL) { return 0U; }

    double lat = App_PaddedNmeaToDec(lat_raw, 6, 'N');
    double lng = App_PaddedNmeaToDec(lng_raw, 7, 'E');

    if ((id < 1U) || (id > 9U) || (radius == 0U))
    {
      App_SendBtText("Fence receive FAILED: FC invalid\r\n");
      return 1U;
    }

    /* 蓝牙转发标准 FENCE_CFG 格式给App */
    (void)snprintf(bt_buf, sizeof(bt_buf),
                   "FENCE_CFG:C,%" PRIu32 ",%.5f,%.5f,%.1f\r\n",
                   id, lat, lng, (double)radius);
    App_SendBtText(bt_buf);
    return 1U;
  }

  /* ---- FP: 多边形绝对坐标 ---- FP<id>,<lat6>,<lng7>,<lat6>,<lng7>,... */
  if ((text[1] == 'P') && (text[2] >= '0') && (text[2] <= '9'))
  {
    uint32_t id = 0U;
    double vertices[FENCE_MAX_VERTICES][2];
    int count = 0;

    p = &text[2];
    p = App_ParseNextUint(p, &id);
    if (p == NULL) { return 0U; }

    /* 交替解析纬度6位+经度7位 */
    while ((*p != '\0') && (*p != '\r') && (*p != '\n') && (count < FENCE_MAX_VERTICES))
    {
      uint32_t lat_raw = 0U;
      uint32_t lng_raw = 0U;
      const char *next;

      next = App_ParseNextUint(p, &lat_raw);
      if (next == NULL) { break; }
      p = next;

      next = App_ParseNextUint(p, &lng_raw);
      if (next == NULL) { break; }
      p = next;

      vertices[count][0] = App_PaddedNmeaToDec(lng_raw, 7, 'E'); /* 经度 */
      vertices[count][1] = App_PaddedNmeaToDec(lat_raw, 6, 'N'); /* 纬度 */
      count++;
    }

    if (count >= 3)
    {
      int i;
      if ((id < 1U) || (id > 9U))
      {
        App_SendBtText("Fence receive FAILED: FP invalid\r\n");
        return 1U;
      }

      /* 蓝牙转发标准 FENCE_CFG:P 格式给App */
      int offset = snprintf(bt_buf, sizeof(bt_buf),
                            "FENCE_CFG:P,%" PRIu32 ",%d", id, count);
      for (i = 0; (i < count) && (offset < 240); i++)
      {
        offset += snprintf(bt_buf + offset, sizeof(bt_buf) - (size_t)offset,
                           ",%.5f,%.5f", vertices[i][1], vertices[i][0]);
      }
      bt_buf[offset++] = '\r';
      bt_buf[offset++] = '\n';
      bt_buf[offset] = '\0';
      App_SendBtText(bt_buf);
      return 1U;
    }
    return 0U;
  }

  /* ---- FQ: 多边形偏移编码 ---- FQ<id>,<lat6>,<lng7>,<dlat>,<dlng>,... */
  if ((text[1] == 'Q') && (text[2] >= '0') && (text[2] <= '9'))
  {
    uint32_t id = 0U;
    uint32_t lat0_raw = 0U;
    uint32_t lng0_raw = 0U;
    double vertices[FENCE_MAX_VERTICES][2];
    int count = 0;

    p = &text[2];
    p = App_ParseNextUint(p, &id);
    if (p == NULL) { return 0U; }
    p = App_ParseNextUint(p, &lat0_raw);
    if (p == NULL) { return 0U; }
    p = App_ParseNextUint(p, &lng0_raw);
    if (p == NULL) { return 0U; }

    /* 基准点（第1个顶点） */
    double base_lat = App_PaddedNmeaToDec(lat0_raw, 6, 'N');
    double base_lng = App_PaddedNmeaToDec(lng0_raw, 7, 'E');
    vertices[0][0] = base_lng; /* 经度 */
    vertices[0][1] = base_lat; /* 纬度 */
    count = 1;

    /* 后续顶点为偏移量（单位 0.001° ≈ 111m） */
    while ((*p != '\0') && (*p != '\r') && (*p != '\n') && (count < FENCE_MAX_VERTICES))
    {
      int32_t dlat = 0;
      int32_t dlng = 0;
      const char *next;

      next = App_ParseNextInt(p, &dlat);
      if (next == NULL) { break; }
      p = next;

      next = App_ParseNextInt(p, &dlng);
      if (next == NULL) { break; }
      p = next;

      vertices[count][1] = base_lat + ((double)dlat * 0.001); /* 纬度 */
      vertices[count][0] = base_lng + ((double)dlng * 0.001); /* 经度 */
      count++;
    }

    if (count >= 3)
    {
      int i;
      if ((id < 1U) || (id > 9U))
      {
        App_SendBtText("Fence receive FAILED: FQ invalid\r\n");
        return 1U;
      }

      /* 蓝牙转发展开后的标准 FENCE_CFG:P 格式 */
      int offset = snprintf(bt_buf, sizeof(bt_buf),
                            "FENCE_CFG:P,%" PRIu32 ",%d", id, count);
      for (i = 0; (i < count) && (offset < 240); i++)
      {
        offset += snprintf(bt_buf + offset, sizeof(bt_buf) - (size_t)offset,
                           ",%.5f,%.5f", vertices[i][1], vertices[i][0]);
      }
      bt_buf[offset++] = '\r';
      bt_buf[offset++] = '\n';
      bt_buf[offset] = '\0';
      App_SendBtText(bt_buf);
      return 1U;
    }
    return 0U;
  }

  return 0U;
}

/* -------------------------------------------------------------------------- */
/* 由 freertos.c task 函数调用的周期/消息入口（从原 task 体抽出，行为不变）。 */
/* -------------------------------------------------------------------------- */

void App_PollLoopSend(void)
{
  if ((g_loopSendEnabled != 0U) &&
      (g_targetCardId[0] != '\0') &&
      ((uint32_t)(HAL_GetTick() - g_loopSendLastTick) >= g_loopSendIntervalMs))
  {
    g_loopSendLastTick = HAL_GetTick();
    if (App_SendBd2Message(g_targetCardId, g_loopSendMessage) != 0U)
    {
      char buf[64];
      (void)snprintf(buf, sizeof(buf), "Loop sent [%s] to %s\r\n",
                     g_loopSendMessage, g_targetCardId);
      App_SendBtText(buf);
    }
    else
    {
      App_SendBtText("Loop send failed\r\n");
    }
  }
}

void App_ProcessModuleMessage(const app_line_msg_t *msg)
{
  static uint32_t s_gnssLogTick = 0U;

  if (msg == NULL)
  {
    return;
  }

  if ((msg->source == APP_UART_SOURCE_RD) && (g_currentMode == APP_MODE_RD))
  {
    App_HandleModuleMessage(msg);
  }
  else if ((msg->source == APP_UART_SOURCE_RD) && (g_currentMode == APP_MODE_RN))
  {
    /* RN 模式下透传 RD 原始数据到蓝牙，便于查看 BDFKI 等反馈 */
    App_HandleModuleMessage(msg);
  }
  else if ((msg->source == APP_UART_SOURCE_GNSS) &&
           (g_currentMode == APP_MODE_RN) &&
           (App_IsGnrmcSentence(msg) != 0U))
  {
    uint32_t nowTick = HAL_GetTick();
    app_location_point_t point;
    char reportPacket[APP_LOCATION_REPORT_TEXT_MAX_LEN + 1U];

    /* 解析 RMC 用于电子围栏检测 */
    if (AppLocationReport_ParseRmc((const char *)msg->data, &point) != 0U)
    {
      fence_check_location(point.lat_nmea, point.lat_dir,
                           point.lon_nmea, point.lon_dir);
    }

    App_HandleModuleMessage(msg);
    if (AppLocationReport_ProcessRmc(&g_locationReporter,
                                     (const char *)msg->data,
                                     nowTick,
                                     reportPacket,
                                     sizeof(reportPacket)) != 0U)
    {
      if (App_SendRnLocationReport(reportPacket) == 0U)
      {
        App_SendBtText("RN report send failed\r\n");
      }
    }
    else if ((uint32_t)(nowTick - s_gnssLogTick) >= 30000UL)
    {
      char diagBuf[80];
      /* 每 30 秒输出一次状态，方便诊断 */
      s_gnssLogTick = nowTick;
      uint32_t elapsedS = (uint32_t)(nowTick - g_locationReporter.last_report_ms) / 1000U;
      uint32_t intervalS = g_locationReporter.interval_ms / 1000U;
      (void)snprintf(diagBuf, sizeof(diagBuf),
                     "GNSS: pts=%u el=%lus iv=%lus\r\n",
                     (unsigned)g_locationReporter.point_count,
                     (unsigned long)elapsedS,
                     (unsigned long)intervalS);
      App_SendBtText(diagBuf);
    }
  }
}

