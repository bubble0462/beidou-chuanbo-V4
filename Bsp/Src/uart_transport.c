/*
 * uart_transport.c
 * UART 收发 / DMA / 行组装 / 队列分发。从 freertos.c 抽出，行为不变。
 * 所有 RX 缓冲、DMA 游标、stats 收口为本模块 static，外部经接口访问。
 */

#include "uart_transport.h"
#include "usart.h"

#include <stdio.h>
#include <string.h>

#define APP_RD_DMA_BUFFER_SIZE         1024U

/* 注入的句柄。 */
static osMessageQueueId_t g_btQueueHandle = NULL;
static osMessageQueueId_t g_moduleQueueHandle = NULL;
static osMutexId_t g_btTxMutexHandle = NULL;
static osMutexId_t g_rdTxMutexHandle = NULL;

/* GNSS 接收是否使能（RN 模式使能）。替代原对 g_currentMode 的直接判断。 */
static uint8_t g_gnssRxEnabled = 0U;

static uint8_t g_btRxByte = 0U;
static uint8_t g_gnssRxByte = 0U;

static uint8_t g_btRxBuffer[APP_MAX_LINE_SIZE + 1U];
static uint8_t g_rdRxBuffer[APP_MAX_LINE_SIZE + 1U];
static uint8_t g_gnssRxBuffer[APP_MAX_LINE_SIZE + 1U];
static uint8_t g_rdDmaBuffer[APP_RD_DMA_BUFFER_SIZE];
static volatile uint16_t g_btRxLength = 0U;
static volatile uint16_t g_rdRxLength = 0U;
static volatile uint16_t g_gnssRxLength = 0U;
static volatile uint16_t g_rdDmaReadPos = 0U;
static volatile uint8_t g_rdDiscardUntilFrameStart = 0U;

typedef struct
{
  volatile uint32_t rxBytes;
  volatile uint32_t rxEvents;
  volatile uint32_t completeFrames;
  volatile uint32_t uartErrors;
  volatile uint32_t rxRestarts;
  volatile uint32_t rxRestartFailures;
  volatile uint32_t frameOverflows;
  volatile uint32_t queueDrops;
  volatile uint32_t lastHalError;
} app_rd_rx_stats_t;

static app_rd_rx_stats_t g_rdRxStats = {0};

static app_line_msg_t g_btQueueScratch;
static app_line_msg_t g_rdQueueScratch;
static app_line_msg_t g_gnssQueueScratch;

static void App_ProcessRxByteFromIsr(app_uart_source_t source, uint8_t byte);
static void App_QueueLineFromIsr(osMessageQueueId_t queue, app_uart_source_t source,
                                 uint8_t *buffer, volatile uint16_t *length);
static HAL_StatusTypeDef App_StartRdDmaRx(void);
static void App_ProcessRdDmaRange(uint16_t start, uint16_t end);

void UartTransport_Init(osMessageQueueId_t btQueue,
                        osMessageQueueId_t moduleQueue,
                        osMutexId_t btTxMutex,
                        osMutexId_t rdTxMutex)
{
  g_btQueueHandle = btQueue;
  g_moduleQueueHandle = moduleQueue;
  g_btTxMutexHandle = btTxMutex;
  g_rdTxMutexHandle = rdTxMutex;
}

void UartTransport_StartRx(void)
{
  App_RestartRx(&hlpuart1);
  App_RestartRx(&huart1);
  App_RestartRx(&huart3);
}

void UartTransport_SetGnssRxEnabled(uint8_t enabled)
{
  g_gnssRxEnabled = enabled;
  if (enabled == 0U)
  {
    App_ResetRxState(APP_UART_SOURCE_GNSS);
  }
}

void UartTransport_ResetRdStats(void)
{
  memset(&g_rdRxStats, 0, sizeof(g_rdRxStats));
}

void App_UartRxCallback(UART_HandleTypeDef *huart)
{
  if (huart == NULL)
  {
    return;
  }

  if (huart->Instance == LPUART1)
  {
    App_ProcessRxByteFromIsr(APP_UART_SOURCE_BT, g_btRxByte);
    App_RestartRx(&hlpuart1);
  }
  else if (huart->Instance == USART1)
  {
    /* USART1 is continuously received by DMA; data arrives via RxEvent. */
  }
  else if (huart->Instance == USART3)
  {
    if (g_gnssRxEnabled != 0U)
    {
      App_ProcessRxByteFromIsr(APP_UART_SOURCE_GNSS, g_gnssRxByte);
    }
    else
    {
      App_ResetRxState(APP_UART_SOURCE_GNSS);
    }

    App_RestartRx(&huart3);
  }
}

void App_UartRxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
  if ((huart == NULL) || (huart->Instance != USART1) ||
      (size == 0U) || (size > APP_RD_DMA_BUFFER_SIZE))
  {
    return;
  }

  /* DMA is drained from the control task every 20 ms. The event remains a
   * diagnostic signal only, so IDLE/HT/TC timing cannot batch App logs. */
  g_rdRxStats.rxEvents++;
}

void App_UartErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == NULL)
  {
    return;
  }

  if (huart->Instance == LPUART1)
  {
    App_ResetRxState(APP_UART_SOURCE_BT);
    App_RestartRx(&hlpuart1);
  }
  else if (huart->Instance == USART1)
  {
    g_rdRxStats.uartErrors++;
    g_rdRxStats.lastHalError = huart->ErrorCode;
    App_ResetRxState(APP_UART_SOURCE_RD);
    (void)HAL_UART_AbortReceive(&huart1);
    App_RestartRx(&huart1);
  }
  else if (huart->Instance == USART3)
  {
    App_ResetRxState(APP_UART_SOURCE_GNSS);
    App_RestartRx(&huart3);
  }
}

void App_ResetRxState(app_uart_source_t source)
{
  switch (source)
  {
    case APP_UART_SOURCE_BT:
      g_btRxLength = 0U;
      memset(g_btRxBuffer, 0, sizeof(g_btRxBuffer));
      break;

    case APP_UART_SOURCE_RD:
      g_rdRxLength = 0U;
      g_rdDiscardUntilFrameStart = 0U;
      memset(g_rdRxBuffer, 0, sizeof(g_rdRxBuffer));
      break;

    case APP_UART_SOURCE_GNSS:
      g_gnssRxLength = 0U;
      memset(g_gnssRxBuffer, 0, sizeof(g_gnssRxBuffer));
      break;

    default:
      break;
  }
}

void App_SendBt(const uint8_t *data, uint16_t length)
{
  if ((data == NULL) || (length == 0U) || (g_btTxMutexHandle == NULL))
  {
    return;
  }

  if (osMutexAcquire(g_btTxMutexHandle, osWaitForever) == osOK)
  {
    (void)HAL_UART_Transmit(&hlpuart1, (uint8_t *)data, length, HAL_MAX_DELAY);
    (void)osMutexRelease(g_btTxMutexHandle);
  }
}

void App_SendBtText(const char *text)
{
  if (text == NULL)
  {
    return;
  }

  App_SendBt((const uint8_t *)text, (uint16_t)strlen(text));
}

void App_SendBtLine(const uint8_t *data, uint16_t length)
{
  static const uint8_t lineEnding[] = "\r\n";

  if ((data == NULL) || (length == 0U) || (g_btTxMutexHandle == NULL))
  {
    return;
  }

  if (osMutexAcquire(g_btTxMutexHandle, osWaitForever) == osOK)
  {
    (void)HAL_UART_Transmit(&hlpuart1, (uint8_t *)data, length, HAL_MAX_DELAY);
    (void)HAL_UART_Transmit(&hlpuart1, (uint8_t *)lineEnding,
                            (uint16_t)(sizeof(lineEnding) - 1U), HAL_MAX_DELAY);
    (void)osMutexRelease(g_btTxMutexHandle);
  }
}

HAL_StatusTypeDef App_SendRd(const uint8_t *data, uint16_t length)
{
  HAL_StatusTypeDef status = HAL_ERROR;

  if ((data == NULL) || (length == 0U) || (g_rdTxMutexHandle == NULL))
  {
    return HAL_ERROR;
  }

  if (osMutexAcquire(g_rdTxMutexHandle, osWaitForever) == osOK)
  {
    status = HAL_UART_Transmit(&huart1, (uint8_t *)data, length, 3000U);
    (void)osMutexRelease(g_rdTxMutexHandle);
  }

  return status;
}

void App_SendRdDiagnostics(void)
{
  char text[240];

  (void)snprintf(text, sizeof(text),
                 "RD diag bytes=%lu events=%lu frames=%lu errors=%lu "
                 "restarts=%lu restart_fail=%lu overflow=%lu drops=%lu "
                 "last_error=0x%08lX pos=%u\r\n",
                 (unsigned long)g_rdRxStats.rxBytes,
                 (unsigned long)g_rdRxStats.rxEvents,
                 (unsigned long)g_rdRxStats.completeFrames,
                 (unsigned long)g_rdRxStats.uartErrors,
                 (unsigned long)g_rdRxStats.rxRestarts,
                 (unsigned long)g_rdRxStats.rxRestartFailures,
                 (unsigned long)g_rdRxStats.frameOverflows,
                 (unsigned long)g_rdRxStats.queueDrops,
                 (unsigned long)g_rdRxStats.lastHalError,
                 (unsigned)g_rdDmaReadPos);
  App_SendBtText(text);
}

void App_RestartRx(UART_HandleTypeDef *huart)
{
  if (huart == NULL)
  {
    return;
  }

  if (huart->Instance == LPUART1)
  {
    (void)HAL_UART_Receive_IT(&hlpuart1, &g_btRxByte, 1U);
  }
  else if (huart->Instance == USART1)
  {
    (void)App_StartRdDmaRx();
  }
  else if (huart->Instance == USART3)
  {
    (void)HAL_UART_Receive_IT(&huart3, &g_gnssRxByte, 1U);
  }
}

static HAL_StatusTypeDef App_StartRdDmaRx(void)
{
  HAL_StatusTypeDef status;

  g_rdDmaReadPos = 0U;
  status = HAL_UARTEx_ReceiveToIdle_DMA(&huart1, g_rdDmaBuffer, APP_RD_DMA_BUFFER_SIZE);
  if (status == HAL_OK)
  {
    g_rdRxStats.rxRestarts++;
  }
  else
  {
    g_rdRxStats.rxRestartFailures++;
  }

  return status;
}

void UartTransport_PollRdDma(void)
{
  uint16_t writePos;
  uint16_t readPos;

  if ((huart1.hdmarx == NULL) ||
      (huart1.hdmarx->State != HAL_DMA_STATE_BUSY))
  {
    (void)App_StartRdDmaRx();
    return;
  }

  writePos = (uint16_t)(APP_RD_DMA_BUFFER_SIZE -
                        __HAL_DMA_GET_COUNTER(huart1.hdmarx));
  if (writePos >= APP_RD_DMA_BUFFER_SIZE)
  {
    writePos = 0U;
  }

  readPos = g_rdDmaReadPos;
  if (writePos == readPos)
  {
    return;
  }

  if (writePos > readPos)
  {
    App_ProcessRdDmaRange(readPos, writePos);
  }
  else
  {
    App_ProcessRdDmaRange(readPos, APP_RD_DMA_BUFFER_SIZE);
    if (writePos > 0U)
    {
      App_ProcessRdDmaRange(0U, writePos);
    }
  }

  g_rdDmaReadPos = writePos;
}

static void App_ProcessRdDmaRange(uint16_t start, uint16_t end)
{
  uint16_t index;

  if ((start >= APP_RD_DMA_BUFFER_SIZE) ||
      (end > APP_RD_DMA_BUFFER_SIZE) || (start >= end))
  {
    return;
  }

  g_rdRxStats.rxBytes += (uint32_t)(end - start);
  for (index = start; index < end; index++)
  {
    App_ProcessRxByteFromIsr(APP_UART_SOURCE_RD, g_rdDmaBuffer[index]);
  }
}

static void App_ProcessRxByteFromIsr(app_uart_source_t source, uint8_t byte)
{
  switch (source)
  {
    case APP_UART_SOURCE_BT:
      if (g_btRxLength < APP_MAX_LINE_SIZE)
      {
        g_btRxBuffer[g_btRxLength++] = byte;
      }
      else
      {
        App_QueueLineFromIsr(g_btQueueHandle, APP_UART_SOURCE_BT, g_btRxBuffer, &g_btRxLength);
        g_btRxBuffer[g_btRxLength++] = byte;
      }

      if (byte == '\n')
      {
        App_QueueLineFromIsr(g_btQueueHandle, APP_UART_SOURCE_BT, g_btRxBuffer, &g_btRxLength);
      }
      break;

    case APP_UART_SOURCE_RD:
      if (byte == '$')
      {
        g_rdRxLength = 0U;
        g_rdDiscardUntilFrameStart = 0U;
        g_rdRxBuffer[g_rdRxLength++] = byte;
      }
      else if (g_rdDiscardUntilFrameStart != 0U)
      {
        /* Drop the damaged frame until '$' starts a fresh one. */
      }
      else if ((byte == '\r') || (byte == '\n'))
      {
        if (g_rdRxLength > 0U)
        {
          App_QueueLineFromIsr(g_moduleQueueHandle, APP_UART_SOURCE_RD,
                               g_rdRxBuffer, &g_rdRxLength);
        }
      }
      else if (g_rdRxLength > 0U)
      {
        if (g_rdRxLength < APP_MAX_LINE_SIZE)
        {
          g_rdRxBuffer[g_rdRxLength++] = byte;
        }
        else
        {
          g_rdRxStats.frameOverflows++;
          g_rdRxLength = 0U;
          g_rdDiscardUntilFrameStart = 1U;
          memset(g_rdRxBuffer, 0, sizeof(g_rdRxBuffer));
        }
      }
      break;

    case APP_UART_SOURCE_GNSS:
      if (g_gnssRxLength < APP_MAX_LINE_SIZE)
      {
        g_gnssRxBuffer[g_gnssRxLength++] = byte;
      }
      else
      {
        App_QueueLineFromIsr(g_moduleQueueHandle, APP_UART_SOURCE_GNSS, g_gnssRxBuffer, &g_gnssRxLength);
        g_gnssRxBuffer[g_gnssRxLength++] = byte;
      }

      if (byte == '\n')
      {
        App_QueueLineFromIsr(g_moduleQueueHandle, APP_UART_SOURCE_GNSS, g_gnssRxBuffer, &g_gnssRxLength);
      }
      break;

    default:
      break;
  }
}

static void App_QueueLineFromIsr(osMessageQueueId_t queue, app_uart_source_t source,
                                 uint8_t *buffer, volatile uint16_t *length)
{
  app_line_msg_t *message;
  uint16_t copyLength = 0U;

  if ((queue == NULL) || (buffer == NULL) || (length == NULL) || (*length == 0U))
  {
    return;
  }

  if (source == APP_UART_SOURCE_BT)
  {
    message = &g_btQueueScratch;
  }
  else if (source == APP_UART_SOURCE_RD)
  {
    message = &g_rdQueueScratch;
  }
  else
  {
    message = &g_gnssQueueScratch;
  }
  memset(message, 0, sizeof(*message));

  copyLength = *length;
  if (copyLength > APP_MAX_LINE_SIZE)
  {
    copyLength = APP_MAX_LINE_SIZE;
  }

  message->source = (uint8_t)source;
  message->length = copyLength;
  memcpy(message->data, buffer, copyLength);
  message->data[copyLength] = '\0';

  if (osMessageQueuePut(queue, message, 0U, 0U) == osOK)
  {
    if (source == APP_UART_SOURCE_RD)
    {
      g_rdRxStats.completeFrames++;
    }
  }
  else if (source == APP_UART_SOURCE_RD)
  {
    g_rdRxStats.queueDrops++;
  }

  *length = 0U;
  memset(buffer, 0, APP_MAX_LINE_SIZE + 1U);
}
