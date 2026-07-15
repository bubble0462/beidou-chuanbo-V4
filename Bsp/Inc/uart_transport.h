#ifndef UART_TRANSPORT_H
#define UART_TRANSPORT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "uart_line.h"
#include "cmsis_os.h"
#include "stm32l4xx_hal.h"

/*
 * 初始化：注入 BT 命令队列、模块（RD/GNSS）消息队列、两路发送互斥锁。
 * 队列/互斥锁由 freertos.c 的 RTOS 配置创建，本模块只持有句柄。
 */
void UartTransport_Init(osMessageQueueId_t btQueue,
                        osMessageQueueId_t moduleQueue,
                        osMutexId_t btTxMutex,
                        osMutexId_t rdTxMutex);

/* 启动 LPUART1 / USART1(DMA) / USART3 接收。 */
void UartTransport_StartRx(void);

/* GNSS 接收使能：RN 模式置 1，RD 模式置 0（同时清 GNSS 缓冲）。 */
void UartTransport_SetGnssRxEnabled(uint8_t enabled);

/* defaultTask 周期轮询 USART1 DMA 环形缓冲，组装 RD 行并入队。 */
void UartTransport_PollRdDma(void);

/* 清零 RD 接收统计（"rd diag reset" 命令用）。 */
void UartTransport_ResetRdStats(void);

/* 发送。USART1=北斗 RDSS，LPUART1=蓝牙。 */
HAL_StatusTypeDef App_SendRd(const uint8_t *data, uint16_t length);
void App_SendBt(const uint8_t *data, uint16_t length);
void App_SendBtText(const char *text);
void App_SendBtLine(const uint8_t *data, uint16_t length);

/* RD 诊断输出。 */
void App_SendRdDiagnostics(void);

/* 清指定来源的接收组装状态。 */
void App_ResetRxState(app_uart_source_t source);

/* 重启指定 UART 的接收（IT 或 DMA）。 */
void App_RestartRx(UART_HandleTypeDef *huart);

/* HAL 回调入口（main.c 的 HAL_UART_*Callback 转发到此）。 */
void App_UartRxCallback(UART_HandleTypeDef *huart);
void App_UartRxEventCallback(UART_HandleTypeDef *huart, uint16_t size);
void App_UartErrorCallback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* UART_TRANSPORT_H */
