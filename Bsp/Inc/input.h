#ifndef INPUT_H
#define INPUT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "cmsis_os.h"
#include "stm32l4xx_hal.h"

/* 注入 SAFE/SOS 信号量句柄（由 freertos.c 的 RTOS 配置创建）。 */
void Input_Init(osSemaphoreId_t safeSem, osSemaphoreId_t sosSem);

/* GPIO EXTI 回调入口（main.c 的 HAL_GPIO_EXTICallback 转发到此）。
 * 处理 PB8 SAFE / PB9 SOS 按键的防抖与信号量释放。 */
void App_GpioExtiCallback(uint16_t GPIO_Pin);

/* 定时器回调入口（main.c 的 HAL_TIM_PeriodElapsedCallback 转发到此）。
 * 处理 TIM16 驱动的电源键长按扫描与关机时序。 */
void App_TimerElapsedCallback(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
}
#endif

#endif /* INPUT_H */
