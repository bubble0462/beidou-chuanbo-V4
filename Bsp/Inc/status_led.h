/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : status_led.h
  * @brief          : Status LED behavior for the V4 ship terminal.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __STATUS_LED_H
#define __STATUS_LED_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void StatusLed_Init(void);
void StatusLed_Start(void);
void StatusLed_TickFromIsr(void);

uint8_t StatusLed_CanBeginSafeSend(void);
uint8_t StatusLed_BeginSafeSend(void);
void StatusLed_BeginSosSend(void);
void StatusLed_NotifySafeDispatchFailed(void);
void StatusLed_NotifySosDispatchFailed(void);
void StatusLed_NotifyBdfkiResult(uint8_t success);

void StatusLed_SetShutdownProgressFromIsr(uint16_t holdMs);
void StatusLed_CancelShutdownFromIsr(void);
void StatusLed_ForceOffFromIsr(void);

#ifdef __cplusplus
}
#endif

#endif /* __STATUS_LED_H */
