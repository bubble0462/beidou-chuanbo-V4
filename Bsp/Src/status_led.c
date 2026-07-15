/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : status_led.c
  * @brief          : Centralized status LED behavior for the V4 ship terminal.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "status_led.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

#define STATUS_LED_TICK_MS                    1U
#define STATUS_LED_BOOT_SELF_TEST_MS          400U
#define STATUS_LED_HEARTBEAT_PERIOD_MS        5000U
#define STATUS_LED_HEARTBEAT_ON_MS            120U
#define STATUS_LED_ARM_FLASH_MS               120U
#define STATUS_LED_ARM_FLASH_COUNT            2U
#define STATUS_LED_BREATH_PERIOD_MS           1200U
#define STATUS_LED_BREATH_PWM_PERIOD_MS        10U
#define STATUS_LED_ACK_TIMEOUT_MS             30000U
#define STATUS_LED_SUCCESS_FLASH_MS           120U
#define STATUS_LED_SAFE_SUCCESS_FLASH_COUNT   3U
#define STATUS_LED_SOS_SUCCESS_FLASH_COUNT    5U
#define STATUS_LED_FAILURE_FLASH_MS           150U
#define STATUS_LED_FAILURE_FLASH_COUNT        3U
#define STATUS_LED_SHUTDOWN_BLUE_OFF_MS       1100U
#define STATUS_LED_SHUTDOWN_YELLOW_OFF_MS     2200U
#define STATUS_LED_SHUTDOWN_READY_MS          3300U

typedef enum
{
  STATUS_LED_EVENT_NONE = 0,
  STATUS_LED_EVENT_SAFE,
  STATUS_LED_EVENT_SOS
} status_led_event_t;

typedef enum
{
  STATUS_LED_PHASE_IDLE = 0,
  STATUS_LED_PHASE_BOOT_SELF_TEST,
  STATUS_LED_PHASE_ARM_FLASH,
  STATUS_LED_PHASE_WAIT_ACK,
  STATUS_LED_PHASE_SUCCESS_FLASH,
  STATUS_LED_PHASE_FAILURE_FLASH
} status_led_phase_t;

typedef struct
{
  volatile uint32_t tickMs;
  volatile uint16_t shutdownHoldMs;
  volatile uint8_t initialized;
  volatile uint8_t shutdownActive;
  volatile uint8_t shutdownForceOff;
  volatile uint32_t outputMask;
  volatile uint8_t pendingAckValid;
  volatile uint8_t pendingAckSuccess;
  volatile status_led_event_t event;
  volatile status_led_phase_t phase;
  volatile uint32_t phaseStartedMs;
} status_led_state_t;

static status_led_state_t g_statusLed = {0};

static void StatusLed_Write(uint8_t yellowOn, uint8_t redOn, uint8_t blueOn);
static void StatusLed_StartEvent(status_led_event_t event);
static uint8_t StatusLed_IsPulseOn(uint32_t elapsedMs, uint32_t intervalMs);
static uint8_t StatusLed_IsBreathOn(uint32_t elapsedMs);
static uint32_t StatusLed_EventSuccessFlashCount(void);
static void StatusLed_ShowEvent(void);
static void StatusLed_ShowIdle(void);

void StatusLed_Init(void)
{
  g_statusLed.tickMs = 0U;
  g_statusLed.shutdownHoldMs = 0U;
  g_statusLed.shutdownActive = 0U;
  g_statusLed.shutdownForceOff = 0U;
  g_statusLed.outputMask = 0xFFFFFFFFU;
  g_statusLed.pendingAckValid = 0U;
  g_statusLed.pendingAckSuccess = 0U;
  g_statusLed.event = STATUS_LED_EVENT_NONE;
  g_statusLed.phase = STATUS_LED_PHASE_IDLE;
  g_statusLed.phaseStartedMs = 0U;
  g_statusLed.initialized = 1U;
  StatusLed_Write(0U, 0U, 0U);
}

void StatusLed_Start(void)
{
  taskENTER_CRITICAL();
  g_statusLed.event = STATUS_LED_EVENT_NONE;
  g_statusLed.pendingAckValid = 0U;
  g_statusLed.phaseStartedMs = g_statusLed.tickMs;
  g_statusLed.phase = STATUS_LED_PHASE_BOOT_SELF_TEST;
  taskEXIT_CRITICAL();
}

void StatusLed_TickFromIsr(void)
{
  uint32_t elapsedMs;

  if (g_statusLed.initialized == 0U)
  {
    return;
  }

  if (g_statusLed.shutdownForceOff != 0U)
  {
    StatusLed_Write(0U, 0U, 0U);
    return;
  }

  if (g_statusLed.shutdownActive != 0U)
  {
    if (g_statusLed.shutdownHoldMs < STATUS_LED_SHUTDOWN_BLUE_OFF_MS)
    {
      StatusLed_Write(1U, 1U, 1U);
    }
    else if (g_statusLed.shutdownHoldMs < STATUS_LED_SHUTDOWN_YELLOW_OFF_MS)
    {
      StatusLed_Write(1U, 1U, 0U);
    }
    else if (g_statusLed.shutdownHoldMs < STATUS_LED_SHUTDOWN_READY_MS)
    {
      StatusLed_Write(0U, 1U, 0U);
    }
    else
    {
      StatusLed_Write(0U, 0U, 0U);
    }
    return;
  }

  g_statusLed.tickMs += STATUS_LED_TICK_MS;
  elapsedMs = g_statusLed.tickMs - g_statusLed.phaseStartedMs;

  switch (g_statusLed.phase)
  {
    case STATUS_LED_PHASE_BOOT_SELF_TEST:
      if (elapsedMs >= STATUS_LED_BOOT_SELF_TEST_MS)
      {
        g_statusLed.phaseStartedMs = g_statusLed.tickMs;
        g_statusLed.phase = STATUS_LED_PHASE_IDLE;
      }
      break;

    case STATUS_LED_PHASE_ARM_FLASH:
      if (elapsedMs >= (STATUS_LED_ARM_FLASH_MS * STATUS_LED_ARM_FLASH_COUNT * 2U))
      {
        g_statusLed.phaseStartedMs = g_statusLed.tickMs;
        if (g_statusLed.pendingAckValid != 0U)
        {
          g_statusLed.phase = (g_statusLed.pendingAckSuccess != 0U) ?
                              STATUS_LED_PHASE_SUCCESS_FLASH : STATUS_LED_PHASE_FAILURE_FLASH;
          g_statusLed.pendingAckValid = 0U;
        }
        else
        {
          g_statusLed.phase = STATUS_LED_PHASE_WAIT_ACK;
        }
      }
      break;

    case STATUS_LED_PHASE_WAIT_ACK:
      if (elapsedMs >= STATUS_LED_ACK_TIMEOUT_MS)
      {
        g_statusLed.phaseStartedMs = g_statusLed.tickMs;
        g_statusLed.phase = STATUS_LED_PHASE_FAILURE_FLASH;
      }
      break;

    case STATUS_LED_PHASE_SUCCESS_FLASH:
      if (elapsedMs >= (STATUS_LED_SUCCESS_FLASH_MS *
                        StatusLed_EventSuccessFlashCount() * 2U))
      {
        g_statusLed.event = STATUS_LED_EVENT_NONE;
        g_statusLed.phaseStartedMs = g_statusLed.tickMs;
        g_statusLed.phase = STATUS_LED_PHASE_IDLE;
      }
      break;

    case STATUS_LED_PHASE_FAILURE_FLASH:
      if (elapsedMs >= (STATUS_LED_FAILURE_FLASH_MS *
                        STATUS_LED_FAILURE_FLASH_COUNT * 2U))
      {
        g_statusLed.event = STATUS_LED_EVENT_NONE;
        g_statusLed.phaseStartedMs = g_statusLed.tickMs;
        g_statusLed.phase = STATUS_LED_PHASE_IDLE;
      }
      break;

    case STATUS_LED_PHASE_IDLE:
    default:
      break;
  }

  elapsedMs = g_statusLed.tickMs - g_statusLed.phaseStartedMs;

  switch (g_statusLed.phase)
  {
    case STATUS_LED_PHASE_BOOT_SELF_TEST:
      StatusLed_Write(1U, 1U, 1U);
      break;

    case STATUS_LED_PHASE_ARM_FLASH:
      if (g_statusLed.event == STATUS_LED_EVENT_SOS)
      {
        StatusLed_Write(0U, StatusLed_IsPulseOn(elapsedMs, STATUS_LED_ARM_FLASH_MS), 0U);
      }
      else
      {
        StatusLed_Write(0U, 0U, StatusLed_IsPulseOn(elapsedMs, STATUS_LED_ARM_FLASH_MS));
      }
      break;

    case STATUS_LED_PHASE_WAIT_ACK:
      StatusLed_ShowEvent();
      break;

    case STATUS_LED_PHASE_SUCCESS_FLASH:
      if (g_statusLed.event == STATUS_LED_EVENT_SOS)
      {
        StatusLed_Write(0U, StatusLed_IsPulseOn(elapsedMs, STATUS_LED_SUCCESS_FLASH_MS), 0U);
      }
      else
      {
        StatusLed_Write(0U, 0U, StatusLed_IsPulseOn(elapsedMs, STATUS_LED_SUCCESS_FLASH_MS));
      }
      break;

    case STATUS_LED_PHASE_FAILURE_FLASH:
      StatusLed_Write(StatusLed_IsPulseOn(elapsedMs, STATUS_LED_FAILURE_FLASH_MS),
                      StatusLed_IsPulseOn(elapsedMs + STATUS_LED_FAILURE_FLASH_MS,
                                          STATUS_LED_FAILURE_FLASH_MS),
                      0U);
      break;

    case STATUS_LED_PHASE_IDLE:
    default:
      StatusLed_ShowIdle();
      break;
  }
}

uint8_t StatusLed_CanBeginSafeSend(void)
{
  uint8_t allowed;

  taskENTER_CRITICAL();
  allowed = ((g_statusLed.event == STATUS_LED_EVENT_SOS) &&
             (g_statusLed.phase != STATUS_LED_PHASE_IDLE)) ? 0U : 1U;
  taskEXIT_CRITICAL();

  return allowed;
}

uint8_t StatusLed_BeginSafeSend(void)
{
  if (StatusLed_CanBeginSafeSend() == 0U)
  {
    return 0U;
  }

  StatusLed_StartEvent(STATUS_LED_EVENT_SAFE);
  return 1U;
}

void StatusLed_BeginSosSend(void)
{
  StatusLed_StartEvent(STATUS_LED_EVENT_SOS);
}

void StatusLed_NotifySafeDispatchFailed(void)
{
  taskENTER_CRITICAL();
  if (g_statusLed.event == STATUS_LED_EVENT_SAFE)
  {
    g_statusLed.pendingAckValid = 0U;
    g_statusLed.phaseStartedMs = g_statusLed.tickMs;
    g_statusLed.phase = STATUS_LED_PHASE_FAILURE_FLASH;
  }
  taskEXIT_CRITICAL();
}

void StatusLed_NotifySosDispatchFailed(void)
{
  taskENTER_CRITICAL();
  if (g_statusLed.event == STATUS_LED_EVENT_SOS)
  {
    g_statusLed.pendingAckValid = 0U;
    g_statusLed.phaseStartedMs = g_statusLed.tickMs;
    g_statusLed.phase = STATUS_LED_PHASE_FAILURE_FLASH;
  }
  taskEXIT_CRITICAL();
}

void StatusLed_NotifyBdfkiResult(uint8_t success)
{
  taskENTER_CRITICAL();
  if ((g_statusLed.event != STATUS_LED_EVENT_NONE) &&
      (g_statusLed.phase == STATUS_LED_PHASE_ARM_FLASH))
  {
    g_statusLed.pendingAckSuccess = success;
    g_statusLed.pendingAckValid = 1U;
  }
  else if ((g_statusLed.event != STATUS_LED_EVENT_NONE) &&
           (g_statusLed.phase == STATUS_LED_PHASE_WAIT_ACK))
  {
    g_statusLed.phaseStartedMs = g_statusLed.tickMs;
    g_statusLed.phase = (success != 0U) ?
                        STATUS_LED_PHASE_SUCCESS_FLASH : STATUS_LED_PHASE_FAILURE_FLASH;
  }
  taskEXIT_CRITICAL();
}

void StatusLed_SetShutdownProgressFromIsr(uint16_t holdMs)
{
  g_statusLed.shutdownActive = 1U;
  g_statusLed.shutdownForceOff = 0U;
  g_statusLed.shutdownHoldMs = holdMs;
}

void StatusLed_CancelShutdownFromIsr(void)
{
  g_statusLed.shutdownActive = 0U;
  g_statusLed.shutdownForceOff = 0U;
  g_statusLed.shutdownHoldMs = 0U;
}

void StatusLed_ForceOffFromIsr(void)
{
  g_statusLed.shutdownActive = 0U;
  g_statusLed.shutdownForceOff = 1U;
  g_statusLed.shutdownHoldMs = 0U;
  StatusLed_Write(0U, 0U, 0U);
}

static void StatusLed_Write(uint8_t yellowOn, uint8_t redOn, uint8_t blueOn)
{
  uint32_t setPins = 0U;
  uint32_t resetPins = 0U;

  /* TIM16 (priority 5) can preempt TIM7 (priority 15).  Once shutdown
   * force-off has been requested, never let a resumed TIM7 render re-light
   * the LEDs using the stale setPins it computed before preemption. */
  if (g_statusLed.shutdownForceOff != 0U)
  {
    yellowOn = 0U;
    redOn = 0U;
    blueOn = 0U;
  }

  if (yellowOn != 0U)
  {
    setPins |= YELLOW_LED_Pin;
  }
  else
  {
    resetPins |= YELLOW_LED_Pin;
  }

  if (redOn != 0U)
  {
    setPins |= RED_LED_Pin;
  }
  else
  {
    resetPins |= RED_LED_Pin;
  }

  if (blueOn != 0U)
  {
    setPins |= BLUE_LED_Pin;
  }
  else
  {
    resetPins |= BLUE_LED_Pin;
  }

  uint32_t outputMask = setPins;

  if (g_statusLed.outputMask != outputMask)
  {
    STATUS_LED_GPIO_Port->BSRR = setPins | (resetPins << 16U);
    g_statusLed.outputMask = outputMask;
  }
}

static void StatusLed_StartEvent(status_led_event_t event)
{
  taskENTER_CRITICAL();
  g_statusLed.event = event;
  g_statusLed.pendingAckValid = 0U;
  g_statusLed.phaseStartedMs = g_statusLed.tickMs;
  g_statusLed.phase = STATUS_LED_PHASE_ARM_FLASH;
  taskEXIT_CRITICAL();
}

static uint8_t StatusLed_IsPulseOn(uint32_t elapsedMs, uint32_t intervalMs)
{
  return (((elapsedMs / intervalMs) % 2U) == 0U) ? 1U : 0U;
}

static uint8_t StatusLed_IsBreathOn(uint32_t elapsedMs)
{
  uint32_t phase = elapsedMs % STATUS_LED_BREATH_PERIOD_MS;
  uint32_t pwmPhase = elapsedMs % STATUS_LED_BREATH_PWM_PERIOD_MS;
  uint32_t dutyMs;

  dutyMs = (phase < (STATUS_LED_BREATH_PERIOD_MS / 2U)) ?
           (phase * STATUS_LED_BREATH_PWM_PERIOD_MS) / (STATUS_LED_BREATH_PERIOD_MS / 2U) :
           ((STATUS_LED_BREATH_PERIOD_MS - phase) * STATUS_LED_BREATH_PWM_PERIOD_MS) /
           (STATUS_LED_BREATH_PERIOD_MS / 2U);

  return (pwmPhase < dutyMs) ? 1U : 0U;
}

static uint32_t StatusLed_EventSuccessFlashCount(void)
{
  return (g_statusLed.event == STATUS_LED_EVENT_SOS) ?
         STATUS_LED_SOS_SUCCESS_FLASH_COUNT : STATUS_LED_SAFE_SUCCESS_FLASH_COUNT;
}

static void StatusLed_ShowEvent(void)
{
  uint32_t elapsedMs = g_statusLed.tickMs - g_statusLed.phaseStartedMs;

  if (g_statusLed.event == STATUS_LED_EVENT_SOS)
  {
    StatusLed_Write(0U, StatusLed_IsBreathOn(elapsedMs), 0U);
  }
  else if (g_statusLed.event == STATUS_LED_EVENT_SAFE)
  {
    StatusLed_Write(0U, 0U, StatusLed_IsBreathOn(elapsedMs));
  }
  else
  {
    StatusLed_ShowIdle();
  }
}

static void StatusLed_ShowIdle(void)
{
  uint32_t phase = g_statusLed.tickMs % STATUS_LED_HEARTBEAT_PERIOD_MS;
  StatusLed_Write((phase < STATUS_LED_HEARTBEAT_ON_MS) ? 1U : 0U, 0U, 0U);
}
