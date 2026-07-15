/*
 * input.c
 * 按键 EXTI 防抖（SAFE/SOS）+ 电源键长按关机扫描。从 freertos.c 抽出，行为不变。
 */

#include "input.h"
#include "main.h"
#include "status_led.h"

#define APP_DEBOUNCE_MS                80U
#define APP_POWER_KEY_SCAN_MS          10U
#define APP_POWER_OFF_TICKS            330U

typedef struct
{
  uint8_t debounceState;
  uint16_t holdTicks;
} app_power_key_t;

static osSemaphoreId_t g_safeSemHandle = NULL;
static osSemaphoreId_t g_sosSemHandle = NULL;

static uint32_t g_lastSafeTick = 0U;
static uint32_t g_lastSosTick = 0U;
static app_power_key_t g_powerKey = {0};

static void App_HandlePowerKeyScan(void);

void Input_Init(osSemaphoreId_t safeSem, osSemaphoreId_t sosSem)
{
  g_safeSemHandle = safeSem;
  g_sosSemHandle = sosSem;
}

void App_GpioExtiCallback(uint16_t GPIO_Pin)
{
  uint32_t now = HAL_GetTick();

  if ((GPIO_Pin == SAFE_Pin) &&
      (HAL_GPIO_ReadPin(SAFE_GPIO_Port, SAFE_Pin) == GPIO_PIN_RESET) &&
      ((now - g_lastSafeTick) >= APP_DEBOUNCE_MS) &&
      (g_safeSemHandle != NULL))
  {
    g_lastSafeTick = now;
    (void)osSemaphoreRelease(g_safeSemHandle);
  }
  else if ((GPIO_Pin == SOS_Pin) &&
           (HAL_GPIO_ReadPin(SOS_GPIO_Port, SOS_Pin) == GPIO_PIN_RESET) &&
           ((now - g_lastSosTick) >= APP_DEBOUNCE_MS) &&
           (g_sosSemHandle != NULL))
  {
    g_lastSosTick = now;
    (void)osSemaphoreRelease(g_sosSemHandle);
  }
}

void App_TimerElapsedCallback(TIM_HandleTypeDef *htim)
{
  if ((htim != NULL) && (htim->Instance == TIM16))
  {
    App_HandlePowerKeyScan();
  }
}

static void App_HandlePowerKeyScan(void)
{
  GPIO_PinState keyState = HAL_GPIO_ReadPin(P_SWITCH_GPIO_Port, P_SWITCH_Pin);

  switch (g_powerKey.debounceState)
  {
    case 0U:
      if (keyState == GPIO_PIN_RESET)
      {
        g_powerKey.debounceState = 1U;
      }
      break;

    case 1U:
      if (keyState == GPIO_PIN_RESET)
      {
        g_powerKey.debounceState = 2U;
        g_powerKey.holdTicks = 0U;
        HAL_GPIO_WritePin(POWER_KEEP_GPIO_Port, POWER_KEEP_Pin, GPIO_PIN_SET);
        StatusLed_SetShutdownProgressFromIsr(0U);
      }
      else
      {
        g_powerKey.debounceState = 0U;
        StatusLed_CancelShutdownFromIsr();
      }
      break;

    case 2U:
      if (keyState == GPIO_PIN_SET)
      {
        if (g_powerKey.holdTicks >= APP_POWER_OFF_TICKS)
        {
          /* Three LEDs are already off: releasing now confirms normal shutdown. */
          StatusLed_ForceOffFromIsr();
          HAL_GPIO_WritePin(POWER_KEEP_GPIO_Port, POWER_KEEP_Pin, GPIO_PIN_RESET);
        }
        else
        {
          HAL_GPIO_WritePin(POWER_KEEP_GPIO_Port, POWER_KEEP_Pin, GPIO_PIN_SET);
          StatusLed_CancelShutdownFromIsr();
        }

        g_powerKey.debounceState = 0U;
        g_powerKey.holdTicks = 0U;
      }
      else
      {
        if (g_powerKey.holdTicks < APP_POWER_OFF_TICKS)
        {
          g_powerKey.holdTicks++;
        }

        HAL_GPIO_WritePin(POWER_KEEP_GPIO_Port, POWER_KEEP_Pin, GPIO_PIN_SET);
        StatusLed_SetShutdownProgressFromIsr(
          (uint16_t)(g_powerKey.holdTicks * APP_POWER_KEY_SCAN_MS));
      }
      break;

    default:
      g_powerKey.debounceState = 0U;
      g_powerKey.holdTicks = 0U;
      StatusLed_CancelShutdownFromIsr();
      break;
  }
}
