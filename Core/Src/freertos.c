/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided as-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app.h"
#include "bd2_tx.h"
#include "uart_line.h"
#include "uart_transport.h"
#include "input.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* app_mode_t 已移至 App/Inc/app.h */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define APP_BT_QUEUE_DEPTH             4U
#define APP_MODULE_QUEUE_DEPTH         6U
#define APP_CONTROL_TASK_DELAY_MS      20U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
/* 应用全局状态已移至 App/Src/app.c */
/* USER CODE END Variables */

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Definitions for btTask */
osThreadId_t btTaskHandle;
const osThreadAttr_t btTask_attributes = {
  .name = "btTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Definitions for moduleTask */
osThreadId_t moduleTaskHandle;
const osThreadAttr_t moduleTask_attributes = {
  .name = "moduleTask",
  .stack_size = 768 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Definitions for btQueue */
osMessageQueueId_t btQueueHandle;
const osMessageQueueAttr_t btQueue_attributes = {
  .name = "btQueue"
};

/* Definitions for moduleQueue */
osMessageQueueId_t moduleQueueHandle;
const osMessageQueueAttr_t moduleQueue_attributes = {
  .name = "moduleQueue"
};

/* Definitions for rdModeSemaphore */
osSemaphoreId_t rdModeSemaphoreHandle;
const osSemaphoreAttr_t rdModeSemaphore_attributes = {
  .name = "rdModeSemaphore"
};

/* Definitions for rnModeSemaphore */
osSemaphoreId_t rnModeSemaphoreHandle;
const osSemaphoreAttr_t rnModeSemaphore_attributes = {
  .name = "rnModeSemaphore"
};

/* Definitions for safeSemaphore */
osSemaphoreId_t safeSemaphoreHandle;
const osSemaphoreAttr_t safeSemaphore_attributes = {
  .name = "safeSemaphore"
};

/* Definitions for sosSemaphore */
osSemaphoreId_t sosSemaphoreHandle;
const osSemaphoreAttr_t sosSemaphore_attributes = {
  .name = "sosSemaphore"
};

/* Definitions for btTxMutex */
osMutexId_t btTxMutexHandle;
const osMutexAttr_t btTxMutex_attributes = {
  .name = "btTxMutex"
};

/* Definitions for rdTxMutex */
osMutexId_t rdTxMutexHandle;
const osMutexAttr_t rdTxMutex_attributes = {
  .name = "rdTxMutex"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void StartBtTask(void *argument);
void StartModuleTask(void *argument);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void);

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void)
{
  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Create the mutex(es) */
  btTxMutexHandle = osMutexNew(&btTxMutex_attributes);
  rdTxMutexHandle = osMutexNew(&rdTxMutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  rdModeSemaphoreHandle = osSemaphoreNew(1U, 0U, &rdModeSemaphore_attributes);
  rnModeSemaphoreHandle = osSemaphoreNew(1U, 0U, &rnModeSemaphore_attributes);
  safeSemaphoreHandle = osSemaphoreNew(1U, 0U, &safeSemaphore_attributes);
  sosSemaphoreHandle = osSemaphoreNew(1U, 0U, &sosSemaphore_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  btQueueHandle = osMessageQueueNew(APP_BT_QUEUE_DEPTH, sizeof(app_line_msg_t), &btQueue_attributes);
  moduleQueueHandle = osMessageQueueNew(APP_MODULE_QUEUE_DEPTH, sizeof(app_line_msg_t), &moduleQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);
  btTaskHandle = osThreadNew(StartBtTask, NULL, &btTask_attributes);
  moduleTaskHandle = osThreadNew(StartModuleTask, NULL, &moduleTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* USER CODE END RTOS_EVENTS */
}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  (void)argument;
  App_StartRuntime();

  for (;;)
  {
    UartTransport_PollRdDma();
    App_ExpireBd2Tx();

    if ((rdModeSemaphoreHandle != NULL) && (osSemaphoreAcquire(rdModeSemaphoreHandle, 0U) == osOK))
    {
      App_SwitchMode(APP_MODE_RD);
    }

    if ((rnModeSemaphoreHandle != NULL) && (osSemaphoreAcquire(rnModeSemaphoreHandle, 0U) == osOK))
    {
      App_SwitchMode(APP_MODE_RN);
    }

    if ((sosSemaphoreHandle != NULL) && (osSemaphoreAcquire(sosSemaphoreHandle, 0U) == osOK))
    {
      App_HandleSosAction();
    }

    if ((safeSemaphoreHandle != NULL) && (osSemaphoreAcquire(safeSemaphoreHandle, 0U) == osOK))
    {
      App_HandleSafeAction();
    }

    App_PollLoopSend();

    osDelay(APP_CONTROL_TASK_DELAY_MS);
  }
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void StartBtTask(void *argument)
{
  app_line_msg_t message;

  (void)argument;

  for (;;)
  {
    if ((btQueueHandle != NULL) && (osMessageQueueGet(btQueueHandle, &message, NULL, osWaitForever) == osOK))
    {
      App_HandleBtMessage(&message);
    }
  }
}

void StartModuleTask(void *argument)
{
  app_line_msg_t message;

  (void)argument;

  for (;;)
  {
    if ((moduleQueueHandle != NULL) && (osMessageQueueGet(moduleQueueHandle, &message, NULL, osWaitForever) == osOK))
    {
      App_ProcessModuleMessage(&message);
    }
  }
}

/* USER CODE END Application */

