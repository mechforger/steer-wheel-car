/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : app_freertos.c
 * Description        : Code for freertos applications
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "fdcan.h"
#include "stm32g4xx_hal_uart.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "INS_task.h"
#include "dbus_process.h"
#include "can_interface.h"
#include "gimbal_task.hpp"
#include "string.h"
#include "struct_typedef.h"
#include "usart.h"
#include <stdint.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
uint8_t testpayload[8]={0,1,2,3,4,5,6,7};
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern uint8_t dbus_buf[2][50];
extern float vx, vy, yaw, pitch, w;
float yaw_current = 0;
HAL_StatusTypeDef status;
static osEventFlagsId_t fdcan3_sync_flags = NULL;
static const uint32_t fdcan3_sync_flag = 0x01U;
static const uint16_t fdcan3_sync_id = 0x001U;
/* USER CODE END Variables */
/* Definitions for INSTask */
osThreadId_t INSTaskHandle;
const osThreadAttr_t INSTask_attributes = {
  .name = "INSTask",
  .priority = (osPriority_t) osPriorityRealtime,
  .stack_size = 1024 * 4
};
/* Definitions for Gimbal_Task */
osThreadId_t Gimbal_TaskHandle;
const osThreadAttr_t Gimbal_Task_attributes = {
  .name = "Gimbal_Task",
  .priority = (osPriority_t) osPriorityHigh,
  .stack_size = 512 * 4
};
/* Definitions for Remote_Task */
osThreadId_t Remote_TaskHandle;
const osThreadAttr_t Remote_Task_attributes = {
  .name = "Remote_Task",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 512 * 4
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void wait_for_fdcan3_sync(void);
static void fdcan3_sync_callback(const FDCAN_RxHeaderTypeDef *header, const uint8_t *payload);
static void ensure_fdcan3_sync_flags(void);
static void App_FreeRTOS_FDCAN3SyncInit(void);

/* USER CODE END FunctionPrototypes */

void Ins(void *argument);
void Gimbal(void *argument);
void Remote_control(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);
void vApplicationMallocFailedHook(void);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName) {
  /* Run time stack overflow checking is performed if
  configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
  called if a stack overflow is detected. */
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
void vApplicationMallocFailedHook(void) {
  /* vApplicationMallocFailedHook() will only be called if
  configUSE_MALLOC_FAILED_HOOK is set to 1 in FreeRTOSConfig.h. It is a hook
  function that will get called if a call to pvPortMalloc() fails.
  pvPortMalloc() is called internally by the kernel whenever a task, queue,
  timer or semaphore is created. It is also called by various parts of the
  demo application. If heap_1.c or heap_2.c are used, then the size of the
  heap available to pvPortMalloc() is defined by configTOTAL_HEAP_SIZE in
  FreeRTOSConfig.h, and the xPortGetFreeHeapSize() API function can be used
  to query the size of free heap space that remains (although it does not
  provide information on how the remaining heap might be fragmented). */
}
/* USER CODE END 5 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  App_FreeRTOS_FDCAN3SyncInit();

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of INSTask */
  INSTaskHandle = osThreadNew(Ins, NULL, &INSTask_attributes);

  /* creation of Gimbal_Task */
  Gimbal_TaskHandle = osThreadNew(Gimbal, NULL, &Gimbal_Task_attributes);

  /* creation of Remote_Task */
  Remote_TaskHandle = osThreadNew(Remote_control, NULL, &Remote_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN FDCanSync */
static void ensure_fdcan3_sync_flags(void)
{
  if (fdcan3_sync_flags == NULL) {
    fdcan3_sync_flags = osEventFlagsNew(NULL);
  }
}

static void App_FreeRTOS_FDCAN3SyncInit(void)
{
  ensure_fdcan3_sync_flags();
  CAN_Interface_RegisterRxCallback(&hfdcan3, fdcan3_sync_callback);
}

static void wait_for_fdcan3_sync(void)
{
  ensure_fdcan3_sync_flags();
  if (fdcan3_sync_flags == NULL) {
    return;
  }

  uint32_t result;
  do {
    result = osEventFlagsWait(fdcan3_sync_flags,
                              fdcan3_sync_flag,
                              osFlagsWaitAll | osFlagsNoClear,
                              osWaitForever);
  } while ((result & osFlagsError) != 0U);
}

static void fdcan3_sync_callback(const FDCAN_RxHeaderTypeDef *header, const uint8_t *payload)
{
  (void)payload;

  if ((header == NULL) || (fdcan3_sync_flags == NULL)) {
    return;
  }

  if ((header->IdType == FDCAN_STANDARD_ID) && ((header->Identifier & 0x7FFU) == fdcan3_sync_id)) {
    osEventFlagsSet(fdcan3_sync_flags, fdcan3_sync_flag);
  }
}
/* USER CODE END FDCanSync */

/* USER CODE BEGIN Header_Ins */
/**
 * @brief  Function implementing the INSTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_Ins */
void Ins(void *argument)
{
  /* USER CODE BEGIN Ins */
  INS_task_Init();
  uint32_t tick = osKernelGetTickCount(); // 获取当前 Tick
  const uint32_t period_tick = 1; // 1ms (假设 FreeRTOS Tick Rate = 1000Hz)
  /* Infinite loop */
  for (;;) {
    INS_task();
    tick += period_tick;
    osDelayUntil(tick);
  }
  /* USER CODE END Ins */
}

/* USER CODE BEGIN Header_Gimbal */
/**
 * @brief Function implementing the Gimbal_Task thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_Gimbal */
void Gimbal(void *argument)
{
  /* USER CODE BEGIN Gimbal */
  uint32_t tick = osKernelGetTickCount(); // 获取当前 Tick
  const uint32_t period_tick = 1; // 1ms (假设 FreeRTOS Tick Rate = 1000Hz)
  /* Infinite loop */
  for (;;) {
    // 云台控制任务,解算出yaw电机电流，并直接通过FDCAN1控制Pitch电机位置
    yaw_current = gimbal_task(pitch, yaw);
    uint8_t payload[2] = {0};
    int16_t yaw_current_int = (int16_t)yaw_current;
    memcpy(payload, &yaw_current_int, 2);
    wait_for_fdcan3_sync();
    status=CAN_Interface_SendStd(&hfdcan3, 0x2FF, payload, 2); // 0x2FF是Yaw电机的CAN ID
    tick += period_tick;
    osDelayUntil(tick);
  }
  /* USER CODE END Gimbal */
}

/* USER CODE BEGIN Header_Remote_control */
/**
 * @brief Function implementing the Remote_Task thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_Remote_control */
void Remote_control(void *argument)
{
  /* USER CODE BEGIN Remote_control */
 
  uint32_t index;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, dbus_buf[0], 50);
  /* Infinite loop */
  for (;;) {
    index =
        osThreadFlagsWait(0x01 | 0x02, osFlagsWaitAny, osWaitForever); // 等待标志位1或2
    if (index != 1) {
      // 检查具体的位
      int buffer_idx = -1;

      // 如果两个位都置位(3)，说明可能丢包了，建议处理最新的那个 buffer
      // 这里的逻辑取决于你的 buf_index 是怎么翻转的
      // 假设 2 (bit 1) 是较新的数据
      if (index & 0x02) {
          buffer_idx = 1;
      } else if (index & 0x01) {
          buffer_idx = 0;
      }

      if (buffer_idx >= 0) {
          RemoteDataProcess(dbus_buf[0]);
      }
      // 将vx,vy,w，yaw电机电流通过FDCAN3发送出去
      uint8_t payload[14] = {0};
      memcpy(payload, &vx, 4);
      memcpy(payload + 4, &vy, 4);
      memcpy(payload + 8, &w, 4);

      wait_for_fdcan3_sync();
      status=CAN_Interface_SendStd(&hfdcan3, 0x0000, payload, 12);
      osDelay(1);
    } else {


      // CAN_Interface_SendStd(&hfdcan3, 0x0001, testpayload, 8);
      osDelay(1);
      // 遥控器通信错误处理
    }
  }
  /* USER CODE END Remote_control */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void   HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
  if (huart->Instance == USART3 && Size ==18) {
    static uint8_t buf_index = 0;
    osThreadFlagsSet(Remote_TaskHandle, buf_index + 1);
    buf_index ^= 1;
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, dbus_buf[0], 50);

  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart){
  if (huart->Instance == USART3) {
    // 清除Overrun错误标志
    __HAL_UART_CLEAR_OREFLAG(huart);
    // 清除可能伴随的其他错误标志 (Noise, Framing, Parity) 以防止错误循环
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
    
    // 重新启动DMA接收
    HAL_UARTEx_ReceiveToIdle_DMA(huart, dbus_buf[0], 50);

  }
}

/* USER CODE END Application */

