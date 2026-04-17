/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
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
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId Arm_contorl_TASHandle;
osThreadId led_heartTaskHandle;
osThreadId deBUG_TaskHandle;
osThreadId pneumatic_TaskHandle;
osThreadId update_TaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void Arm_contorl_task(void const * argument);
void heartLED_task(void const * argument);
void debug_task(void const * argument);
void pneumatic_control_task(void const * argument);
void state_update_task(void const * argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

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
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of Arm_contorl_TAS */
  osThreadDef(Arm_contorl_TAS, Arm_contorl_task, osPriorityNormal, 0, 1024);
  Arm_contorl_TASHandle = osThreadCreate(osThread(Arm_contorl_TAS), NULL);

  /* definition and creation of led_heartTask */
  osThreadDef(led_heartTask, heartLED_task, osPriorityAboveNormal, 0, 256);
  led_heartTaskHandle = osThreadCreate(osThread(led_heartTask), NULL);

  /* definition and creation of deBUG_Task */
  osThreadDef(deBUG_Task, debug_task, osPriorityAboveNormal, 0, 256);
  deBUG_TaskHandle = osThreadCreate(osThread(deBUG_Task), NULL);

  /* definition and creation of pneumatic_Task */
  osThreadDef(pneumatic_Task, pneumatic_control_task, osPriorityAboveNormal, 0, 512);
  pneumatic_TaskHandle = osThreadCreate(osThread(pneumatic_Task), NULL);

  /* definition and creation of update_Task */
  osThreadDef(update_Task, state_update_task, osPriorityAboveNormal, 0, 256);
  update_TaskHandle = osThreadCreate(osThread(update_Task), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_Arm_contorl_task */
/**
* @brief Function implementing the Arm_contorl_TAS thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Arm_contorl_task */
__weak void Arm_contorl_task(void const * argument)
{
  /* USER CODE BEGIN Arm_contorl_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Arm_contorl_task */
}

/* USER CODE BEGIN Header_heartLED_task */
/**
* @brief Function implementing the led_heartTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_heartLED_task */
__weak void heartLED_task(void const * argument)
{
  /* USER CODE BEGIN heartLED_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END heartLED_task */
}

/* USER CODE BEGIN Header_debug_task */
/**
* @brief Function implementing the deBUG_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_debug_task */
__weak void debug_task(void const * argument)
{
  /* USER CODE BEGIN debug_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END debug_task */
}

/* USER CODE BEGIN Header_pneumatic_control_task */
/**
* @brief Function implementing the pneumatic_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_pneumatic_control_task */
__weak void pneumatic_control_task(void const * argument)
{
  /* USER CODE BEGIN pneumatic_control_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END pneumatic_control_task */
}

/* USER CODE BEGIN Header_state_update_task */
/**
* @brief Function implementing the update_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_state_update_task */
__weak void state_update_task(void const * argument)
{
  /* USER CODE BEGIN state_update_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END state_update_task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
