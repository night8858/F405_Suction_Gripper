#include "main.h"

#include "freertos.h"
#include "cmsis_os.h"


void heartLED_task(void const * argument)
{


    /* USER CODE BEGIN heartLED_task */
    /* Infinite loop */
    for(;;)
    {
        HAL_GPIO_TogglePin(GPIOB ,  LED0_Pin);
        osDelay(100);
        HAL_GPIO_TogglePin(GPIOB ,  LED1_Pin);
        osDelay(200);
        HAL_GPIO_TogglePin(GPIOB ,  LED2_Pin);
        osDelay(500);
    }
    /* USER CODE END heartLED_task */
}