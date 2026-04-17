#include "main.h"

#include "freertos.h"
#include "cmsis_os.h"

#include "Planar_Robot_Arm.h"
#include "arm_control.h"
#include "stm32f4xx_hal_gpio.h"

void arm_control_task(void *argument)
{
    planar_robot_arm_all_init();
    /* USER CODE BEGIN arm_control_task */
    /* Infinite loop */ 
    for (;;)
    {
        // Add arm control logic here
        planar_arm_control_loop();
        osDelay(2);
    }
    /* USER CODE END arm_control_task */
}
