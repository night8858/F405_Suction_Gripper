#include "main.h"

#include "freertos.h"
#include "cmsis_os.h"

#include "pneumatic_control.h"



void pneumatic_control_task(void const * argument)
{

pump_M3508_init();

for(;;)
  {
    pump_speed_set(2000.0f);
    osDelay(4);
  }
}