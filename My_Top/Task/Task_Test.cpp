
#include "FreeRTOS.h"
#include "task.h"
#include "MC_Serial.hpp"

void Task_Test(void *argument)
{
    printf("1-任务启动中\r\n");
    vTaskDelay(pdMS_TO_TICKS(1000));

    while (1)
    {
        // printf("laji:%d\r\n",M1.laji);
        vTaskDelay(pdMS_TO_TICKS(300));
    }
}


