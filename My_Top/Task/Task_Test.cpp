
#include "FreeRTOS.h"
#include "task.h"
#include "MC_Serial.hpp"
#include "Servo_Manager.hpp"


float jiao = 0;
void Task_Test(void *argument)
{
    printf("1-任务启动中\r\n");
    vTaskDelay(pdMS_TO_TICKS(1000));

    while (1)
    {
        // printf("laji:%d\r\n",M1.laji);
        // 腿 0 膝关节转到 +30°，300ms 完成
        g_servo_mgr.move_single(0, 1, jiao, 100);
        vTaskDelay(pdMS_TO_TICKS(300));

    }
}



