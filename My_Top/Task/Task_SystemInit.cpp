
#include "FreeRTOS.h"
#include "task.h"
#include "ex_math.hpp"
#include "HAL_System.hpp"
#include "MC_Serial.hpp"

#include "my_tim.hpp"

void Task_SystemInit(void *argument)
{
    HAL_System::init(); //初始化计时器 
    MC_Serial::init(); //初始化串口
    My_Tim_Init(closed_loop_htim); //初始化定时器绑定中断

    printf("Sys_init栈剩余:%d\r\n", uxTaskGetStackHighWaterMark(NULL));
    vTaskDelete(NULL); //删除任务
}








