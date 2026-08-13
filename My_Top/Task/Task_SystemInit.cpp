
#include "FreeRTOS.h"
#include "task.h"
#include "ex_math.hpp"
#include "HAL_System.hpp"
#include "MC_Serial.hpp"
#include "Servo_Manager.hpp"     
#include "my_tim.hpp"

void Task_SystemInit(void *argument)
{
    HAL_System::init(); //初始化计时器 
    MC_Serial::init(); //初始化串口
    // My_Tim_Init(closed_loop_htim); //初始化定时器绑定中断
    if (!g_servo_mgr.init()) //初始化18舵机
    {
        printf("LX224 init failed\r\n");
    }
    // g_servo_mgr.set_all_load(true);    // 上力矩
    // g_servo_mgr.set_all_load(false);   // 卸力矩


    printf("Sys_init栈剩余:%d\r\n", uxTaskGetStackHighWaterMark(NULL));
    vTaskDelete(NULL); //删除任务
}


