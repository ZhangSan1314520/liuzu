
/* FreeRTOS includes */
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include "queue.h"


/* Task Handle */
TaskHandle_t SystemInitHandle;
TaskHandle_t TestHandle;
TaskHandle_t Task_Root_ControlHandle;


/* Task Function */
extern void Task_SystemInit(void *argument);
extern void Task_Test(void *argument);
extern void Task_Root_Control(void *argument);
extern void Task_MPU9250_Test(void *argument);
void MC_TaskStart(void)
{
    /* Task 创建 */
    xTaskCreate(Task_SystemInit, "SystemInit", 512, NULL, osPriorityHigh, &SystemInitHandle); //系统初始化任务
    xTaskCreate(Task_Test, "Test", 512, NULL, osPriorityLow, &TestHandle);
    // xTaskCreate(Task_Root_Control, "Root_Control", 1024, NULL, osPriorityLow, &Task_Root_ControlHandle);
    // xTaskCreate(Task_MPU9250_Test, "MPU9250_Test", 1024, NULL, osPriorityLow, NULL);
    
}

extern "C" void MC_ScheduleStart(void)
{
    MC_TaskStart();//开始任务
}

