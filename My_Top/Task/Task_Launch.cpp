
/* FreeRTOS includes */
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include "queue.h"


/* Task Handle */
TaskHandle_t SystemInitHandle;
TaskHandle_t TestHandle;
TaskHandle_t Task_VofaRxHandle;
TaskHandle_t  DroneCANHandle;
TaskHandle_t MotorPubHandle;
TaskHandle_t CLIHandle;
TaskHandle_t VofaTxHandle;


/* Task Function */
extern void Task_SystemInit(void *argument);
extern void Task_Test(void *argument);

void MC_TaskStart(void)
{

    /* Task 创建 */
    xTaskCreate(Task_SystemInit, "SystemInit", 256, NULL, osPriorityHigh, &SystemInitHandle); //系统初始化任务
    xTaskCreate(Task_Test, "Test", 256, NULL, osPriorityLow, &TestHandle); //测试任务 
}

extern "C" void MC_ScheduleStart(void)
{
    MC_TaskStart();//开始任务
}


