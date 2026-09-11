
#include "FreeRTOS.h"
#include "task.h"
#include "MC_Serial.hpp"
#include "Servo_Manager.hpp"
#include "../DebugRTT/rtt_log.hpp"

int16_t jiao = -40;
float angle = 0.0f;
float angles_deg[3] = {0.0f, 0.0f, 0.0f};
LX224_ServoState states[18] = {};
uint8_t txFrame[10] = {
    0x55, 0x55,
    0x02,
    0x07,
    0x01,
    0x2A, 0x00,
    0xF4, 0x01,
    0xD6
};

HAL_StatusTypeDef laji = HAL_BUSY;
void Task_Test(void *argument)
{
    // printf("1-任务启动中\r\n");
    vTaskDelay(pdMS_TO_TICKS(1000));

    TickType_t last_rtt_tick = xTaskGetTickCount();
    rtt_printf("RTT 已启动\r\n"); // 日志显示在 VS Code 底部 RTT 终端

    while (1)
    {
        // printf("laji:%d\r\n",M1.laji);
        // 腿 0 膝关节转到 +30°，300ms 完成
        g_servo_mgr.read_all_positions(states);//读取全部 18 个舵机位置到 states
        const TickType_t now_tick = xTaskGetTickCount();
        if ((now_tick - last_rtt_tick) >= pdMS_TO_TICKS(1000)) {
            last_rtt_tick = now_tick;
            rtt_printf("RTT 正常，系统节拍=%lu\r\n", static_cast<unsigned long>(now_tick)); // 每秒确认输出通道
        }
        vTaskDelay(pdMS_TO_TICKS(100));

        // jiao = (jiao+10)%180; //0 10 20 30 40 
        // printf("1-任务启动中\r\n");
    }
}


