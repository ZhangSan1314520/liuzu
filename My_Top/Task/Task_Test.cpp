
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

uint16_t laji;
void Task_Test(void *argument)
{
    // printf("1-任务启动中\r\n");
    vTaskDelay(pdMS_TO_TICKS(100));

    while (1)
    {

        // g_servo_mgr.read_all_positions(states);//读取全部 18 个舵机位置到 states
        // for (uint16_t i = 0; i < 18; i++)
        // {
        //     rtt_printf("s[%d]:%.2f  ",i,states[i].angle_deg);
        // }
        // rtt_printf("\r\n");
        
        //腿8 15 16 17 不正常????
        for (uint8_t leg = 0; leg < 6; ++leg)
        {   
            for (uint8_t joint = 0; joint < 3; ++joint)
            {
                const unsigned idx = leg * 3 + joint;
                float angle = 0.0f;

                if (g_servo_mgr.read_single_pos(leg, joint, angle))
                    rtt_printf("s[%u]:%.2f  ", idx, angle);
                else
                    rtt_printf("s[%u]:ERR  ", idx);
            }
            rtt_printf("\r\n");
        }

        vTaskDelay(pdMS_TO_TICKS(500));

    }
}


