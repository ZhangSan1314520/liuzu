
#include "FreeRTOS.h"
#include "task.h"
#include "MC_Serial.hpp"
#include "Servo_Manager.hpp"

int16_t jiao = -40;
float angle = 0.0f;
float angles_deg[3] = {0.0f, 0.0f, 0.0f};
LX224_ServoState states[18] = {NULL};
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
    HAL_GPIO_WritePin(L1_TXEN_GPIO_Port,L1_TXEN_Pin,GPIO_PIN_SET);
    HAL_GPIO_WritePin(L1_RXEN_GPIO_Port,L1_RXEN_Pin,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(L2_TXEN_GPIO_Port,L2_TXEN_Pin,GPIO_PIN_SET);
    HAL_GPIO_WritePin(L2_RXEN_GPIO_Port,L2_RXEN_Pin,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(L3_TXEN_GPIO_Port,L3_TXEN_Pin,GPIO_PIN_SET);
    HAL_GPIO_WritePin(L3_RXEN_GPIO_Port,L3_RXEN_Pin,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(L4_TXEN_GPIO_Port,L4_TXEN_Pin,GPIO_PIN_SET);
    HAL_GPIO_WritePin(L4_RXEN_GPIO_Port,L4_RXEN_Pin,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(L5_TXEN_GPIO_Port,L5_TXEN_Pin,GPIO_PIN_SET);
    HAL_GPIO_WritePin(L5_RXEN_GPIO_Port,L5_RXEN_Pin,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(L6_TXEN_GPIO_Port,L6_TXEN_Pin,GPIO_PIN_SET);
    HAL_GPIO_WritePin(L6_RXEN_GPIO_Port,L6_RXEN_Pin,GPIO_PIN_RESET);

    while (1)
    {
        // printf("laji:%d\r\n",M1.laji);
        // 腿 0 膝关节转到 +30°，300ms 完成
        g_servo_mgr.move_single(0, 1, jiao, 100);//控制舵机转到指定角度
        vTaskDelay(pdMS_TO_TICKS(100));
        g_servo_mgr.set_single_load(0, 1, false);//力矩控制
        vTaskDelay(pdMS_TO_TICKS(100));
        g_servo_mgr.read_single_pos(0, 1, angle);//读取舵机角度
        vTaskDelay(pdMS_TO_TICKS(100));
        g_servo_mgr.set_single_led(0, 1, true);//LED控制
        vTaskDelay(pdMS_TO_TICKS(100));
        g_servo_mgr.set_single_led(0, 1, false);
        vTaskDelay(pdMS_TO_TICKS(100));
        g_servo_mgr.read_leg_pos(0, angles_deg);//读取一条腿 3 个舵机的位置
        vTaskDelay(pdMS_TO_TICKS(100));
        g_servo_mgr.read_all_positions(states);//读取全部 18 个舵机位置到 states
        vTaskDelay(pdMS_TO_TICKS(100));

        // jiao = (jiao+10)%180; //0 10 20 30 40 
        // printf("1-任务启动中\r\n");
    }
}



