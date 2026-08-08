
#include "FreeRTOS.h"
#include "task.h"
#include "MC_Serial.hpp"
#include "Servo_Manager.hpp"


float jiao = 10;
static uint8_t txFrame[10] = {
    0x55, 0x55,
    0x02,
    0x07,
    0x01,
    0x2A, 0x00,
    0xF4, 0x01,
    0xD6
};
uint8_t test[]="123456789";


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
        // g_servo_mgr.move_single(0, 1, jiao, 100);
        // HAL_UART_Transmit_DMA(&huart1,(uint8_t*)"hellow\r\n", 10);
        HAL_UART_Transmit_DMA(&huart1,(uint8_t*)test,10);
        
        vTaskDelay(pdMS_TO_TICKS(300));
        // printf("1-任务启动中\r\n");
    }
}



