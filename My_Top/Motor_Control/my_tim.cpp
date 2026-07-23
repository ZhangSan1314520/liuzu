#include "my_tim.hpp"

void My_Tim_Callback(TIM_HandleTypeDef* htim)
{
    static uint16_t count = 0;
    static uint32_t start_time, end_time = 0;//求计算时间
    if ((htim->Instance->CR1 & 0x10) != 0x00U) return; //不是向上计数时，不执行
    count = (count % 16000) + 1;


}




/*
void laji()
{
    static uint32_t last_time = 0;
    uint32_t now_time = 0;
    now_time =  HAL_System::get_tick_us();
    if (last_time != 0) {
         M1.laji = (int32_t)(now_time - last_time);  // 单次中断间隔，单位us
    }
    last_time = now_time;
}
*/


void My_Tim_Init(TIM_HandleTypeDef* htim)
{
    htim->PeriodElapsedCallback = My_Tim_Callback;  // 设置定时器周期结束回调函数
    HAL_TIM_Base_Start_IT(htim); //启动定时器周期中断和启动定时器计数
}




