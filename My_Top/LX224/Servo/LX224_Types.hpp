#pragma once                                                  // 防止重复包含头文件

#include <stdint.h>                                           // 标准整数类型
#include "usart.h"                                            // HAL UART 头文件
#include "gpio.h"                                             // HAL GPIO 头文件

struct LX224_ServoState {                                     // 单个舵机状态结构体
    uint8_t  id;                                              // 舵机 ID 号
    uint16_t current_pos;                                     // 当前角度 0~1000
    float    angle_deg;                                       // 应用层角度 -120.0f ~ +120.0f
    uint16_t target_pos;                                      // 目标角度
    int16_t  motor_speed;                                     // 电机模式速度
    uint16_t vin;                                             // 输入电压 mV
    int8_t   temp;                                            // 温度 °C
    uint8_t  mode;                                            // 0=位置模式 1=电机模式
    uint8_t  load_state;                                      // 0=卸载 1=加载
    uint8_t  led_state;                                       // 0=亮 1=灭
    uint8_t  error_mask;                                      // 故障掩码
    int32_t  distance;                                        // 转动距离 脉冲数
};

struct LX224_AngleLimit {                                     // 单个舵机角度限制结构体
    uint8_t  id;                                              // 舵机 ID 号
    uint16_t min_pos;                                         // 最小角度协议值 0~1000
    uint16_t max_pos;                                         // 最大角度协议值 0~1000
    float    min_angle_deg;                                   // 最小应用层角度 -120.0f ~ +120.0f
    float    max_angle_deg;                                   // 最大应用层角度 -120.0f ~ +120.0f
};


struct LX224_BusCfg {                                         // 总线配置结构体
    UART_HandleTypeDef* huart;                                // UART 句柄
    GPIO_TypeDef*       txe_port;                             // TX 使能端口
    uint16_t            txe_pin;                              // TX 使能引脚
    GPIO_TypeDef*       rxe_port;                             // RX 使能端口
    uint16_t            rxe_pin;                              // RX 使能引脚
    uint32_t            tx_timeout_ms;                        // 发送超时 ms
    uint32_t            rx_timeout_ms;                        // 接收超时 ms
    uint32_t            dir_switch_delay_us;                  // 方向切换延时 us
};


