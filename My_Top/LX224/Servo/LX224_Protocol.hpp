#pragma once                                                  // 防止重复包含头文件

#include <stdint.h>                                           // 标准整数类型

namespace lx224 {                                             // 协议相关命名空间

enum Cmd : uint8_t {                                          // 指令码枚举
    MOVE_TIME_WRITE      = 1,                                // 位置控制写
    MOVE_TIME_READ       = 2,                                // 位置控制读
    MOVE_TIME_WAIT_WRITE = 7,                                // 预置位置写
    MOVE_TIME_WAIT_READ  = 8,                                // 预置位置读
    MOVE_START           = 11,                               // 启动预置运动
    MOVE_STOP            = 12,                               // 立即停止
    ID_WRITE             = 13,                               // 写 ID 掉电保存
    ID_READ              = 14,                               // 读 ID
    ANGLE_OFFSET_ADJUST  = 17,                               // 调整角度偏差
    ANGLE_OFFSET_WRITE   = 18,                               // 保存角度偏差
    ANGLE_OFFSET_READ    = 19,                               // 读角度偏差
    ANGLE_LIMIT_WRITE    = 20,                               // 写角度限制
    ANGLE_LIMIT_READ     = 21,                               // 读角度限制
    VIN_LIMIT_WRITE      = 22,                               // 写电压限制
    VIN_LIMIT_READ       = 23,                               // 读电压限制
    TEMP_MAX_LIMIT_WRITE = 24,                               // 写温度上限
    TEMP_MAX_LIMIT_READ  = 25,                               // 读温度上限
    TEMP_READ            = 26,                               // 读温度
    VIN_READ             = 27,                               // 读电压
    POS_READ             = 28,                               // 读位置
    MOTOR_MODE_WRITE     = 29,                               // 写电机模式
    MOTOR_MODE_READ      = 30,                               // 读电机模式
    LOAD_UNLOAD_WRITE    = 31,                               // 写力矩开关
    LOAD_UNLOAD_READ     = 32,                               // 读力矩开关
    LED_CTRL_WRITE       = 33,                               // 写 LED 控制
    LED_CTRL_READ        = 34,                               // 读 LED 控制
    LED_ERROR_WRITE      = 35,                               // 写 LED 故障指示
    LED_ERROR_READ       = 36,                               // 读 LED 故障指示
    DIS_READ             = 48,                               // 读转动距离
};

constexpr uint8_t  BROADCAST_ID = 0xFE;                       // 广播 ID
constexpr uint16_t POS_MAX      = 1000;                     // 位置最大值
constexpr uint16_t TIME_MAX     = 30000;                    // 时间最大值 ms

inline uint8_t checksum(const uint8_t* data, uint8_t len) {  // 计算校验和 data 不含帧头
    uint16_t sum = 0;                                         // 累加器
    for (uint8_t i = 0; i < len; i++) sum += data[i];        // 累加 ID+Len+Cmd+Prm
    return static_cast<uint8_t>(~sum);                       // 取反保留低 8 位
}

} // namespace lx224                                         // 命名空间结束
