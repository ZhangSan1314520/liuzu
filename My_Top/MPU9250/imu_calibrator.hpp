// MPU9250 简易校准工具。
// 这里放阻塞式的现场校准函数，适合启动阶段或调试命令调用。
// 头文件只声明接口；采样和计算过程在 imu_calibrator.cpp。
#pragma once

#include <stdint.h>

#include "mpu9250.hpp"

namespace imu
{

// 简单阻塞式校准工具。
// 实际产品建议把结果保存到 Flash，下次上电直接 setCalibration() 恢复。
class ImuCalibrator
{
public:
    // 静止校准陀螺仪零偏；采样期间必须保持模块不动。
    static bool calibrateGyroscope(
        Mpu9250 &sensor,
        uint16_t sample_count,
        uint32_t sample_interval_ms = 5U);

    // 水平静止校准加速度零偏；默认假设机体 Z 轴朝上，测得 Z 轴应接近 +1g。
    static bool calibrateAccelerometerLevel(
        Mpu9250 &sensor,              // 已初始化的 MPU9250 对象。
        uint16_t sample_count,        // 采样数量，越大越稳但耗时越长。
        uint32_t sample_interval_ms = 5U); // 每次采样间隔，单位 ms。

    // 旋转设备采集磁力计 min/max，得到硬铁偏置和对角软铁比例修正。
    // 这是轻量校准，不等价于完整椭球拟合，但嵌入式现场使用足够直接。
    static bool calibrateMagnetometer(
        Mpu9250 &sensor,              // 已初始化且磁力计可用的 MPU9250 对象。
        uint16_t sample_count,        // 采样数量，需要覆盖尽量多的空间姿态。
        uint32_t sample_interval_ms = 10U); // 每次采样间隔，单位 ms。
};

} // imu 命名空间
