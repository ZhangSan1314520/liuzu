#include "FreeRTOS.h"
#include "task.h"
#include "bsp.hpp"
#include "mpu9250.hpp"
#include "mahony_filter.hpp"
#include "../DebugRTT/rtt_log.hpp"

// 在 Task_Launch.cpp 声明并创建任务即可运行；本文件不会自动启动。
// 
// 
// I2C 已由 main 初始化；不要让其他任务同时访问同一条 I2C 总线。
void Task_MPU9250_Test(void *argument)
{
    (void)argument;
    imu::Mpu9250 sensor(MPU9250_hi2c, 0x68); // AD0 接高电平时改为 0x69
    imu::MahonyFilter filter;
    imu::ImuSample sample = {};

    if (!sensor.init()) {
        rtt_printf("MPU9250 初始化失败，请检查接线和地址\r\n");
        vTaskDelete(NULL);
        return;
    }

    rtt_printf("MPU9250 测试启动，磁力计可用=%d（1是，0否）\r\n", sensor.magnetometerAvailable());
    rtt_printf("未进行用户校准，角度可能存在偏差或漂移\r\n");
    TickType_t last_tick = xTaskGetTickCount();
    TickType_t print_tick = last_tick;

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(10)); // 每轮等待 10ms，实际周期还包含读取耗时

        if (!sensor.read(sample)) {
            rtt_printf("MPU9250 读取失败\r\n");
            vTaskDelay(pdMS_TO_TICKS(500)); // 故障时降低重试和打印频率
            last_tick = xTaskGetTickCount(); // 丢失的样本不参与积分
            continue;
        }

        TickType_t now = xTaskGetTickCount();
        float dt = (now - last_tick) * 1.0f / configTICK_RATE_HZ; // 两次读取间隔，单位秒
        last_tick = now;
        bool fusion_ok = filter.update(sample.physical, dt);

        if (now - print_tick < pdMS_TO_TICKS(500)) continue;
        print_tick = now; // 持续采样融合，只降低打印频率

        // 原始值是寄存器计数；磁场可能沿用上一次样本，需同时看有效和更新标志。
        rtt_printf("\r\n原始加速度 XYZ: %d %d %d\r\n", sample.raw.accel_x, sample.raw.accel_y, sample.raw.accel_z);
        rtt_printf("原始陀螺仪 XYZ: %d %d %d\r\n", sample.raw.gyro_x, sample.raw.gyro_y, sample.raw.gyro_z);
        rtt_printf("原始磁场 XYZ: %d %d %d\r\n", sample.raw.mag_x, sample.raw.mag_y, sample.raw.mag_z);
        rtt_printf("温度: 原始=%d，芯片=%.2f C\r\n", sample.raw.temperature, sample.physical.temperature_c);

        // 换算后的数据已统一坐标；加速度包含重力，温度不是环境温度。
        rtt_printf("加速度(m/s^2): %.3f %.3f %.3f\r\n", sample.physical.acceleration_mps2.x, sample.physical.acceleration_mps2.y, sample.physical.acceleration_mps2.z);
        rtt_printf("角速度(rad/s): %.3f %.3f %.3f\r\n", sample.physical.angular_velocity_rads.x, sample.physical.angular_velocity_rads.y, sample.physical.angular_velocity_rads.z);
        rtt_printf("磁场(uT): %.2f %.2f %.2f\r\n", sample.physical.magnetic_field_ut.x, sample.physical.magnetic_field_ut.y, sample.physical.magnetic_field_ut.z);
        rtt_printf("磁场有效=%d，本次更新=%d（1是，0否）\r\n", sample.physical.magnetic_valid, sample.physical.magnetic_updated);

        if (!fusion_ok) {
            rtt_printf("本次融合失败，不输出旧角度；请检查采样间隔\r\n");
            continue;
        }

        imu::EulerAngles euler = filter.eulerAngles();
        imu::Quaternion quaternion = filter.quaternion();
        imu::FusionStatus status = filter.status();
        const char *mode = "仅陀螺仪";
        if (status.mode == imu::FusionMode::SixAxis) mode = "六轴";
        if (status.mode == imu::FusionMode::NineAxis) mode = "九轴";

        rtt_printf("欧拉角(度): 横滚=%.2f，俯仰=%.2f，航向=%.2f\r\n", euler.roll_deg, euler.pitch_deg, euler.yaw_deg);
        rtt_printf("四元数 WXYZ: %.4f %.4f %.4f %.4f\r\n", quaternion.w, quaternion.x, quaternion.y, quaternion.z);
        rtt_printf("融合模式=%s，加速度有效=%d，磁场通过检查=%d\r\n", mode, status.acceleration_valid, status.magnetic_field_valid);
        rtt_printf("磁场连续检查通过=%d，本次参与融合=%d\r\n", status.magnetic_field_accepted, status.magnetic_used_this_update);
        // 没有新磁场样本时，融合状态中的磁场强度为 0，不代表实际磁场为 0。
        rtt_printf("加速度模长=%.3f g，新磁场模长=%.2f uT\r\n", status.acceleration_norm_g, status.magnetic_norm_ut);
    }
}
