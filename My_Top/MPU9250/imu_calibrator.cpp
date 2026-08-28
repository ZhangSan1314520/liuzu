#include "imu_calibrator.hpp"

#include <math.h>

// 本文件实现简单阻塞式校准流程。
// 它不负责保存参数，只把计算出的校准值写回 Mpu9250 对象；保存到 Flash 由上层完成。
namespace
{

// 校准用常量。
constexpr float kGravityMps2 = 9.80665F;
constexpr float kMinimumAccelScale = 0.000001F; // 比例必须是有限正数，避免校准结果除零或反向。
constexpr float kMinimumMagneticRadiusUt = 1.0F; // 某轴半径太小基本说明没有转够，不接受这次校准。
constexpr uint16_t kMinimumMagneticSamples = 30U; // 至少需要这么多有效新磁场样本，防止空跑也写入参数。

// 清空软铁补偿时使用单位矩阵，表示磁场向量不做旋转/缩放。
void setIdentityMatrix(float matrix[3][3])
{
    for (uint8_t row = 0U; row < 3U; ++row)
    {
        for (uint8_t column = 0U; column < 3U; ++column)
        {
            matrix[row][column] = (row == column) ? 1.0F : 0.0F;
        }
    }
}

} // 匿名命名空间

namespace imu
{

// 静止时测得的平均角速度就是陀螺仪零偏。
bool ImuCalibrator::calibrateGyroscope(
    Mpu9250 &sensor,
    uint16_t sample_count,
    uint32_t sample_interval_ms)
{
    if (sample_count == 0U)
    {
        return false;
    }

    const ImuCalibration original = sensor.calibration();
    ImuCalibration measurement_calibration = original;
    // 清掉旧零偏，确保采样值没有重复扣除补偿。
    measurement_calibration.gyro_bias_rads = {};
    sensor.setCalibration(measurement_calibration);

    Vector3f sum = {};
    for (uint16_t index = 0U; index < sample_count; ++index)
    {
        ImuSample sample = {};
        if (!sensor.read(sample))
        {
            sensor.setCalibration(original);
            return false;
        }

        const Vector3f &gyro = sample.physical.angular_velocity_rads;
        sum.x += gyro.x;
        sum.y += gyro.y;
        sum.z += gyro.z;

        if (sample_interval_ms > 0U)
        {
            HAL_Delay(sample_interval_ms);
        }
    }

    const float reciprocal_count = 1.0F / static_cast<float>(sample_count);
    ImuCalibration result = original;
    result.gyro_bias_rads.x = sum.x * reciprocal_count;
    result.gyro_bias_rads.y = sum.y * reciprocal_count;
    result.gyro_bias_rads.z = sum.z * reciprocal_count;
    sensor.setCalibration(result);
    return true;
}

// 水平校准只适合静止水平放置；如果机体倾斜，计算出来的零偏也会跟着错。
bool ImuCalibrator::calibrateAccelerometerLevel(
    Mpu9250 &sensor,
    uint16_t sample_count,
    uint32_t sample_interval_ms)
{
    if (sample_count == 0U)
    {
        return false;
    }

    const ImuCalibration original = sensor.calibration();
    // 水平校准会保留原比例，所以三个比例必须是可计算的有限正数。
    if (!isfinite(original.accel_scale.x) ||
        !isfinite(original.accel_scale.y) ||
        !isfinite(original.accel_scale.z) ||
        (original.accel_scale.x <= kMinimumAccelScale) ||
        (original.accel_scale.y <= kMinimumAccelScale) ||
        (original.accel_scale.z <= kMinimumAccelScale))
    {
        return false;
    }

    ImuCalibration measurement_calibration = original;
    // 校准加速度前先临时去掉旧补偿，确保采样是真实测量值。
    measurement_calibration.accel_bias_mps2 = {};
    measurement_calibration.accel_scale = {1.0F, 1.0F, 1.0F};
    sensor.setCalibration(measurement_calibration);

    // 对多次样本求平均，降低白噪声对零偏估计的影响。
    Vector3f sum = {};
    for (uint16_t index = 0U; index < sample_count; ++index)
    {
        ImuSample sample = {};
        // 采样期间任何一次主 IMU 读取失败，都恢复旧参数并退出。
        if (!sensor.read(sample))
        {
            sensor.setCalibration(original);
            return false;
        }

        const Vector3f &acceleration = sample.physical.acceleration_mps2;
        sum.x += acceleration.x;
        sum.y += acceleration.y;
        sum.z += acceleration.z;

        // 这里用 HAL_Delay，所以该校准函数适合启动/调试，不适合实时控制循环里调用。
        if (sample_interval_ms > 0U)
        {
            HAL_Delay(sample_interval_ms);
        }
    }

    const float reciprocal_count = 1.0F / static_cast<float>(sample_count);
    const Vector3f mean = {
        sum.x * reciprocal_count,
        sum.y * reciprocal_count,
        sum.z * reciprocal_count};
    ImuCalibration result = original;
    result.accel_bias_mps2.x = mean.x;
    result.accel_bias_mps2.y = mean.y;
    // 输出公式是 (测量值-偏置)*比例，因此 Z 偏置需要先除以保留的比例。
    result.accel_bias_mps2.z = mean.z - kGravityMps2 / original.accel_scale.z;
    sensor.setCalibration(result);
    return true;
}

// 磁力计校准需要转动设备扫出三轴最大/最小值，动作不充分就会失败。
bool ImuCalibrator::calibrateMagnetometer(
    Mpu9250 &sensor,
    uint16_t sample_count,
    uint32_t sample_interval_ms)
{
    // 磁力计不可用时不能做 mag 校准；这种情况下系统仍可六轴运行。
    if (!sensor.magnetometerAvailable() || (sample_count == 0U))
    {
        return false;
    }

    const ImuCalibration original = sensor.calibration();
    ImuCalibration measurement_calibration = original;
    // 磁力计校准要看原始磁场包络，先清掉硬铁/软铁补偿。
    measurement_calibration.mag_bias_ut = {};
    setIdentityMatrix(measurement_calibration.mag_soft_iron);
    sensor.setCalibration(measurement_calibration);

    // minimum/maximum 记录磁场包络盒，最后用盒子的中心和半径估计校准参数。
    Vector3f minimum = {};
    Vector3f maximum = {};
    uint16_t valid_count = 0U;

    for (uint16_t index = 0U; index < sample_count; ++index)
    {
        ImuSample sample = {};
        if (!sensor.read(sample))
        {
            sensor.setCalibration(original);
            return false;
        }

        // 只统计新磁场样本，复用的 last_mag 不进入 min/max，避免重复计数。
        if (sample.physical.magnetic_valid && sample.physical.magnetic_updated)
        {
            const Vector3f &magnetic = sample.physical.magnetic_field_ut;
            // 第一帧有效磁场同时初始化最小值和最大值。
            if (valid_count == 0U)
            {
                minimum = magnetic;
                maximum = magnetic;
            }
            else
            {
                if (magnetic.x < minimum.x)
                {
                    minimum.x = magnetic.x;
                }
                if (magnetic.y < minimum.y)
                {
                    minimum.y = magnetic.y;
                }
                if (magnetic.z < minimum.z)
                {
                    minimum.z = magnetic.z;
                }
                if (magnetic.x > maximum.x)
                {
                    maximum.x = magnetic.x;
                }
                if (magnetic.y > maximum.y)
                {
                    maximum.y = magnetic.y;
                }
                if (magnetic.z > maximum.z)
                {
                    maximum.z = magnetic.z;
                }
            }
            ++valid_count;
        }

        if (sample_interval_ms > 0U)
        {
            HAL_Delay(sample_interval_ms);
        }
    }

    // 有效新样本太少时不更新校准，避免把坏数据写进运行参数。
    if (valid_count < kMinimumMagneticSamples)
    {
        sensor.setCalibration(original);
        return false;
    }

    // min/max 法要求采样期间尽量覆盖各个朝向，否则某个轴半径过小会被拒绝。
    const Vector3f radius = {
        (maximum.x - minimum.x) * 0.5F,
        (maximum.y - minimum.y) * 0.5F,
        (maximum.z - minimum.z) * 0.5F};
    if ((radius.x < kMinimumMagneticRadiusUt) ||
        (radius.y < kMinimumMagneticRadiusUt) ||
        (radius.z < kMinimumMagneticRadiusUt))
    {
        sensor.setCalibration(original);
        return false;
    }

    ImuCalibration result = original;
    // 硬铁偏置表现为整个磁场球偏移，所以用 max/min 中点估计中心偏移。
    result.mag_bias_ut.x = (maximum.x + minimum.x) * 0.5F;
    result.mag_bias_ut.y = (maximum.y + minimum.y) * 0.5F;
    result.mag_bias_ut.z = (maximum.z + minimum.z) * 0.5F;

    // 对角软铁补偿：把三个轴的半径拉到同一个平均半径。
    const float average_radius = (radius.x + radius.y + radius.z) / 3.0F;
    setIdentityMatrix(result.mag_soft_iron);
    result.mag_soft_iron[0][0] = average_radius / radius.x;
    result.mag_soft_iron[1][1] = average_radius / radius.y;
    result.mag_soft_iron[2][2] = average_radius / radius.z;
    sensor.setCalibration(result);
    return true;
}

} // imu 命名空间
