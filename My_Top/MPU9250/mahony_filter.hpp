// Mahony 四元数姿态融合接口。
// 这个滤波器输入陀螺仪、加速度和可选磁力计数据，输出四元数与欧拉角。
// 头文件只声明配置、状态和类接口；实现细节在 mahony_filter.cpp。
#pragma once

#include <stdint.h>

#include "mpu9250.hpp"

namespace imu
{

// 单位四元数，表示机体姿态；内部每次更新都会归一化。
struct Quaternion
{
    float w; // 实部。
    float x; // X 轴虚部。
    float y; // Y 轴虚部。
    float z; // Z 轴虚部。
};

// 欧拉角输出，单位为度，采用 ZYX 顺序：roll(X)、pitch(Y)、yaw(Z)。
struct EulerAngles
{
    float roll_deg;  // 横滚角，绕机体 X 轴，单位度。
    float pitch_deg; // 俯仰角，绕机体 Y 轴，单位度。
    float yaw_deg;   // 航向角，绕机体 Z 轴，单位度。
};

// 当前融合使用的数据源。
// GyroOnly 会积分陀螺仪，短时间可用但会漂；SixAxis 可稳定横滚/俯仰；NineAxis 额外稳定航向角。
enum class FusionMode : uint8_t
{
    GyroOnly,
    SixAxis,
    NineAxis
};

// Mahony 融合参数。
// 默认只使用比例反馈；积分反馈默认关闭，启用时会限制最大补偿量，避免长期累积失控。
struct MahonyConfig
{
    float proportional_gain = 2.0F;     // 比例增益，越大收敛越快，但噪声也会更明显。
    float integral_gain = 0.0F;         // 积分增益；默认 0，陀螺仪已校准时通常无需开启。
    float integral_limit_rads = 0.1F;   // 积分反馈每轴限幅，单位 rad/s，防止积分饱和。
    float accel_min_g = 0.75F;          // 加速度模长下限，低于它时不使用重力修正。
    float accel_max_g = 1.25F;          // 加速度模长上限，高于它时不使用重力修正。
    float mag_min_ut = 10.0F;           // 合理磁场强度下限，单位 uT。
    float mag_max_ut = 100.0F;          // 合理磁场强度上限，单位 uT。
    uint16_t mag_recovery_count = 10U;  // 连续多少个正常的新磁场样本后允许九轴融合。
};

// 最近一次 update 的诊断信息。
// accepted 表示磁场已通过连续样本检查，used 表示本次确实把新磁场送入了融合。
struct FusionStatus
{
    FusionMode mode;                      // 本次更新实际使用的融合模式。
    bool acceleration_valid;              // 本次加速度是否通过模长检查。
    bool magnetic_field_valid;            // 本次新磁场样本是否通过有效性和强度检查。
    bool magnetic_field_accepted;         // 磁场是否已达到连续正常样本门限。
    bool magnetic_used_this_update;       // 本次是否真正使用了磁场修正。
    float acceleration_norm_g;            // 本次加速度模长，单位 g。
    float magnetic_norm_ut;               // 本次新磁场模长，单位 uT；无新样本时为 0。
};

class MahonyFilter
{
public:
    MahonyFilter();
    explicit MahonyFilter(const MahonyConfig &config);

    void reset();
    // 自动选择融合模式；只有本次新到且通过检查的磁场样本才可能参与九轴融合。
    bool update(const ImuData &data, float delta_time_s);
    const Quaternion &quaternion() const;
    // 从当前四元数计算欧拉角；yaw 依赖磁力计长期约束，否则会随陀螺仪零偏缓慢漂移。
    EulerAngles eulerAngles() const;
    const FusionStatus &status() const;

private:
    // 内部更新函数负责把传感器误差转成四元数微分；公开 update 只负责选择输入源。
    bool updateInternal(
        const Vector3f &angular_velocity_rads,
        const Vector3f *acceleration_mps2,
        const Vector3f *magnetic_field_ut,
        float delta_time_s);
    bool validVector(const Vector3f &value) const;
    bool normalizeVector(Vector3f &value, float &norm) const;
    bool validateAcceleration(const Vector3f &acceleration_mps2, float &norm_g) const;
    bool validateMagneticField(const ImuData &data, float &norm_ut);
    void updateMagneticAcceptance(bool sample_valid);
    void normalizeQuaternion();

    MahonyConfig config_;              // 当前滤波参数。
    Quaternion quaternion_;            // 当前姿态四元数。
    Vector3f integral_feedback_;       // Mahony 积分反馈项。
    FusionStatus status_;              // 最近一次更新的诊断状态。
    uint16_t magnetic_recovery_counter_; // 磁场恢复连续计数。
    bool magnetic_accepted_;             // 是否已达到九轴融合恢复门限。
};

} // imu 命名空间
