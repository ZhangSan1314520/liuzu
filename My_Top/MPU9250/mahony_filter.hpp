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
// proportional_gain 控制收敛速度，integral_gain 用于慢慢吃掉陀螺仪残余零偏。
// accel/mag 的阈值用于自动剔除剧烈运动或受干扰的样本。
struct MahonyConfig
{
    float proportional_gain;           // 比例增益，越大姿态越快贴近加速度/磁力计，但噪声也更明显。
    float integral_gain;               // 积分增益，用于修正慢性陀螺仪零偏。
    float accel_min_g;                 // 加速度模长下限，低于它认为不适合修正姿态。
    float accel_max_g;                 // 加速度模长上限，高于它通常说明有外部加速度冲击。
    float mag_min_ut;                  // 合理磁场强度下限，单位 uT。
    float mag_max_ut;                  // 合理磁场强度上限，单位 uT。
    float mag_max_relative_deviation;  // 相对当地磁场基准的最大允许突变量。
    float mag_reference_adaptation;    // 当磁场可信时，基准磁场强度的慢速跟随系数。
    float mag_weight_rise_per_second;  // 磁场恢复后权重每秒上升速度。
    float mag_weight_fall_per_second;  // 磁场异常后权重每秒下降速度。
    uint16_t mag_reject_count;         // 连续多少个异常新样本后拒绝磁场。
    uint16_t mag_recovery_count;       // 连续多少个正常新样本后恢复磁场。
};

// 每次 update 后的诊断信息，上层可用它观察是否进入六轴/九轴以及磁场是否被拒绝。
struct FusionStatus
{
    FusionMode mode;            // 本次更新实际使用的融合模式。
    bool acceleration_valid;     // 加速度是否通过模长检查。
    bool magnetic_field_valid;   // 磁场是否通过强度和滞回检查。
    float acceleration_norm_g;   // 加速度模长，单位 g。
    float magnetic_norm_ut;      // 磁场模长，单位 uT。
    float magnetic_weight;       // 当前磁场修正权重，0 表示完全不参与 yaw 修正。
};

class MahonyFilter
{
public:
    MahonyFilter();
    explicit MahonyFilter(const MahonyConfig &config);

    static MahonyConfig defaultConfig();

    void reset();
    void reset(const Quaternion &quaternion);
    // 自动选择融合模式：磁场可信时九轴，磁场异常时六轴，加速度异常时只积分陀螺仪。
    bool update(const ImuData &data, float delta_time_s);
    // 强制六轴更新，不使用磁力计；适合磁干扰严重的场景。
    bool update6Dof(
        const Vector3f &angular_velocity_rads,
        const Vector3f &acceleration_mps2,
        float delta_time_s);
    // 强制尝试九轴更新；磁场无效时会退回六轴。
    bool update9Dof(
        const Vector3f &angular_velocity_rads,
        const Vector3f &acceleration_mps2,
        const Vector3f &magnetic_field_ut,
        float delta_time_s);

    void setConfig(const MahonyConfig &config);
    const MahonyConfig &config() const;
    const Quaternion &quaternion() const;
    // 从当前四元数计算欧拉角；yaw 依赖磁力计长期约束，否则会随陀螺仪零偏缓慢漂移。
    EulerAngles eulerAngles() const;
    const FusionStatus &status() const;

private:
    // 内部更新函数负责把传感器误差转成四元数微分；公开 update 系列只负责选择输入源。
    bool updateInternal(
        const Vector3f &angular_velocity_rads,
        const Vector3f *acceleration_mps2,
        const Vector3f *magnetic_field_ut,
        float magnetic_weight,
        float delta_time_s);
    bool validVector(const Vector3f &value) const;
    bool normalizeVector(Vector3f &value, float &norm) const;
    bool validateAcceleration(const Vector3f &acceleration_mps2, float &norm_g) const;
    bool validateMagneticField(const ImuData &data, float &norm_ut);
    void updateMagneticAcceptance(bool sample_valid);
    void updateMagneticWeight(float delta_time_s);
    void normalizeQuaternion();

    MahonyConfig config_;              // 当前滤波参数。
    Quaternion quaternion_;            // 当前姿态四元数。
    Vector3f integral_feedback_;       // Mahony 积分反馈项。
    FusionStatus status_;              // 最近一次更新的诊断状态。
    float magnetic_reference_norm_ut_; // 当地磁场强度参考值。
    float magnetic_weight_;            // 平滑后的磁场权重。
    uint16_t magnetic_reject_counter_; // 磁场异常连续计数。
    uint16_t magnetic_recovery_counter_; // 磁场恢复连续计数。
    bool magnetic_reference_initialized_; // 是否已经建立磁场强度参考。
    bool magnetic_accepted_;           // 滞回判断后的磁场接收状态。
};

} // imu 命名空间
