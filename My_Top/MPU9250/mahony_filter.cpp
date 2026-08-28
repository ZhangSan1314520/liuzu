#include "mahony_filter.hpp"

#include <math.h>

// 本文件实现 Mahony 姿态融合。
// 核心思路：陀螺仪负责短时间响应，加速度修正 roll/pitch，磁力计在可信时修正 yaw。
// 为了适合带舵机/电机的环境，磁力计加入了强度检测、滞回和权重渐变。


namespace
{

// 基础常量和保护阈值。
constexpr float kGravityMps2 = 9.80665F;
constexpr float kRadiansToDegrees = 57.29577951308232088F;
constexpr float kMinimumNormSquared = 1.0e-12F;
constexpr float kMaximumDeltaTime = 0.1F; // 超过 100ms 的 dt 直接拒绝，防止任务卡顿后姿态积分炸掉。

// 把参数限制在闭区间内，主要用于磁场权重和自适应系数。
float clampValue(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

// 计算三轴向量模长，加速度和磁场可信度判断都会用到。
float vectorNorm(const imu::Vector3f &value)
{
    return sqrtf(value.x * value.x + value.y * value.y + value.z * value.z);
}

// 默认值面向 100Hz 周期调用：比例反馈负责收敛，积分反馈默认关闭。
imu::MahonyConfig makeDefaultConfig()
{
    return imu::MahonyConfig{};
}

// 构造时清理非法配置，避免 NaN、负增益或反向范围进入实时融合。
imu::MahonyConfig sanitizeConfig(const imu::MahonyConfig &input)
{
    imu::MahonyConfig config = makeDefaultConfig();
    if (isfinite(input.proportional_gain) && (input.proportional_gain >= 0.0F))
    {
        config.proportional_gain = input.proportional_gain;
    }
    if (isfinite(input.integral_gain) && (input.integral_gain >= 0.0F))
    {
        config.integral_gain = input.integral_gain;
    }
    if (isfinite(input.integral_limit_rads) && (input.integral_limit_rads > 0.0F))
    {
        config.integral_limit_rads = input.integral_limit_rads;
    }
    if (isfinite(input.accel_min_g) &&
        isfinite(input.accel_max_g) &&
        (input.accel_min_g > 0.0F) &&
        (input.accel_max_g > input.accel_min_g))
    {
        config.accel_min_g = input.accel_min_g;
        config.accel_max_g = input.accel_max_g;
    }
    if (isfinite(input.mag_min_ut) &&
        isfinite(input.mag_max_ut) &&
        (input.mag_min_ut > 0.0F) &&
        (input.mag_max_ut > input.mag_min_ut))
    {
        config.mag_min_ut = input.mag_min_ut;
        config.mag_max_ut = input.mag_max_ut;
    }
    if (input.mag_recovery_count > 0U)
    {
        config.mag_recovery_count = input.mag_recovery_count;
    }
    return config;
}

} // 匿名命名空间

namespace imu
{

MahonyFilter::MahonyFilter()
    : MahonyFilter(makeDefaultConfig())
{
}

MahonyFilter::MahonyFilter(const MahonyConfig &config)
    : config_(sanitizeConfig(config)),
        // 初始姿态设为单位四元数，也就是没有旋转。
      quaternion_{1.0F, 0.0F, 0.0F, 0.0F},
      integral_feedback_{0.0F, 0.0F, 0.0F},
      status_{FusionMode::GyroOnly, false, false, false, false, 0.0F, 0.0F},
      magnetic_recovery_counter_(0U),
      magnetic_accepted_(false)
{
}

void MahonyFilter::reset()
{
    // 回到单位四元数，同时清除积分量和磁场恢复状态。
    quaternion_ = {1.0F, 0.0F, 0.0F, 0.0F};
    integral_feedback_ = {};
    status_ = {FusionMode::GyroOnly, false, false, false, false, 0.0F, 0.0F};
    magnetic_recovery_counter_ = 0U;
    magnetic_accepted_ = false;
}

bool MahonyFilter::update(const ImuData &data, float delta_time_s)
{
    // 无效角速度或时间间隔不改变滤波器状态，调用者可以保留上一帧结果。
    if (!validVector(data.angular_velocity_rads) ||
        !isfinite(delta_time_s) ||
        (delta_time_s <= 0.0F) ||
        (delta_time_s > kMaximumDeltaTime))
    {
        return false;
    }

    // 先判断加速度能不能代表重力。如果机器人正在猛加速，就不能拿它修正姿态。
    float acceleration_norm_g = 0.0F;
    const bool acceleration_valid =
        validateAcceleration(data.acceleration_mps2, acceleration_norm_g);

    // 只检查本次真正更新的磁场；旧磁场绝不重复送入融合。
    float magnetic_norm_ut = 0.0F;
    bool magnetic_sample_valid = false;
    if (data.magnetic_updated)
    {
        magnetic_sample_valid = validateMagneticField(data, magnetic_norm_ut);
        updateMagneticAcceptance(magnetic_sample_valid);
    }
    else if (!data.magnetic_valid)
    {
        // 驱动报告磁力计故障或溢出时立即撤销九轴许可。
        updateMagneticAcceptance(false);
    }

    // 即使磁场已通过恢复门限，本次没有新样本时也只进行六轴更新。
    // 加速度异常时必须是纯陀螺仪积分，磁场也不能参与修正。
    const bool magnetic_used =
        acceleration_valid &&
        magnetic_sample_valid &&
        magnetic_accepted_;

    status_.acceleration_valid = acceleration_valid;
    status_.magnetic_field_valid = magnetic_sample_valid;
    status_.magnetic_field_accepted = magnetic_accepted_;
    status_.magnetic_used_this_update = magnetic_used;
    status_.acceleration_norm_g = acceleration_norm_g;
    status_.magnetic_norm_ut = magnetic_norm_ut;

    // updateInternal 用 nullptr 表示该传感器本次不参与修正。
    const Vector3f *acceleration =
        acceleration_valid ? &data.acceleration_mps2 : nullptr;
    const Vector3f *magnetic_field =
        magnetic_used ? &data.magnetic_field_ut : nullptr;

    // 模式表示本次实际用了什么数据，而不是磁力计过去是否曾经可用。
    if (!acceleration_valid)
    {
        status_.mode = FusionMode::GyroOnly;
    }
    else if (magnetic_used)
    {
        status_.mode = FusionMode::NineAxis;
    }
    else
    {
        status_.mode = FusionMode::SixAxis;
    }

    return updateInternal(
        data.angular_velocity_rads,
        acceleration,
        magnetic_field,
        delta_time_s);
}

const Quaternion &MahonyFilter::quaternion() const
{
    return quaternion_;
}

// 四元数转欧拉角。pitch 用 asinf，输入先 clamp，避免浮点误差导致 NaN。
EulerAngles MahonyFilter::eulerAngles() const
{
    // 下面是标准四元数转 ZYX 欧拉角公式，输出单位统一转成度。
    const float sin_roll =
        2.0F * (quaternion_.w * quaternion_.x + quaternion_.y * quaternion_.z);
    const float cos_roll =
        1.0F - 2.0F * (quaternion_.x * quaternion_.x + quaternion_.y * quaternion_.y);
    const float sin_pitch =
        2.0F * (quaternion_.w * quaternion_.y - quaternion_.z * quaternion_.x);
    const float sin_yaw =
        2.0F * (quaternion_.w * quaternion_.z + quaternion_.x * quaternion_.y);
    const float cos_yaw =
        1.0F - 2.0F * (quaternion_.y * quaternion_.y + quaternion_.z * quaternion_.z);

    EulerAngles angles;
    angles.roll_deg = atan2f(sin_roll, cos_roll) * kRadiansToDegrees;
    angles.pitch_deg =
        asinf(clampValue(sin_pitch, -1.0F, 1.0F)) * kRadiansToDegrees;
    angles.yaw_deg = atan2f(sin_yaw, cos_yaw) * kRadiansToDegrees;
    return angles;
}

const FusionStatus &MahonyFilter::status() const
{
    return status_;
}

// 这里是真正的 Mahony 更新：计算观测方向和当前姿态估计方向的叉乘误差。
bool MahonyFilter::updateInternal(
    const Vector3f &angular_velocity_rads,
    const Vector3f *acceleration_mps2,
    const Vector3f *magnetic_field_ut,
    float delta_time_s)
{
    if (!validVector(angular_velocity_rads) ||
        !isfinite(delta_time_s) ||
        (delta_time_s <= 0.0F) ||
        (delta_time_s > kMaximumDeltaTime))
    {
        return false;
    }

    // gx/gy/gz 先取陀螺仪测量值，后面再叠加 Mahony 反馈修正。
    float gx = angular_velocity_rads.x;
    float gy = angular_velocity_rads.y;
    float gz = angular_velocity_rads.z;
    Vector3f error = {};
    bool has_correction = false;

    // 保存更新前的四元数，整次误差计算都基于同一个姿态快照。
    const float qw = quaternion_.w;
    const float qx = quaternion_.x;
    const float qy = quaternion_.y;
    const float qz = quaternion_.z;

    if (acceleration_mps2 != nullptr)
    {
        Vector3f acceleration = *acceleration_mps2;
        float norm = 0.0F;
        if (normalizeVector(acceleration, norm))
        {
            // 加速度方向在低动态时近似重力方向，用叉乘误差修正 roll/pitch。
            const Vector3f estimated_gravity = {
                2.0F * (qx * qz - qw * qy),
                2.0F * (qw * qx + qy * qz),
                qw * qw - qx * qx - qy * qy + qz * qz};
            // measured x estimated 的叉乘方向就是应该修正的角速度方向。
            error.x += acceleration.y * estimated_gravity.z -
                       acceleration.z * estimated_gravity.y;
            error.y += acceleration.z * estimated_gravity.x -
                       acceleration.x * estimated_gravity.z;
            error.z += acceleration.x * estimated_gravity.y -
                       acceleration.y * estimated_gravity.x;
            has_correction = true;
        }
    }

    if (magnetic_field_ut != nullptr)
    {
        Vector3f magnetic = *magnetic_field_ut;
        float norm = 0.0F;
        if (normalizeVector(magnetic, norm))
        {
            // 将磁场拆成水平和垂直分量，只用可信磁场缓慢约束 yaw。
            // hx/hy 是当前姿态下磁场在水平面的投影，用来估计地磁参考方向。
            const float hx =
                2.0F * magnetic.x * (0.5F - qy * qy - qz * qz) +
                2.0F * magnetic.y * (qx * qy - qw * qz) +
                2.0F * magnetic.z * (qx * qz + qw * qy);
            const float hy =
                2.0F * magnetic.x * (qx * qy + qw * qz) +
                2.0F * magnetic.y * (0.5F - qx * qx - qz * qz) +
                2.0F * magnetic.z * (qy * qz - qw * qx);
            const float horizontal_field = sqrtf(hx * hx + hy * hy);
            const float vertical_field =
                2.0F * magnetic.x * (qx * qz - qw * qy) +
                2.0F * magnetic.y * (qy * qz + qw * qx) +
                2.0F * magnetic.z * (0.5F - qx * qx - qy * qy);
            const Vector3f estimated_magnetic = {
                2.0F * horizontal_field * (0.5F - qy * qy - qz * qz) +
                    2.0F * vertical_field * (qx * qz - qw * qy),
                2.0F * horizontal_field * (qx * qy - qw * qz) +
                    2.0F * vertical_field * (qw * qx + qy * qz),
                2.0F * horizontal_field * (qw * qy + qx * qz) +
                    2.0F * vertical_field * (0.5F - qx * qx - qy * qy)};
            // 只有 update 已确认是全新、有效且达到恢复门限的磁场才会进入这里。
            error.x += magnetic.y * estimated_magnetic.z -
                       magnetic.z * estimated_magnetic.y;
            error.y += magnetic.z * estimated_magnetic.x -
                       magnetic.x * estimated_magnetic.z;
            error.z += magnetic.x * estimated_magnetic.y -
                       magnetic.y * estimated_magnetic.x;
            has_correction = true;
        }
    }

    if (has_correction)
    {
        if (config_.integral_gain > 0.0F)
        {
            // 积分项补偿慢性陀螺仪零偏；关闭积分时立即清零，避免残留。
            integral_feedback_.x += config_.integral_gain * error.x * delta_time_s;
            integral_feedback_.y += config_.integral_gain * error.y * delta_time_s;
            integral_feedback_.z += config_.integral_gain * error.z * delta_time_s;
            // 即使用户主动开启积分，也把每轴补偿限制在可控范围内。
            integral_feedback_.x = clampValue(
                integral_feedback_.x,
                -config_.integral_limit_rads,
                config_.integral_limit_rads);
            integral_feedback_.y = clampValue(
                integral_feedback_.y,
                -config_.integral_limit_rads,
                config_.integral_limit_rads);
            integral_feedback_.z = clampValue(
                integral_feedback_.z,
                -config_.integral_limit_rads,
                config_.integral_limit_rads);
        }
        else
        {
            integral_feedback_ = {};
        }

        // 比例项立即修正姿态误差，积分项慢慢修正陀螺仪残余零偏。
        gx += config_.proportional_gain * error.x + integral_feedback_.x;
        gy += config_.proportional_gain * error.y + integral_feedback_.y;
        gz += config_.proportional_gain * error.z + integral_feedback_.z;
    }

    // 用角速度积分四元数，再归一化抵消浮点误差。
    const float half_delta_time = 0.5F * delta_time_s;
    quaternion_.w += (-qx * gx - qy * gy - qz * gz) * half_delta_time;
    quaternion_.x += (qw * gx + qy * gz - qz * gy) * half_delta_time;
    quaternion_.y += (qw * gy - qx * gz + qz * gx) * half_delta_time;
    quaternion_.z += (qw * gz + qx * gy - qy * gx) * half_delta_time;
    normalizeQuaternion();
    return true;
}

// 传感器异常、未初始化内存或除零都可能产生 NaN/Inf，进入融合前必须挡掉。
bool MahonyFilter::validVector(const Vector3f &value) const
{
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

bool MahonyFilter::normalizeVector(Vector3f &value, float &norm) const
{
    const float norm_squared =
        value.x * value.x + value.y * value.y + value.z * value.z;
    if (!isfinite(norm_squared) || (norm_squared <= kMinimumNormSquared))
    {
        norm = 0.0F;
        return false;
    }

    // 归一化后只保留方向，不保留模长；重力和地磁修正关心的是方向。
    norm = sqrtf(norm_squared);
    const float reciprocal_norm = 1.0F / norm;
    value.x *= reciprocal_norm;
    value.y *= reciprocal_norm;
    value.z *= reciprocal_norm;
    return true;
}

// 加速度模长接近 1g 时，才认为它主要代表重力方向。
bool MahonyFilter::validateAcceleration(
    const Vector3f &acceleration_mps2,
    float &norm_g) const
{
    if (!validVector(acceleration_mps2))
    {
        norm_g = 0.0F;
        return false;
    }

    // 静止时 norm_g 应接近 1；默认允许 0.75~1.25，给振动和轻微加速度留余量。
    norm_g = vectorNorm(acceleration_mps2) / kGravityMps2;
    return isfinite(norm_g) &&
           (norm_g >= config_.accel_min_g) &&
           (norm_g <= config_.accel_max_g);
}

// 只检查全新的磁场样本；旧样本即使仍有效也不会重复参与修正。
bool MahonyFilter::validateMagneticField(const ImuData &data, float &norm_ut)
{
    if (!data.magnetic_updated ||
        !data.magnetic_valid ||
        !validVector(data.magnetic_field_ut))
    {
        norm_ut = 0.0F;
        return false;
    }

    // 中国大多数地区地磁大约几十 uT，默认 10~100uT 是宽松范围。
    norm_ut = vectorNorm(data.magnetic_field_ut);
    return isfinite(norm_ut) &&
           (norm_ut >= config_.mag_min_ut) &&
           (norm_ut <= config_.mag_max_ut);
}

// 坏样本立即撤销九轴许可；恢复则要求连续多个正常的新样本。
void MahonyFilter::updateMagneticAcceptance(bool sample_valid)
{
    if (!sample_valid)
    {
        magnetic_recovery_counter_ = 0U;
        magnetic_accepted_ = false;
        return;
    }

    if (magnetic_recovery_counter_ < config_.mag_recovery_count)
    {
        ++magnetic_recovery_counter_;
    }
    magnetic_accepted_ =
        magnetic_recovery_counter_ >= config_.mag_recovery_count;
}

// 四元数积分后会有微小长度误差，归一化可以防止姿态慢慢发散。
void MahonyFilter::normalizeQuaternion()
{
    const float norm_squared =
        quaternion_.w * quaternion_.w +
        quaternion_.x * quaternion_.x +
        quaternion_.y * quaternion_.y +
        quaternion_.z * quaternion_.z;

    if (!isfinite(norm_squared) || (norm_squared <= kMinimumNormSquared))
    {
        quaternion_ = {1.0F, 0.0F, 0.0F, 0.0F};
        return;
    }

    const float reciprocal_norm = 1.0F / sqrtf(norm_squared);
    quaternion_.w *= reciprocal_norm;
    quaternion_.x *= reciprocal_norm;
    quaternion_.y *= reciprocal_norm;
    quaternion_.z *= reciprocal_norm;
}

} // imu 命名空间
