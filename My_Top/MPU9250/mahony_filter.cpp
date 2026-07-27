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

} // 匿名命名空间

namespace imu
{

MahonyFilter::MahonyFilter()
    : MahonyFilter(defaultConfig())
{
}

MahonyFilter::MahonyFilter(const MahonyConfig &config)
    : config_(config),
        // 初始姿态设为单位四元数，也就是没有旋转。
      quaternion_{1.0F, 0.0F, 0.0F, 0.0F},
      integral_feedback_{0.0F, 0.0F, 0.0F},
      status_{FusionMode::GyroOnly, false, false, 0.0F, 0.0F, 0.0F},
      magnetic_reference_norm_ut_(0.0F),
      magnetic_weight_(0.0F),
      magnetic_reject_counter_(0U),
      magnetic_recovery_counter_(0U),
      magnetic_reference_initialized_(false),
      magnetic_accepted_(false)
{
}

// 默认参数偏保守：先保证不乱跳，再根据实机振动和漂移情况调增益。
MahonyConfig MahonyFilter::defaultConfig()
{
    MahonyConfig config;
    config.proportional_gain = 2.0F;
    config.integral_gain = 0.05F;
    config.accel_min_g = 0.75F;
    config.accel_max_g = 1.25F;
    config.mag_min_ut = 10.0F;
    config.mag_max_ut = 100.0F;
    config.mag_max_relative_deviation = 0.35F;
    config.mag_reference_adaptation = 0.002F;
    config.mag_weight_rise_per_second = 1.0F;
    config.mag_weight_fall_per_second = 5.0F;
    config.mag_reject_count = 3U;
    config.mag_recovery_count = 20U;
    return config;
}

void MahonyFilter::reset()
{
    const Quaternion identity = {1.0F, 0.0F, 0.0F, 0.0F};
    reset(identity);
}

// reset 会清掉积分项和磁场历史，相当于重新开始建立姿态与磁场参考。
void MahonyFilter::reset(const Quaternion &quaternion)
{
    quaternion_ = quaternion;
    normalizeQuaternion();
    integral_feedback_ = {};
    status_ = {FusionMode::GyroOnly, false, false, 0.0F, 0.0F, 0.0F};
    magnetic_reference_norm_ut_ = 0.0F;
    magnetic_weight_ = 0.0F;
    magnetic_reject_counter_ = 0U;
    magnetic_recovery_counter_ = 0U;
    magnetic_reference_initialized_ = false;
    magnetic_accepted_ = false;
}

bool MahonyFilter::update(const ImuData &data, float delta_time_s)
{
    // dt 必须由稳定定时器计算；dt 太小/太大都会让积分没有意义。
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

    // 再判断磁场能不能代表地磁。如果附近有电机大电流/磁铁/铁件，就会被拒绝。
    float magnetic_norm_ut = 0.0F;
    const bool magnetic_sample_valid =
        validateMagneticField(data, magnetic_norm_ut);

    // 磁力计用计数滞回，避免受干扰时九轴/六轴来回抖动。
    if (data.magnetic_updated)
    {
        updateMagneticAcceptance(magnetic_sample_valid);
    }
    else if (!data.magnetic_valid)
    {
        updateMagneticAcceptance(false);
    }

    // 磁场权重渐入渐出，避免恢复九轴时 yaw 突然跳变。
    updateMagneticWeight(delta_time_s);
    status_.acceleration_valid = acceleration_valid;
    status_.magnetic_field_valid = magnetic_accepted_ && data.magnetic_valid;
    status_.acceleration_norm_g = acceleration_norm_g;
    status_.magnetic_norm_ut = magnetic_norm_ut;
    status_.magnetic_weight = magnetic_weight_;

    // updateInternal 用 nullptr 表示该传感器本次不参与修正。
    const Vector3f *acceleration =
        acceleration_valid ? &data.acceleration_mps2 : nullptr;
    const Vector3f *magnetic_field =
        (status_.magnetic_field_valid && (magnetic_weight_ > 0.0F))
            ? &data.magnetic_field_ut
            : nullptr;

    // 模式选择优先级：加速度不可信 -> 只能陀螺积分；磁场可信 -> 九轴；否则六轴。
    if (!acceleration_valid)
    {
        status_.mode = FusionMode::GyroOnly;
    }
    else if (magnetic_field != nullptr)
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
        magnetic_weight_,
        delta_time_s);
}

// 六轴模式只使用陀螺仪和加速度，因此 yaw 长期会漂移，这是物理上不可避免的。
bool MahonyFilter::update6Dof(
    const Vector3f &angular_velocity_rads,
    const Vector3f &acceleration_mps2,
    float delta_time_s)
{
    float acceleration_norm_g = 0.0F;
    const bool acceleration_valid =
        validateAcceleration(acceleration_mps2, acceleration_norm_g);

    status_.acceleration_valid = acceleration_valid;
    status_.magnetic_field_valid = false;
    status_.acceleration_norm_g = acceleration_norm_g;
    status_.magnetic_norm_ut = 0.0F;
    status_.magnetic_weight = 0.0F;
    // 即使调用六轴接口，也会检查加速度是否可信；不可信时自动变成 GyroOnly。
    status_.mode = acceleration_valid ? FusionMode::SixAxis : FusionMode::GyroOnly;

    const Vector3f *acceleration =
        acceleration_valid ? &acceleration_mps2 : nullptr;
    return updateInternal(
        angular_velocity_rads,
        acceleration,
        nullptr,
        0.0F,
        delta_time_s);
}

// 九轴模式适合磁环境干净时使用；自动 update() 比这个接口更适合长期运行。
bool MahonyFilter::update9Dof(
    const Vector3f &angular_velocity_rads,
    const Vector3f &acceleration_mps2,
    const Vector3f &magnetic_field_ut,
    float delta_time_s)
{
    // 强制九轴接口里磁场非法时不报错，而是退回六轴，方便上层统一调用。
    if (!validVector(magnetic_field_ut))
    {
        return update6Dof(angular_velocity_rads, acceleration_mps2, delta_time_s);
    }

    float acceleration_norm_g = 0.0F;
    const bool acceleration_valid =
        validateAcceleration(acceleration_mps2, acceleration_norm_g);
    const float magnetic_norm_ut = vectorNorm(magnetic_field_ut);
    const bool magnetic_valid =
        isfinite(magnetic_norm_ut) && (magnetic_norm_ut > 0.0F);

    status_.acceleration_valid = acceleration_valid;
    status_.magnetic_field_valid = magnetic_valid;
    status_.acceleration_norm_g = acceleration_norm_g;
    status_.magnetic_norm_ut = magnetic_norm_ut;
    status_.magnetic_weight = magnetic_valid ? 1.0F : 0.0F;
    status_.mode =
        (acceleration_valid && magnetic_valid) ? FusionMode::NineAxis :
        (acceleration_valid ? FusionMode::SixAxis : FusionMode::GyroOnly);

    const Vector3f *acceleration =
        acceleration_valid ? &acceleration_mps2 : nullptr;
    const Vector3f *magnetic =
        (acceleration_valid && magnetic_valid) ? &magnetic_field_ut : nullptr;
    return updateInternal(
        angular_velocity_rads,
        acceleration,
        magnetic,
        magnetic_valid ? 1.0F : 0.0F,
        delta_time_s);
}

void MahonyFilter::setConfig(const MahonyConfig &config)
{
    config_ = config;
}

const MahonyConfig &MahonyFilter::config() const
{
    return config_;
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
    float magnetic_weight,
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

    if ((magnetic_field_ut != nullptr) && (magnetic_weight > 0.0F))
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
            // 磁场误差只按 magnetic_weight 部分注入，权重为 0 时完全不影响 yaw。
            error.x += magnetic_weight *
                       (magnetic.y * estimated_magnetic.z -
                        magnetic.z * estimated_magnetic.y);
            error.y += magnetic_weight *
                       (magnetic.z * estimated_magnetic.x -
                        magnetic.x * estimated_magnetic.z);
            error.z += magnetic_weight *
                       (magnetic.x * estimated_magnetic.y -
                        magnetic.y * estimated_magnetic.x);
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

// 只用磁场强度做轻量可靠性判断；强磁干扰或近铁件会触发六轴降级。
bool MahonyFilter::validateMagneticField(const ImuData &data, float &norm_ut)
{
    if (!data.magnetic_valid || !validVector(data.magnetic_field_ut))
    {
        norm_ut = 0.0F;
        return false;
    }

    // 中国大多数地区地磁大约几十 uT，默认 10~100uT 是宽松范围。
    norm_ut = vectorNorm(data.magnetic_field_ut);
    if (!isfinite(norm_ut) ||
        (norm_ut < config_.mag_min_ut) ||
        (norm_ut > config_.mag_max_ut))
    {
        return false;
    }

    if (!magnetic_reference_initialized_)
    {
        // 第一次可信磁场作为当地磁场强度参考，之后只缓慢跟随环境变化。
        magnetic_reference_norm_ut_ = norm_ut;
        magnetic_reference_initialized_ = true;
        return true;
    }

    // 绝对范围通过后，再看相对基准有没有突然变化；突变通常代表局部磁干扰。
    const float relative_deviation =
        fabsf(norm_ut - magnetic_reference_norm_ut_) /
        magnetic_reference_norm_ut_;
    const bool valid =
        relative_deviation <= config_.mag_max_relative_deviation;

    if (valid && data.magnetic_updated)
    {
        const float adaptation =
            clampValue(config_.mag_reference_adaptation, 0.0F, 1.0F);
        // 只在可信且是新磁场样本时更新基准，避免旧样本重复拉动基准。
        magnetic_reference_norm_ut_ +=
            adaptation * (norm_ut - magnetic_reference_norm_ut_);
    }
    return valid;
}

// 磁场接收状态使用“连续 N 次”判断，防止单个坏点导致模式频繁切换。
void MahonyFilter::updateMagneticAcceptance(bool sample_valid)
{
    if (sample_valid)
    {
        magnetic_reject_counter_ = 0U;
        // 恢复要更谨慎：必须连续多个正常样本，避免干扰刚消失时立刻把 yaw 拉偏。
        if (magnetic_recovery_counter_ < config_.mag_recovery_count)
        {
            ++magnetic_recovery_counter_;
        }
        if (magnetic_recovery_counter_ >= config_.mag_recovery_count)
        {
            magnetic_accepted_ = true;
        }
    }
    else
    {
        magnetic_recovery_counter_ = 0U;
        // 拒绝可以更快：连续几个异常就让磁场退出，先保护姿态稳定。
        if (magnetic_reject_counter_ < config_.mag_reject_count)
        {
            ++magnetic_reject_counter_;
        }
        if (magnetic_reject_counter_ >= config_.mag_reject_count)
        {
            magnetic_accepted_ = false;
        }
    }
}

// accepted 只决定目标状态，weight 决定实际参与融合的力度。
void MahonyFilter::updateMagneticWeight(float delta_time_s)
{
    if (magnetic_accepted_)
    {
        magnetic_weight_ += config_.mag_weight_rise_per_second * delta_time_s;
    }
    else
    {
        magnetic_weight_ -= config_.mag_weight_fall_per_second * delta_time_s;
    }
    magnetic_weight_ = clampValue(magnetic_weight_, 0.0F, 1.0F);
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



