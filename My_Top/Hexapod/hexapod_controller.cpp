#include "hexapod_controller.hpp"

#include <cmath>

namespace hexapod {
namespace {

// 只允许用该容差吸收角度换算产生的微小浮点误差。
constexpr float kAngleToleranceDeg = 1.0e-3F;

// 将数值限制在指定范围。
float clampFloat(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

// 把有限角度转换到 -PI 到 PI 的等效范围。
float wrapRadians(float angle)
{
    constexpr float two_pi = 2.0F * kPi;
    float wrapped = std::fmod(angle + kPi, two_pi);
    if (wrapped < 0.0F) wrapped += two_pi;
    return wrapped - kPi;
}

// 检查三维坐标是否全部有效。
bool positionIsFinite(const Position3f& position)
{
    return std::isfinite(position.x) &&
           std::isfinite(position.y) &&
           std::isfinite(position.z);
}

} // namespace



// 创建默认机构参数；实机腿方向或零位不同时从这里开始调整。
HexapodConfig makeDefaultConfig()
{
    HexapodConfig config;

    // 机身尺寸 相对于第一关节长宽 单位为毫米
    constexpr float chassis_length = 162.2F;       // 机身前后总长（Y轴）
    constexpr float chassis_width = 161.5F;        // 机身左右最大宽度（中腰处，X轴）
    constexpr float chassis_front_width = 93.3F;   // 前后角腿那排的横向宽度（比中腰窄）

    // 六条腿第一关节默认朝向，数组顺序对应腿号0到5。
    const float hip_yaw[kLegCount] = { //45° 0° -45° 135° 180° -135°
        kPi / 4.0F, 0.0F, -kPi / 4.0F, //右边三条 从上到下
        3.0F * kPi / 4.0F, kPi, -3.0F * kPi / 4.0F, //左边三条 从上到下
    };

    // 六个髋关节相对机身中心的安装位置。
    const Position3f mounts[kLegCount] = {
        {chassis_front_width / 2.0F, chassis_length / 2.0F, 0.0F},
        {chassis_width / 2.0F, 0.0F, 0.0F},
        {chassis_front_width / 2.0F, -chassis_length / 2.0F, 0.0F},
        {-chassis_front_width / 2.0F, chassis_length / 2.0F, 0.0F},
        {-chassis_width / 2.0F, 0.0F, 0.0F},
        {-chassis_front_width / 2.0F, -chassis_length / 2.0F, 0.0F},
    };

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        config.legs[leg].mount_position_mm = mounts[leg];
        config.legs[leg].stand_hip_yaw_rad = hip_yaw[leg];

        // 机构角先减机械零位，再按照安装方向转换为舵机角。
        config.legs[leg].servo_zero_rad[0] = hip_yaw[leg];
        config.legs[leg].servo_zero_rad[1] = kPi / 2.0F;
        config.legs[leg].servo_zero_rad[2] = -2.0F * kPi / 9.0F;
    }
    return config;
}

// 项目使用的全局六足控制器，底层连接现有舵机管理器。
HexapodController g_hexapod_controller(g_servo_mgr);

// 创建控制器，并让运动学和步态对象引用同一份长期配置。
HexapodController::HexapodController(Servo_Manager& servo_manager)
    : servo_manager_(servo_manager),
      config_(makeDefaultConfig()),
      kinematics_(config_),
      gait_(config_)
{
}

// 在任何轨迹计算前检查配置，避免无效参数进入三角函数和舵机层。
bool HexapodController::configIsValid(const HexapodConfig& config)
{
    if (!std::isfinite(config.link1_mm) || !std::isfinite(config.link2_mm) ||
        !std::isfinite(config.link3_mm) || config.link1_mm <= 0.0F ||
        config.link2_mm <= 0.0F || config.link3_mm <= 0.0F) return false;

    if (!std::isfinite(config.stand_joint2_rad) ||
        !std::isfinite(config.stand_joint3_rad) ||
        !std::isfinite(config.joint2_min_rad) ||
        !std::isfinite(config.joint2_max_rad) ||
        !std::isfinite(config.joint3_min_rad) ||
        !std::isfinite(config.joint3_max_rad)) return false;
    if (config.joint2_min_rad >= config.joint2_max_rad ||
        config.joint3_min_rad >= config.joint3_max_rad) return false;
    if (config.stand_joint2_rad < config.joint2_min_rad ||
        config.stand_joint2_rad > config.joint2_max_rad ||
        config.stand_joint3_rad < config.joint3_min_rad ||
        config.stand_joint3_rad > config.joint3_max_rad) return false;

    if (!std::isfinite(config.max_stride_mm) || config.max_stride_mm <= 0.0F ||
        !std::isfinite(config.max_yaw_step_rad) || config.max_yaw_step_rad < 0.0F ||
        config.max_yaw_step_rad > kPi ||
        !std::isfinite(config.step_height_mm) || config.step_height_mm < 0.0F ||
        !std::isfinite(config.gait_period_ms) || config.gait_period_ms <= 0.0F ||
        !std::isfinite(config.stance_ratio) || config.stance_ratio < 0.5F ||
        config.stance_ratio > 0.90F ||
        !std::isfinite(config.command_deadband) || config.command_deadband < 0.0F ||
        config.command_deadband >= 1.0F ||
        !std::isfinite(config.command_slew_per_second) ||
        config.command_slew_per_second <= 0.0F ||
        !std::isfinite(config.max_update_dt_seconds) ||
        config.max_update_dt_seconds <= 0.0F) return false;

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        if (!positionIsFinite(config.legs[leg].mount_position_mm) ||
            !std::isfinite(config.legs[leg].stand_hip_yaw_rad)) return false;

        for (uint8_t joint = 0U; joint < kJointCount; ++joint) {
            const float direction = config.legs[leg].servo_direction[joint];
            const float minimum = config.legs[leg].servo_min_deg[joint];
            const float maximum = config.legs[leg].servo_max_deg[joint];

            if (!std::isfinite(config.legs[leg].servo_zero_rad[joint]) ||
                !std::isfinite(direction) ||
                std::fabs(std::fabs(direction) - 1.0F) > 1.0e-4F ||
                !std::isfinite(minimum) || !std::isfinite(maximum) ||
                minimum >= maximum || minimum < -120.0F || maximum > 120.0F) return false;
        }
    }
    return true;
}

// 计算默认足端，并验证默认站立姿态的全部18个角度。
bool HexapodController::init()
{
    initialized_ = false;
    ready_ = false;
    faulted_ = false;
    if (!configIsValid(config_)) return false;

    Position3f neutral_feet[kLegCount] = {};
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        JointAngles stand_angles;
        stand_angles.value[0] = config_.legs[leg].stand_hip_yaw_rad;
        stand_angles.value[1] = config_.stand_joint2_rad;
        stand_angles.value[2] = config_.stand_joint3_rad;
        neutral_feet[leg] = kinematics_.forward(stand_angles);
        if (!positionIsFinite(neutral_feet[leg])) return false;
    }

    if (!gait_.init(neutral_feet)) return false;

    JointAngles joints[kLegCount] = {};
    float servos[kLegCount][kJointCount] = {};
    if (!solveFootTargets(gait_.footTargets(), joints)) return false;
    if (!convertToServoTargets(joints, servos)) return false;

    commitTargets(joints, servos);
    initialized_ = true;
    return true;
}

// 将新的归一化运动命令交给步态层。
bool HexapodController::setCommand(const MotionCommand& command)
{
    if (!initialized_ || !ready_ || faulted_) return false;
    return gait_.setCommand(command);
}

// 只把目标命令清零，当前命令会在后续 update() 中逐渐降到零。
void HexapodController::stop()
{
    if (!initialized_ || !ready_ || faulted_) return;
    gait_.setCommand({});
}

// 设置机身平移；目标是否可达会在下一次 update() 中统一检查。
bool HexapodController::setBodyPosition(const Position3f& body_position_mm)
{
    if (!initialized_ || !ready_ || faulted_ || gait_.moving()) return false;
    return gait_.setBodyPosition(body_position_mm);
}

// 配置验证成功后替换原配置，不再手动析构或重建成员对象。
bool HexapodController::setConfig(const HexapodConfig& config)
{
    if (!configIsValid(config)) return false;
    config_ = config;
    initialized_ = false;
    ready_ = false;
    faulted_ = false;
    return true;
}

// 六条腿先全部完成逆解，任何一条腿失败都不会进入舵机发送。
bool HexapodController::solveFootTargets(const Position3f feet[kLegCount],
                                         JointAngles output[kLegCount]) const
{
    if (feet == nullptr || output == nullptr) return false;

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        if (!kinematics_.inverse(feet[leg], output[leg])) return false;
    }
    return true;
}

// 完成零位和方向转换，并严格检查每个舵机的安全角度。
bool HexapodController::convertToServoTargets(
    const JointAngles joints[kLegCount],
    float output[kLegCount][kJointCount]) const
{
    if (joints == nullptr || output == nullptr) return false;
    constexpr float radians_to_degrees = 180.0F / kPi;

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        for (uint8_t joint = 0U; joint < kJointCount; ++joint) {
            float servo_angle = joints[leg].value[joint] -
                                config_.legs[leg].servo_zero_rad[joint];
            if (!std::isfinite(servo_angle)) return false;

            servo_angle = wrapRadians(servo_angle);
            servo_angle *= config_.legs[leg].servo_direction[joint];
            const float angle_deg = servo_angle * radians_to_degrees;
            if (!std::isfinite(angle_deg)) return false;

            const float minimum = config_.legs[leg].servo_min_deg[joint];
            const float maximum = config_.legs[leg].servo_max_deg[joint];
            if (angle_deg < minimum - kAngleToleranceDeg ||
                angle_deg > maximum + kAngleToleranceDeg) return false;

            // 只吸收紧贴限位的浮点误差，不改变明显超限的目标。
            output[leg][joint] = clampFloat(angle_deg, minimum, maximum);
        }
    }
    return true;
}

// 只有整帧全部有效时才更新公开的调试数据。
void HexapodController::commitTargets(
    const JointAngles joints[kLegCount],
    const float servos[kLegCount][kJointCount])
{
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        joint_targets_[leg] = joints[leg];
        for (uint8_t joint = 0U; joint < kJointCount; ++joint) {
            servo_targets_deg_[leg][joint] = servos[leg][joint];
        }
    }
}

// 向六条总线发送当前完整目标；通信失败时仍继续尝试其余腿。
bool HexapodController::sendServoTargets(uint16_t move_time_ms)
{
    bool success = true;
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        if (!servo_manager_.move_leg(leg, servo_targets_deg_[leg], move_time_ms)) success = false;
    }
    return success;
}

// 执行一次完整控制周期。
ControlStatus HexapodController::update(float dt_seconds)
{
    if (!initialized_) return ControlStatus::NotInitialized;
    if (faulted_) return ControlStatus::Fault;
    if (!ready_) return ControlStatus::NotReady;
    if (!std::isfinite(dt_seconds) || dt_seconds <= 0.0F ||
        dt_seconds > config_.max_update_dt_seconds) return ControlStatus::InvalidArgument;
    if (!gait_.update(dt_seconds)) {
        faulted_ = true;
        return ControlStatus::KinematicsError;
    }

    JointAngles joints[kLegCount] = {};
    float servos[kLegCount][kJointCount] = {};
    if (!solveFootTargets(gait_.footTargets(), joints)) {
        faulted_ = true;
        return ControlStatus::KinematicsError;
    }
    if (!convertToServoTargets(joints, servos)) {
        faulted_ = true;
        return ControlStatus::JointLimitError;
    }

    commitTargets(joints, servos);
    const float requested_time_ms = clampFloat(dt_seconds * 1000.0F, 1.0F, 30000.0F);
    const uint16_t move_time_ms = static_cast<uint16_t>(requested_time_ms + 0.5F);
    if (!sendServoTargets(move_time_ms)) {
        faulted_ = true;
        return ControlStatus::ServoError;
    }
    return ControlStatus::Ok;
}

// 清除命令和机身偏移，并以调用者指定的时间进入默认站立姿态。
ControlStatus HexapodController::stand(uint16_t move_time_ms)
{
    if (!initialized_) return ControlStatus::NotInitialized;
    gait_.reset();

    JointAngles joints[kLegCount] = {};
    float servos[kLegCount][kJointCount] = {};
    if (!solveFootTargets(gait_.footTargets(), joints)) {
        ready_ = false;
        faulted_ = true;
        return ControlStatus::KinematicsError;
    }
    if (!convertToServoTargets(joints, servos)) {
        ready_ = false;
        faulted_ = true;
        return ControlStatus::JointLimitError;
    }

    commitTargets(joints, servos);
    if (!sendServoTargets(move_time_ms)) {
        ready_ = false;
        faulted_ = true;
        return ControlStatus::ServoError;
    }
    ready_ = true;
    faulted_ = false;
    return ControlStatus::Ok;
}

// 返回当前配置；修改配置请使用 setConfig()。
const HexapodConfig& HexapodController::config() const
{
    return config_;
}

// 返回最近一次通过整帧检查的机构角。
const JointAngles* HexapodController::jointTargets() const
{
    return joint_targets_;
}

// 返回最近一次通过整帧检查的舵机角。
const float (*HexapodController::servoTargetsDeg() const)[kJointCount]
{
    return servo_targets_deg_;
}

// 返回步态层最近一次生成的足端目标。
const Position3f* HexapodController::footTargets() const
{
    return gait_.footTargets();
}

// 返回当前固定步态周期。
float HexapodController::gaitPeriodMs() const
{
    return gait_.gaitPeriodMs();
}

// 返回平滑命令是否仍在运动。
bool HexapodController::moving() const
{
    return gait_.moving();
}

} // namespace hexapod
