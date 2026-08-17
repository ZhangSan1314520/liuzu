#include "hexapod_controller.hpp"

#include <cmath>
#include <new>

namespace hexapod {
namespace {

// 将舵机角度限制在配置允许的范围内。
float clampFloat(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

// 把角度换成 -PI 到 PI 之间的等效角度。
float wrapRadians(float angle)
{
    while (angle > kPi) angle -= 2.0F * kPi;
    while (angle < -kPi) angle += 2.0F * kPi;
    return angle;
}

} // namespace

// 创建默认机构参数；实机腿方向或零位不同时，应从这里的配置开始调整。
HexapodConfig makeDefaultConfig()
{
    HexapodConfig config;

    // 机身尺寸，坐标原点位于机身中心，单位为毫米。
    constexpr float chassis_length = 162.2F;
    constexpr float chassis_width = 161.5F;
    constexpr float chassis_front_width = 93.3F;

    // 六条腿默认朝向，数组顺序对应腿号 0 到 5。
    const float hip_yaw[kLegCount] = {
        kPi / 4.0F, 0.0F, -kPi / 4.0F,
        3.0F * kPi / 4.0F, kPi, -3.0F * kPi / 4.0F,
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

        // 保存舵机安装后的机械零位，机构角会先减去这些值再发送。
        config.legs[leg].servo_zero_rad[0] = hip_yaw[leg];
        config.legs[leg].servo_zero_rad[1] = kPi / 2.0F;
        config.legs[leg].servo_zero_rad[2] = -2.0F * kPi / 9.0F;
    }
    return config;
}

// 项目使用的全局六足控制器，底层连接现有舵机管理器。
HexapodController g_hexapod_controller(g_servo_mgr);

// 创建控制器，加载默认配置并创建步态模块。
HexapodController::HexapodController(Servo_Manager& servo_manager)
    : servo_manager_(servo_manager), config_(makeDefaultConfig()), gait_(config_)
{
}

// 计算默认站立位置；调用前应先完成舵机管理器初始化。
bool HexapodController::init()
{
    command_ = {};
    initialized_ = gait_.init();
    return initialized_;
}

// 保存运动命令并交给步态模块。
void HexapodController::setCommand(const MotionCommand& command)
{
    command_ = command;
    gait_.setCommand(command_);
}

// 清零运动命令；下一次 update() 才会发送站立目标。
void HexapodController::stop()
{
    setCommand({});
}

// 设置机身相对默认位置的前后、左右和高度偏移。
void HexapodController::setBodyPosition(const Position3f& body_position_mm)
{
    gait_.setBodyPosition(body_position_mm);
}

// 替换机构配置；更换配置后必须再次调用 init()。
void HexapodController::setConfig(const HexapodConfig& config)
{
    config_ = config;

    // gait_ 内部保存了 config_ 的引用，因此需要在原位置重新创建。
    gait_.~TripodGait();
    new (&gait_) TripodGait(config_);
    initialized_ = false;
}

// 将机构关节角换算成舵机需要的角度值。
bool HexapodController::convertToServoTargets()
{
    constexpr float radians_to_degrees = 180.0F / kPi;

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        for (uint8_t joint = 0U; joint < kJointCount; ++joint) {
            // 先减机械零位，再根据安装方向决定正负。
            float servo_angle = joint_targets_[leg].value[joint] -
                                config_.legs[leg].servo_zero_rad[joint];
            servo_angle = wrapRadians(servo_angle) *
                          config_.legs[leg].servo_direction[joint];

            const float angle_deg = servo_angle * radians_to_degrees;
            if (!std::isfinite(angle_deg)) return false;

            // 最后按每个关节的安全范围限制输出。
            servo_targets_deg_[leg][joint] = clampFloat(
                angle_deg,
                config_.legs[leg].servo_min_deg[joint],
                config_.legs[leg].servo_max_deg[joint]);
        }
    }
    return true;
}

// 把六条腿的角度目标交给 Servo_Manager 发送。
bool HexapodController::sendServoTargets(uint16_t move_time_ms)
{
    bool success = true;
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        if (!servo_manager_.move_leg(leg, servo_targets_deg_[leg], move_time_ms)) success = false;
    }
    return success;
}

// 执行一次完整控制：生成步态、换算舵机角度、发送六条腿目标。
ControlStatus HexapodController::update(float dt_seconds)
{
    if (!initialized_) return ControlStatus::NotInitialized;
    if (!std::isfinite(dt_seconds) || dt_seconds <= 0.0F) return ControlStatus::InvalidArgument;

    uint16_t move_time_ms = 0U;
    if (!gait_.update(dt_seconds, joint_targets_, move_time_ms)) return ControlStatus::KinematicsError;
    if (!convertToServoTargets()) return ControlStatus::KinematicsError;
    if (!sendServoTargets(move_time_ms)) return ControlStatus::ServoError;
    return ControlStatus::Ok;
}

// 停止行走，并在指定时间内移动到站立姿态。
ControlStatus HexapodController::stand(uint16_t move_time_ms)
{
    if (!initialized_) return ControlStatus::NotInitialized;
    stop();

    // 这里只借用步态模块生成站立角度，实际发送时间使用调用参数。
    uint16_t unused_time_ms = 0U;
    if (!gait_.update(0.02F, joint_targets_, unused_time_ms)) return ControlStatus::KinematicsError;
    if (!convertToServoTargets()) return ControlStatus::KinematicsError;
    if (!sendServoTargets(move_time_ms)) return ControlStatus::ServoError;
    return ControlStatus::Ok;
}

// 返回当前配置，只允许读取；修改配置请使用 setConfig()。
const HexapodConfig& HexapodController::config() const
{
    return config_;
}

// 返回最近一次计算出的六条腿机构角。
const JointAngles* HexapodController::jointTargets() const
{
    return joint_targets_;
}

// 返回最近一次换算出的 6×3 舵机角度。
const float (*HexapodController::servoTargetsDeg() const)[kJointCount]
{
    return servo_targets_deg_;
}

// 返回最近一次计算出的六个足端位置。
const Position3f* HexapodController::footTargets() const
{
    return gait_.footTargets();
}

// 返回当前完整步态周期，单位为毫秒。
float HexapodController::gaitPeriodMs() const
{
    return gait_.gaitPeriodMs();
}

} // namespace hexapod
