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
        config.legs[leg].servo_zero_rad[0] = hip_yaw[leg]; //第一关节
        config.legs[leg].servo_zero_rad[1] = kPi / 2.0F; //第二关节 90°
        config.legs[leg].servo_zero_rad[2] = -2.0F * kPi / 9.0F; //第三关节 -40°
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
    if (!configIsValid(config_)) return false; //检查机械尺寸、步态参数和每个舵机配置是否有效

    Position3f neutral_feet[kLegCount] = {};
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        JointAngles stand_angles;
        stand_angles.value[0] = config_.legs[leg].stand_hip_yaw_rad;
        stand_angles.value[1] = config_.stand_joint2_rad;
        stand_angles.value[2] = config_.stand_joint3_rad;
        neutral_feet[leg] = kinematics_.forward(stand_angles);// 正运动学计算默认站立的末端坐标
        if (!positionIsFinite(neutral_feet[leg])) return false;
    }

    if (!gait_.init(neutral_feet)) return false;

    JointAngles joints[kLegCount] = {};
    float servos[kLegCount][kJointCount] = {};
    if (!solveFootTargets(gait_.footTargets(), joints)) return false; // 逆运动学求解机构角
    if (!convertToServoTargets(joints, servos)) return false; //根据机构角计算舵机角°

    commitTargets(joints, servos);  //把输入的机构角和舵机角转存到类的成员变量
    initialized_ = true;  // 配置合法和默认站立目标已算好
    return true;
}

//设置机器人目标命令 运动指令
bool HexapodController::setCommand(const MotionCommand& command)
{
    if (!initialized_ || !ready_ || faulted_) return false;
    return gait_.setCommand(command);
}

// 清零机器人目标命令 运动指令
void HexapodController::stop()
{
    if (!initialized_ || !ready_ || faulted_) return;
    gait_.setCommand({});
}

// 设置机器人机身偏移
bool HexapodController::setBodyPosition(const Position3f& body_position_mm)
{
    //gait_.moving() 判断平滑后的实际命令是否已经归零。
    if (!initialized_ || !ready_ || faulted_ || gait_.moving()) return false;
    return gait_.setBodyPosition(body_position_mm); //设置机器人机身偏移
}

//设置机器人机械和步态配置 成功后必须重新调用 init()。用新配置重算站立足端、校验
bool HexapodController::setConfig(const HexapodConfig& config)
{
    if (!configIsValid(config)) return false; //检查机械尺寸、步态参数和每个舵机配置是否有效
    config_ = config;
    initialized_ = false;
    ready_ = false;
    faulted_ = false;
    return true;
}

// 计算6条腿的逆运动学求解机构角
bool HexapodController::solveFootTargets(const Position3f feet[kLegCount],
                                         JointAngles output[kLegCount]) const
{
    if (feet == nullptr || output == nullptr) return false;

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        if (!kinematics_.inverse(feet[leg], output[leg])) return false; // 逆运动学求解机构角
    }
    return true;
}

//把逆运动学算出的 6 条腿「机构角」换成6 条腿「舵机角」（度），并做安全检查。
bool HexapodController::convertToServoTargets( //根据机构角计算舵机角°
    const JointAngles joints[kLegCount],
    float output[kLegCount][kJointCount]) const
{
    if (joints == nullptr || output == nullptr) return false;
    constexpr float radians_to_degrees = 180.0F / kPi; //弧度 → 度 的系数

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        for (uint8_t joint = 0U; joint < kJointCount; ++joint) {
            float servo_angle = joints[leg].value[joint] -
                                config_.legs[leg].servo_zero_rad[joint];//减零位
            if (!std::isfinite(servo_angle)) return false;

            servo_angle = wrapRadians(servo_angle);//把角度换算到 -PI 到 PI 的等效范围内
            servo_angle *= config_.legs[leg].servo_direction[joint];//乘安装方向
            const float angle_deg = servo_angle * radians_to_degrees;//弧度 → 度
            if (!std::isfinite(angle_deg)) return false;

            const float minimum = config_.legs[leg].servo_min_deg[joint];
            const float maximum = config_.legs[leg].servo_max_deg[joint];
            if (angle_deg < minimum - kAngleToleranceDeg || //超限检查
                angle_deg > maximum + kAngleToleranceDeg) return false;

            // 只吸收紧贴限位的浮点误差，不改变明显超限的目标。
            output[leg][joint] = clampFloat(angle_deg, minimum, maximum);
        }
    }
    return true;
}

// 把输入的机构角和舵机角转存到类的成员变量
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

// 向六条串口总线发送当前舵机角；通信失败时仍继续尝试其余腿。
bool HexapodController::sendServoTargets(uint16_t move_time_ms)
{
    bool success = true;
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        if (!servo_manager_.move_leg(leg, servo_targets_deg_[leg], move_time_ms)) success = false;// 控制一条腿运动
    }
    return success;
}

// 执行一次完整控制周期。
ControlStatus HexapodController::update(float dt_seconds)
{
    if (!initialized_) return ControlStatus::NotInitialized; // 检查是否已经调用过 init() 成功
    if (faulted_) return ControlStatus::Fault; // 检查是否在故障状态
    if (!ready_) return ControlStatus::NotReady; // 检查是否已经成功执行过 stand() 进入默认站立姿态
    if (!std::isfinite(dt_seconds) || dt_seconds <= 0.0F || 
        dt_seconds > config_.max_update_dt_seconds) return ControlStatus::InvalidArgument; // 检查输入时间是否有效
    if (!gait_.update(dt_seconds)) { // 更新步态，并计算新的足端目标
        faulted_ = true;
        return ControlStatus::KinematicsError; 
    }

    JointAngles joints[kLegCount] = {};
    float servos[kLegCount][kJointCount] = {};
    if (!solveFootTargets(gait_.footTargets(), joints)) { // 逆运动学求解机构角
        faulted_ = true;
        return ControlStatus::KinematicsError;
    }
    if (!convertToServoTargets(joints, servos)) { //根据机构角计算舵机角°
        faulted_ = true;
        return ControlStatus::JointLimitError; //机构角转换为舵机角超限
    } 

    commitTargets(joints, servos); //把输入的机构角和舵机角转存到类的成员变量
    const float requested_time_ms = clampFloat(dt_seconds * 1000.0F, 1.0F, 30000.0F);//把输入的时间转换为毫秒，并限制在 1 到 30000 范围内
    const uint16_t move_time_ms = static_cast<uint16_t>(requested_time_ms + 0.5F);//四舍五入取整
    if (!sendServoTargets(move_time_ms)) { // 向六条串口总线发送当前舵机角；通信失败时仍继续尝试其余腿。
        faulted_ = true;
        return ControlStatus::ServoError; //舵机发送失败
    }
    return ControlStatus::Ok;
}

// 清除命令和机身偏移，并以指定的时间进入默认站立姿态。
ControlStatus HexapodController::stand(uint16_t move_time_ms)
{
    if (!initialized_) return ControlStatus::NotInitialized; // 检查是否已经调用过 init() 成功
    gait_.reset(); //复位所有命令和机身偏移，并生成加入机身偏移后的默认站立足端。

    JointAngles joints[kLegCount] = {};
    float servos[kLegCount][kJointCount] = {};
    if (!solveFootTargets(gait_.footTargets(), joints)) { // 逆运动学求解机构角
        ready_ = false;
        faulted_ = true;
        return ControlStatus::KinematicsError;
    }
    if (!convertToServoTargets(joints, servos)) { //根据机构角计算舵机角°
        ready_ = false;
        faulted_ = true;
        return ControlStatus::JointLimitError; //机构角转换为舵机角超限
    }

    commitTargets(joints, servos); //把输入的机构角和舵机角转存到类的成员变量
    if (!sendServoTargets(move_time_ms)) { // 向六条串口总线发送当前舵机角；通信失败时仍继续尝试其余腿。
        ready_ = false;
        faulted_ = true;
        return ControlStatus::ServoError;
    }
    ready_ = true; //成功进入默认站立姿态 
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

// 返回步态层最近一次生成的足端目标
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
//true表示平滑命令仍在运动，false表示平滑命令已经完成。
bool HexapodController::moving() const
{
    return gait_.moving();
}

} // namespace hexapod
