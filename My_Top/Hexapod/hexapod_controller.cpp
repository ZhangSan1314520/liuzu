#include "hexapod_controller.hpp"

#include <cmath>
#include <new>

namespace hexapod {
namespace {

/**
 * @brief 将舵机目标限制到配置允许范围。
 *
 * 该限幅是下发前的最后一道保护，避免机构角换算后超过 LX224 的
 * -120°~120°协议范围。它不能替代正确的机械零位和关节工作空间配置。
 */
float clampFloat(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

/**
 * @brief 将弧度角归一化到 [-PI, PI]。
 *
 * atan2 输出位于 [-PI, PI]，但减去不同腿的安装零位后可能出现接近 ±2PI
 * 的等价角。归一化可把例如腿 4 的 -360° 等价值还原为舵机的 0°附近。
 */
float wrapRadians(float angle)
{
    while (angle > kPi) angle -= 2.0F * kPi;
    while (angle < -kPi) angle += 2.0F * kPi;
    return angle;
}

} // namespace

/**
 * @brief 创建与参考项目一致的完整默认配置。
 *
 * 这里集中保存底盘尺寸、六个髋关节安装点、默认朝向和舵机机械零位。
 * 后续实机若发现腿编号、方向或零位不同，应修改返回的配置副本，而不是
 * 修改运动学或步态计算代码。
 */
HexapodConfig makeDefaultConfig()
{
    HexapodConfig config;

    // 底盘尺寸沿用参考项目，坐标原点位于机身几何中心，单位均为毫米。
    constexpr float chassis_length = 162.2F;                  // 前后方向两个安装点的间距
    constexpr float chassis_width = 161.5F;                   // 左右中腿安装点的间距
    constexpr float chassis_front_width = 93.3F;              // 左右前腿/后腿安装点的横向间距

    // 六条腿默认髋关节朝向，顺序必须与 Servo_Manager 的 leg_id=0~5 一致。
    const float hip_yaw[kLegCount] = {
        kPi / 4.0F, 0.0F, -kPi / 4.0F,
        3.0F * kPi / 4.0F, kPi, -3.0F * kPi / 4.0F,
    };

    // 每个髋关节安装点相对机身中心的位置；Z=0 表示都位于机身基准平面。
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

        // 舵机零位沿用原项目 leg_offset：髋关节按每腿朝向，膝关节 90°，踝关节 -40°。
        config.legs[leg].servo_zero_rad[0] = hip_yaw[leg];
        config.legs[leg].servo_zero_rad[1] = kPi / 2.0F;
        config.legs[leg].servo_zero_rad[2] = -2.0F * kPi / 9.0F;
    }
    return config;
}

// 全局控制器只绑定现有全局舵机管理器；构造阶段不会发送任何舵机命令。
HexapodController g_hexapod_controller(g_servo_mgr);

/**
 * @brief 构造控制器并建立 config_、gait_ 的引用关系。
 *
 * 成员初始化顺序按照类中声明顺序执行：先保存 Servo_Manager，再创建默认
 * config_，最后让 gait_ 引用该 config_。
 */
HexapodController::HexapodController(Servo_Manager& servo_manager)
    : servo_manager_(servo_manager), config_(makeDefaultConfig()), gait_(config_)
{
}

/**
 * @brief 初始化六条腿的默认足端坐标。
 *
 * 本函数不负责初始化 UART 和 Servo_Manager；系统初始化任务应先完成
 * g_servo_mgr.init()，再调用本函数。
 */
bool HexapodController::init()
{
    command_ = {};                                            // 上电默认禁止运动
    initialized_ = gait_.init();                              // 正运动学生成六个默认站立点
    return initialized_;
}

/**
 * @brief 保存并向步态生成器传递运动命令。
 *
 * TripodGait::setCommand() 会执行最终限幅，因此外部即使传入过大值也不会
 * 直接进入轨迹公式。
 */
void HexapodController::setCommand(const MotionCommand& command)
{
    command_ = command;
    gait_.setCommand(command_);
}

/**
 * @brief 清零运动命令但不立即访问舵机。
 *
 * 这样可避免 stop() 在任意上下文中产生阻塞式 UART 发送。控制任务下一次
 * 调用 update() 时会计算并发送默认站立目标。
 */
void HexapodController::stop()
{
    setCommand({});
}

/**
 * @brief 把机身平移要求传给足端轨迹层。
 *
 * 这里只调整站立中心坐标，不引入 MPU 姿态补偿，也不直接改变舵机角。
 */
void HexapodController::setBodyPosition(const Position3f& body_position_mm)
{
    gait_.setBodyPosition(body_position_mm);
}

/**
 * @brief 替换配置并重建引用该配置的 TripodGait。
 *
 * TripodGait 内部含有 config_ 的引用成员，普通赋值无法让引用重新绑定，
 * 因此先显式析构，再使用定位 new 在原地址重新构造。对象地址不变，上层
 * 保存的 HexapodController 指针仍然有效。
 */
void HexapodController::setConfig(const HexapodConfig& config)
{
    config_ = config;
    gait_.~TripodGait();
    new (&gait_) TripodGait(config_);
    initialized_ = false;                                    // 新配置必须重新计算默认足端坐标
}

/**
 * @brief 将六腿机构角转换为 Servo_Manager 所需的角度制目标。
 *
 * 每个关节依次执行：
 * 1. 减去该腿机械零位；
 * 2. 折算到 [-PI, PI] 的等价角；
 * 3. 乘以舵机安装方向 +1 或 -1；
 * 4. 弧度转角度；
 * 5. 按每个舵机的安全范围限幅。
 */
bool HexapodController::convertToServoTargets()
{
    constexpr float radians_to_degrees = 180.0F / kPi;

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        for (uint8_t joint = 0U; joint < kJointCount; ++joint) {
            // 机构角减机械零位后，0 表示该舵机安装时定义的中心位置。
            float servo_angle = joint_targets_[leg].value[joint] -
                                config_.legs[leg].servo_zero_rad[joint];

            // wrap 先消除跨越 ±PI 的等价角，再根据安装方式确定正负方向。
            servo_angle = wrapRadians(servo_angle) *
                          config_.legs[leg].servo_direction[joint];
            const float angle_deg = servo_angle * radians_to_degrees;
            if (!std::isfinite(angle_deg)) return false;

            // 对每条腿、每个关节分别限幅，方便实机后按机械结构缩小范围。
            servo_targets_deg_[leg][joint] = clampFloat(
                angle_deg,
                config_.legs[leg].servo_min_deg[joint],
                config_.legs[leg].servo_max_deg[joint]);
        }
    }
    return true;
}

/**
 * @brief 把已转换的 6×3 角度目标发送到现有舵机管理器。
 *
 * 当前 Servo_Manager::move_leg() 会依次发送一条腿的三个舵机。即使其中
 * 一条腿发送失败，函数仍继续尝试其余腿，最后统一返回失败，避免后续腿
 * 因前面一次通信异常而完全收不到目标。
 */
bool HexapodController::sendServoTargets(uint16_t move_time_ms)
{
    bool success = true;
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        if (!servo_manager_.move_leg(leg, servo_targets_deg_[leg], move_time_ms)) success = false;
    }
    return success;
}

/**
 * @brief 完成一个实时控制周期。
 *
 * 本函数是正常行走时的主入口，严格按“轨迹/逆解 → 舵机角转换 → 通信发送”
 * 顺序执行。任一计算阶段失败都不会继续向舵机发送本周期的不完整目标。
 */
ControlStatus HexapodController::update(float dt_seconds)
{
    if (!initialized_) return ControlStatus::NotInitialized;
    if (!std::isfinite(dt_seconds) || dt_seconds <= 0.0F) return ControlStatus::InvalidArgument;

    // 步态层按照真实 dt 推进相位，并一次性计算六条腿的机构角。
    uint16_t move_time_ms = 0U;
    if (!gait_.update(dt_seconds, joint_targets_, move_time_ms)) return ControlStatus::KinematicsError;

    // 所有腿逆解成功后，再统一进行零位、方向、单位和限位转换。
    if (!convertToServoTargets()) return ControlStatus::KinematicsError;

    // 只有完整目标有效时才进入底层舵机通信。
    if (!sendServoTargets(move_time_ms)) return ControlStatus::ServoError;
    return ControlStatus::Ok;
}

/**
 * @brief 使用指定时间移动到默认站立姿态。
 *
 * stop() 先把速度清零；随后以固定有效 dt 调用一次步态更新，使步态层输出
 * standing_feet_。unused_time_ms 是步态层的建议时间，本接口按调用者传入的
 * move_time_ms 下发，以便上电时缓慢站立。
 */
ControlStatus HexapodController::stand(uint16_t move_time_ms)
{
    if (!initialized_) return ControlStatus::NotInitialized;
    stop();

    uint16_t unused_time_ms = 0U;
    if (!gait_.update(0.02F, joint_targets_, unused_time_ms)) return ControlStatus::KinematicsError;
    if (!convertToServoTargets()) return ControlStatus::KinematicsError;
    if (!sendServoTargets(move_time_ms)) return ControlStatus::ServoError;
    return ControlStatus::Ok;
}

// 返回内部配置只读引用，供调试查看；修改配置必须通过 setConfig()。
const HexapodConfig& HexapodController::config() const
{
    return config_;
}

// 返回最近一次六腿机构角数组，数组由控制器持有，调用者不得释放。
const JointAngles* HexapodController::jointTargets() const
{
    return joint_targets_;
}

// 返回最近一次 6×3 舵机角度制目标，第一维为腿号，第二维为关节号。
const float (*HexapodController::servoTargetsDeg() const)[kJointCount]
{
    return servo_targets_deg_;
}

// 转发步态层最近一次足端目标，位置单位为毫米。
const Position3f* HexapodController::footTargets() const
{
    return gait_.footTargets();
}

// 转发当前命令计算出的完整步态周期，便于调试速度变化。
float HexapodController::gaitPeriodMs() const
{
    return gait_.gaitPeriodMs();
}

} // namespace hexapod
