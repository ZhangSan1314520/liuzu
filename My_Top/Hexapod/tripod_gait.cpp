#include "tripod_gait.hpp"

#include <algorithm>
#include <cmath>

namespace hexapod {
namespace {

// 命令小于该值时视为零，避免浮点噪声让机器人在静止时仍缓慢走动。
constexpr float kCommandEpsilon = 1.0e-4F;

// 参考算法包含速度除法，计算前使用该非零小量代替严格的零。
constexpr float kCalculationEpsilon = 1.0e-3F;

/**
 * @brief 将输入限制到指定闭区间。
 *
 * 步态层主要用它限制运动命令和舵机建议时间，避免外部异常参数直接进入
 * 圆心、步幅和相位计算。
 */
float clampFloat(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

/**
 * @brief 将归一化步态相位循环限制在 [0, 1)。
 *
 * 相位超过 1 表示进入下一周期；相位小于 0 表示负 yaw 命令下反向推进。
 * 使用循环而非一次 if，可处理任务卡顿后 dt 大于一个完整周期的情况。
 */
float wrapPhase(float phase)
{
    while (phase >= 1.0F) phase -= 1.0F;
    while (phase < 0.0F) phase += 1.0F;
    return phase;
}

} // namespace

/**
 * @brief 绑定机构配置并构造单腿运动学对象。
 *
 * gait_period_ms_ 初始使用低速默认周期；真正运动后会根据当前命令更新。
 */
TripodGait::TripodGait(const HexapodConfig& config)
    : config_(config), kinematics_(config), gait_period_ms_(config.nominal_period_ms)
{
}

/**
 * @brief 由默认站立关节角生成六条腿的默认足端坐标。
 *
 * 六条腿的 L1/L2/L3 尺寸相同，但髋关节水平朝向不同，因此需要逐腿调用
 * 正运动学。得到的 default_feet_ 是后续机身平移和步态轨迹的基准中心。
 */
bool TripodGait::init()
{
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        JointAngles stand_angles;
        stand_angles.value[0] = config_.legs[leg].stand_hip_yaw_rad;
        stand_angles.value[1] = config_.stand_joint2_rad;
        stand_angles.value[2] = config_.stand_joint3_rad;

        // default、standing、target 初始相同，表示机器人静止在默认站立姿态。
        default_feet_[leg] = kinematics_.forward(stand_angles);
        standing_feet_[leg] = default_feet_[leg];
        foot_targets_[leg] = default_feet_[leg];
    }

    phase_ = 0.0F;
    initialized_ = true;
    return true;
}

/**
 * @brief 恢复初始化后的静止状态。
 *
 * reset() 不重新计算正运动学，只清除运行时状态，因此要求 init() 已经
 * 生成过 default_feet_。该函数也不会向舵机发送命令。
 */
void TripodGait::reset()
{
    phase_ = 0.0F;
    command_ = {};
    body_position_mm_ = {};
    gait_period_ms_ = config_.nominal_period_ms;

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        standing_feet_[leg] = default_feet_[leg];
        foot_targets_[leg] = default_feet_[leg];
    }
}

/**
 * @brief 保存经过限幅的运动命令。
 *
 * 三个分量分别限幅，防止过大输入让三次方速度计算溢出，或让步态周期
 * 缩短到当前舵机通信无法跟随的程度。
 */
void TripodGait::setCommand(const MotionCommand& command)
{
    command_.vx = clampFloat(command.vx, -config_.max_command, config_.max_command);
    command_.vy = clampFloat(command.vy, -config_.max_command, config_.max_command);
    command_.yaw = clampFloat(command.yaw, -config_.max_command, config_.max_command);
}

/**
 * @brief 根据机身平移量重新计算六条腿的站立中心。
 *
 * 足端在世界坐标中保持不动而机身向 +X 移动时，从机身坐标系观察，
 * 足端相对髋关节应向 -X 移动，因此这里使用 default - body_position。
 * 该接口只处理平移，不处理 roll、pitch、yaw 姿态旋转。
 */
void TripodGait::setBodyPosition(const Position3f& body_position_mm)
{
    body_position_mm_ = body_position_mm;
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        standing_feet_[leg].x = default_feet_[leg].x - body_position_mm_.x;
        standing_feet_[leg].y = default_feet_[leg].y - body_position_mm_.y;
        standing_feet_[leg].z = default_feet_[leg].z - body_position_mm_.z;
    }
}

/**
 * @brief 判断当前命令是否处于静止死区。
 *
 * 使用绝对值和小阈值，而不是与 0 直接比较，避免上层滤波残留的小数值
 * 使机器人无法进入稳定站立分支。
 */
bool TripodGait::commandIsZero() const
{
    return std::fabs(command_.vx) < kCommandEpsilon &&
           std::fabs(command_.vy) < kCommandEpsilon &&
           std::fabs(command_.yaw) < kCommandEpsilon;
}

/**
 * @brief 计算原参考算法中的瞬时转动圆心、步幅和周期。
 *
 * 设计思路：
 * - 平移命令决定运动切线方向；
 * - yaw 决定转弯方向和圆心远近；
 * - yaw 接近零时圆心非常远，足端圆弧近似直线；
 * - vx、vy 接近零而 yaw 较大时圆心接近机身中心，形成原地旋转。
 *
 * 这套输入是参考项目的经验尺度，并非严格物理速度模型，因此函数保留
 * center_gain 和三次方合成速度公式，以保持原步态表现。
 */
bool TripodGait::calculateCenterAndPace(Position3f& center,
                                        float& step_radius_mm,
                                        float& period_ms) const
{
    // 使用局部副本，纯计算过程不能反向修改上层保存的用户命令。
    float vx = command_.vx;
    float vy = command_.vy;
    float yaw = command_.yaw;

    // 圆心公式包含除法；用极小非零值覆盖纯 X、纯 Y、纯旋转等特殊情况。
    if (std::fabs(vx) < kCalculationEpsilon) vx = kCalculationEpsilon;
    if (std::fabs(vy) < kCalculationEpsilon) vy = kCalculationEpsilon;
    if (std::fabs(yaw) < kCalculationEpsilon) yaw = kCalculationEpsilon;

    // 参考算法通过翻转平移方向配合反向相位，实现负 yaw 的相反转向轨迹。
    if (yaw < 0.0F) {
        vx = -vx;
        vy = -vy;
    }

    // 平移命令模长决定圆心距离：转动越弱、平移越强，圆心离机器人越远。
    const float translation = std::sqrt(vx * vx + vy * vy);
    const float center_module = config_.center_gain / yaw * translation;

    // 将速度方向旋转 90°得到圆心所在侧，再由圆心模长分解出 X、Y。
    const float rotated_vx = -vy;
    const float denominator = 1.0F + (vx * vx) / (vy * vy);
    const float center_x_module = std::sqrt((center_module * center_module) / denominator);
    center.x = rotated_vx >= 0.0F ? center_x_module : -center_x_module;
    center.y = -center.x * vx / vy;
    center.z = 0.0F;                                         // 转弯圆心只存在于机身水平面

    // 保留参考项目的三次方合成方式，将命令强度映射成足端步幅。
    const float speed_cube = std::fabs(vx * vx * vx +
                                       vy * vy * vy +
                                       yaw * yaw * yaw);
    const float original_step_radius = std::cbrt(speed_cube);

    // 足端实际步幅不超过机械允许值，超过部分通过缩短周期继续体现速度变化。
    step_radius_mm = std::min(original_step_radius, config_.max_step_radius_mm);
    period_ms = original_step_radius > config_.max_step_radius_mm
                    ? config_.nominal_period_ms /
                          (original_step_radius / config_.max_step_radius_mm)
                    : config_.nominal_period_ms;

    // 任一结果非法都会使后续三角函数和逆运动学失效，因此在此统一拦截。
    return std::isfinite(center.x) &&
           std::isfinite(center.y) &&
           std::isfinite(step_radius_mm) &&
           std::isfinite(period_ms) &&
           period_ms > 0.0F;
}

/**
 * @brief 根据瞬时转动圆心和当前相位生成六条腿的足端目标。
 *
 * 每条腿的轨迹围绕同一个机身转动圆心，但不同腿到圆心的距离不同：
 * - 离圆心近的腿步长较小；
 * - 离圆心远的腿步长较大；
 * - 所有腿使用相同转角，从而使机身整体围绕同一圆心运动。
 *
 * A 组腿号为 0/2/4，B 组腿号为 1/3/5，两组相差半个周期。
 */
bool TripodGait::calculateFootTargets(const Position3f& center, float step_radius_mm)
{
    Position3f center_to_foot[kLegCount] = {};                // 圆心到各足端站立点的向量
    Position3f leg_to_center[kLegCount] = {};                 // 各髋关节到圆心的向量
    float foot_angle[kLegCount] = {};                         // 圆心到足端向量的初始极角
    float center_distance[kLegCount] = {};                    // 各足端到圆心的水平距离
    float max_distance = 0.0F;                               // 六条腿中最大的圆心半径

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        // standing_feet_ 是足端相对髋关节的坐标，加 mount 后转成机身中心坐标。
        center_to_foot[leg].x = standing_feet_[leg].x +
                                config_.legs[leg].mount_position_mm.x -
                                center.x;
        center_to_foot[leg].y = standing_feet_[leg].y +
                                config_.legs[leg].mount_position_mm.y -
                                center.y;

        // 极角和半径用于后续在圆周上前后移动当前足端。
        foot_angle[leg] = std::atan2(center_to_foot[leg].y,
                                     center_to_foot[leg].x);
        center_distance[leg] = std::sqrt(
            center_to_foot[leg].x * center_to_foot[leg].x +
            center_to_foot[leg].y * center_to_foot[leg].y);
        max_distance = std::max(max_distance, center_distance[leg]);

        // 生成足端相对髋关节坐标时，需要以“髋关节到圆心”为圆弧平移项。
        leg_to_center[leg].x = center.x -
                               config_.legs[leg].mount_position_mm.x;
        leg_to_center[leg].y = center.y -
                               config_.legs[leg].mount_position_mm.y;
    }

    // 半径为零时无法定义圆周轨迹和半径比例，直接返回错误。
    if (!std::isfinite(max_distance) || max_distance < kCalculationEpsilon) return false;

    // 最大半径腿的弧长约为 2*step_radius，因此转角 = 弧长/圆周半径。
    // 其他腿使用相同 delta_angle，其弧长会自然按 center_distance 成比例变化。
    const float delta_angle = 2.0F * step_radius_mm / max_distance;

    // 完整相位拆成两个半周期，再把当前半周期映射到 0~1。
    const bool first_half = phase_ < 0.5F;
    const float half_phase = first_half
                                 ? phase_ * 2.0F
                                 : (phase_ - 0.5F) * 2.0F;

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        const bool group_a = (leg % 2U) == 0U;                // 偶数腿 0/2/4 属于 A 组
        const bool stance = group_a ? first_half : !first_half;
        float angle = 0.0F;
        float lift_normalized = 0.0F;

        if (stance) {
            // 支撑相：足端贴地，从 +delta/2 向 -delta/2 运动，推动机身前进。
            angle = foot_angle[leg] +
                    delta_angle * (0.5F - half_phase);
        } else {
            // 摆动相：足端从 -delta/2 返回 +delta/2，准备下一次落脚。
            angle = foot_angle[leg] +
                    delta_angle * (-0.5F + half_phase);

            // 将半周期映射到 [-1,1]，sqrt(1-x²) 形成首尾高度为 0 的上半圆。
            const float lift_axis = -1.0F + 2.0F * half_phase;
            lift_normalized = std::sqrt(
                std::max(0.0F, 1.0F - lift_axis * lift_axis));
        }

        // 圆心平移项加极坐标圆周点，结果重新回到“足端相对本腿髋关节”坐标系。
        foot_targets_[leg].x = leg_to_center[leg].x +
                               center_distance[leg] * std::cos(angle);
        foot_targets_[leg].y = leg_to_center[leg].y +
                               center_distance[leg] * std::sin(angle);

        // 抬脚高度随该腿圆周半径比例缩放，保证内外侧腿的轨迹协调。
        const float radius_ratio = center_distance[leg] / max_distance;
        float lift_height = step_radius_mm *
                            radius_ratio *
                            lift_normalized;

        // 原算法在很小步幅下将抬脚高度放大 3 倍，避免足端几乎不离地而拖行。
        if (step_radius_mm > 0.5F && step_radius_mm < config_.min_lift_radius_mm) lift_height *= 3.0F;
        foot_targets_[leg].z = standing_feet_[leg].z + lift_height;
    }
    return true;
}

/**
 * @brief 推进一次步态并完成六条腿逆运动学。
 *
 * 静止命令直接输出 standing_feet_，运动命令则依次执行：
 * 1. 计算圆心、步幅和周期；
 * 2. 使用真实 dt 推进归一化相位；
 * 3. 生成六个足端目标；
 * 4. 将六个足端坐标分别转换为三个机构角。
 *
 * 只有六条腿全部有解时才返回 true，避免控制器下发部分有效、部分无效目标。
 */
bool TripodGait::update(float dt_seconds,
                        JointAngles output[kLegCount],
                        uint16_t& move_time_ms)
{
    // 未初始化、空输出数组或非法 dt 都不能进入轨迹和逆运动学计算。
    if (!initialized_ || output == nullptr || !std::isfinite(dt_seconds) || dt_seconds <= 0.0F) return false;

    // 舵机运动时间与任务周期一致，并限制到 LX224 协议支持的合理范围。
    move_time_ms = static_cast<uint16_t>(
        clampFloat(dt_seconds * 1000.0F, 1.0F, 30000.0F));

    if (commandIsZero()) {
        // 静止时相位回到周期起点，并直接求站立中心逆解，不生成微小圆弧。
        phase_ = 0.0F;
        gait_period_ms_ = config_.nominal_period_ms;
        for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
            foot_targets_[leg] = standing_feet_[leg];
            if (!kinematics_.inverse(foot_targets_[leg], output[leg])) return false;
        }
        return true;
    }

    Position3f center;
    float step_radius_mm = 0.0F;

    // 当前命令先决定整机转动几何和速度，再用这些结果生成六腿轨迹。
    if (!calculateCenterAndPace(center, step_radius_mm, gait_period_ms_)) return false;

    // 原项目用回合索引增减表示转向；这里用 dt/period 保持与真实时间同步。
    const float direction = command_.yaw < 0.0F ? -1.0F : 1.0F;
    phase_ = wrapPhase(
        phase_ + direction * dt_seconds * 1000.0F / gait_period_ms_);

    if (!calculateFootTargets(center, step_radius_mm)) return false;

    // 足端轨迹只是几何目标，必须逐腿逆解后才能交给控制器做舵机零位转换。
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        if (!kinematics_.inverse(foot_targets_[leg], output[leg])) return false;
    }
    return true;
}

// 返回内部足端目标数组，顺序为腿 0~5，调用者只能读取。
const Position3f* TripodGait::footTargets() const
{
    return foot_targets_;
}

// 返回最近一次运动命令计算出的完整步态周期，单位为毫秒。
float TripodGait::gaitPeriodMs() const
{
    return gait_period_ms_;
}

} // namespace hexapod
