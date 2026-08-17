#include "tripod_gait.hpp"

#include <algorithm>
#include <cmath>

namespace hexapod {
namespace {

// 小于该值的命令按静止处理，避免浮点误差导致腿轻微抖动。
constexpr float kCommandEpsilon = 1.0e-4F;

// 计算中使用的最小非零值，避免出现除以零。
constexpr float kCalculationEpsilon = 1.0e-3F;

// 将数值限制在允许范围内。
float clampFloat(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

// 将步态进度限制在 0 到 1 之间，并允许循环运行。
float wrapPhase(float phase)
{
    while (phase >= 1.0F) phase -= 1.0F;
    while (phase < 0.0F) phase += 1.0F;
    return phase;
}

} // namespace

// 保存配置，并把同一份配置交给单腿角度计算模块。
TripodGait::TripodGait(const HexapodConfig& config)
    : config_(config), kinematics_(config), gait_period_ms_(config.nominal_period_ms)
{
}

// 根据默认站立角度，算出六条腿的初始足端位置。
bool TripodGait::init()
{
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        JointAngles stand_angles;
        stand_angles.value[0] = config_.legs[leg].stand_hip_yaw_rad;
        stand_angles.value[1] = config_.stand_joint2_rad;
        stand_angles.value[2] = config_.stand_joint3_rad;

        default_feet_[leg] = kinematics_.forward(stand_angles);
        standing_feet_[leg] = default_feet_[leg];
        foot_targets_[leg] = default_feet_[leg];
    }

    phase_ = 0.0F;
    initialized_ = true;
    return true;
}

// 清除运动状态，恢复默认站立位置；本函数不会发送舵机命令。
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

// 保存前后、左右和转向命令，并限制输入大小。
void TripodGait::setCommand(const MotionCommand& command)
{
    command_.vx = clampFloat(command.vx, -config_.max_command, config_.max_command);
    command_.vy = clampFloat(command.vy, -config_.max_command, config_.max_command);
    command_.yaw = clampFloat(command.yaw, -config_.max_command, config_.max_command);
}

// 移动机身时，反向移动六个足端的站立位置，使脚尽量保持在原地。
void TripodGait::setBodyPosition(const Position3f& body_position_mm)
{
    body_position_mm_ = body_position_mm;
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        standing_feet_[leg].x = default_feet_[leg].x - body_position_mm_.x;
        standing_feet_[leg].y = default_feet_[leg].y - body_position_mm_.y;
        standing_feet_[leg].z = default_feet_[leg].z - body_position_mm_.z;
    }
}

// 三个命令都接近零时，认为机器人需要保持站立。
bool TripodGait::commandIsZero() const
{
    return std::fabs(command_.vx) < kCommandEpsilon &&
           std::fabs(command_.vy) < kCommandEpsilon &&
           std::fabs(command_.yaw) < kCommandEpsilon;
}

// 根据运动命令计算转弯中心、单步大小和走完一周期需要的时间。
bool TripodGait::calculateCenterAndPace(Position3f& center,
                                        float& step_radius_mm,
                                        float& period_ms) const
{
    // 使用局部变量，计算过程不会改动已经保存的命令。
    float vx = command_.vx;
    float vy = command_.vy;
    float yaw = command_.yaw;

    // 后续公式包含除法，零值先替换成很小的非零值。
    if (std::fabs(vx) < kCalculationEpsilon) vx = kCalculationEpsilon;
    if (std::fabs(vy) < kCalculationEpsilon) vy = kCalculationEpsilon;
    if (std::fabs(yaw) < kCalculationEpsilon) yaw = kCalculationEpsilon;

    // 反向转弯时同步改变平移方向，配合后面的反向步态进度。
    if (yaw < 0.0F) {
        vx = -vx;
        vy = -vy;
    }

    // 平移越大、转向越小，转弯中心离机器人越远，轨迹越接近直线。
    const float translation = std::sqrt(vx * vx + vy * vy);
    const float center_module = config_.center_gain / yaw * translation;

    // 转弯中心位于运动方向的侧面，这里计算它的 X、Y 坐标。
    const float rotated_vx = -vy;
    const float denominator = 1.0F + (vx * vx) / (vy * vy);
    const float center_x_module = std::sqrt((center_module * center_module) / denominator);
    center.x = rotated_vx >= 0.0F ? center_x_module : -center_x_module;
    center.y = -center.x * vx / vy;
    center.z = 0.0F;

    // 命令越大，脚每一步移动得越远。
    const float speed_cube = std::fabs(vx * vx * vx +
                                       vy * vy * vy +
                                       yaw * yaw * yaw);
    const float original_step_radius = std::cbrt(speed_cube);

    // 步长达到上限后，通过缩短周期继续提高运动速度。
    step_radius_mm = std::min(original_step_radius, config_.max_step_radius_mm);
    period_ms = original_step_radius > config_.max_step_radius_mm
                    ? config_.nominal_period_ms /
                          (original_step_radius / config_.max_step_radius_mm)
                    : config_.nominal_period_ms;

    return std::isfinite(center.x) &&
           std::isfinite(center.y) &&
           std::isfinite(step_radius_mm) &&
           std::isfinite(period_ms) &&
           period_ms > 0.0F;
}

// 根据当前步态进度，生成六条腿下一时刻的足端目标位置。
bool TripodGait::calculateFootTargets(const Position3f& center, float step_radius_mm)
{
    Position3f center_to_foot[kLegCount] = {};                // 转弯中心到各足端的方向
    Position3f leg_to_center[kLegCount] = {};                 // 各髋关节到转弯中心的方向
    float foot_angle[kLegCount] = {};                         // 各足端当前方向角
    float center_distance[kLegCount] = {};                    // 各足端到转弯中心的距离
    float max_distance = 0.0F;                               // 六条腿中的最大距离

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        // 把足端位置换算到以机身中心为基准，再减去转弯中心。
        center_to_foot[leg].x = standing_feet_[leg].x +
                                config_.legs[leg].mount_position_mm.x -
                                center.x;
        center_to_foot[leg].y = standing_feet_[leg].y +
                                config_.legs[leg].mount_position_mm.y -
                                center.y;

        foot_angle[leg] = std::atan2(center_to_foot[leg].y,
                                     center_to_foot[leg].x);
        center_distance[leg] = std::sqrt(
            center_to_foot[leg].x * center_to_foot[leg].x +
            center_to_foot[leg].y * center_to_foot[leg].y);
        max_distance = std::max(max_distance, center_distance[leg]);

        // 最终足端坐标仍需换回相对本腿髋关节的坐标。
        leg_to_center[leg].x = center.x -
                               config_.legs[leg].mount_position_mm.x;
        leg_to_center[leg].y = center.y -
                               config_.legs[leg].mount_position_mm.y;
    }

    if (!std::isfinite(max_distance) || max_distance < kCalculationEpsilon) return false;

    // 将脚的移动距离换算成围绕转弯中心转动的角度。
    const float delta_angle = 2.0F * step_radius_mm / max_distance;

    // 一个完整周期分成前后两个半周期，每个半周期都重新映射到 0 到 1。
    const bool first_half = phase_ < 0.5F;
    const float half_phase = first_half
                                 ? phase_ * 2.0F
                                 : (phase_ - 0.5F) * 2.0F;

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        // 0/2/4 为 A 组，1/3/5 为 B 组，两组轮流着地和抬起。
        const bool group_a = (leg % 2U) == 0U;
        const bool stance = group_a ? first_half : !first_half;
        float angle = 0.0F;
        float lift_normalized = 0.0F;

        if (stance) {
            // 着地组向后移动脚，推动机身前进。
            angle = foot_angle[leg] +
                    delta_angle * (0.5F - half_phase);
        } else {
            // 抬起组向前收回脚，为下一次着地做准备。
            angle = foot_angle[leg] +
                    delta_angle * (-0.5F + half_phase);

            // 抬脚高度从 0 上升到最高点，再下降到 0。
            const float lift_axis = -1.0F + 2.0F * half_phase;
            lift_normalized = std::sqrt(
                std::max(0.0F, 1.0F - lift_axis * lift_axis));
        }

        foot_targets_[leg].x = leg_to_center[leg].x +
                               center_distance[leg] * std::cos(angle);
        foot_targets_[leg].y = leg_to_center[leg].y +
                               center_distance[leg] * std::sin(angle);

        // 离转弯中心越远的腿，移动距离和抬脚高度越大。
        const float radius_ratio = center_distance[leg] / max_distance;
        float lift_height = step_radius_mm *
                            radius_ratio *
                            lift_normalized;

        // 小步长时适当增加抬脚高度，减少脚尖拖地。
        if (step_radius_mm > 0.5F && step_radius_mm < config_.min_lift_radius_mm) lift_height *= 3.0F;
        foot_targets_[leg].z = standing_feet_[leg].z + lift_height;
    }
    return true;
}

// 推进一次步态，输出六条腿的关节角和本次舵机运动时间。
bool TripodGait::update(float dt_seconds,
                        JointAngles output[kLegCount],
                        uint16_t& move_time_ms)
{
    if (!initialized_ || output == nullptr || !std::isfinite(dt_seconds) || dt_seconds <= 0.0F) return false;

    // 舵机运动时间跟随控制周期，并限制在有效范围内。
    move_time_ms = static_cast<uint16_t>(
        clampFloat(dt_seconds * 1000.0F, 1.0F, 30000.0F));

    if (commandIsZero()) {
        // 静止时直接使用站立位置，不再生成行走轨迹。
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

    if (!calculateCenterAndPace(center, step_radius_mm, gait_period_ms_)) return false;

    // 根据实际经过的时间推进步态，反向转弯时反向推进。
    const float direction = command_.yaw < 0.0F ? -1.0F : 1.0F;
    phase_ = wrapPhase(
        phase_ + direction * dt_seconds * 1000.0F / gait_period_ms_);

    if (!calculateFootTargets(center, step_radius_mm)) return false;

    // 将六个足端位置分别换算成三个关节角。
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        if (!kinematics_.inverse(foot_targets_[leg], output[leg])) return false;
    }
    return true;
}

// 返回最近一次计算出的六个足端目标，只允许读取。
const Position3f* TripodGait::footTargets() const
{
    return foot_targets_;
}

// 返回当前完整步态周期，单位为毫秒。
float TripodGait::gaitPeriodMs() const
{
    return gait_period_ms_;
}

} // namespace hexapod
