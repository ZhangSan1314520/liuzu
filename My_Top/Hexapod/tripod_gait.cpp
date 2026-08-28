#include "tripod_gait.hpp"

#include <algorithm>
#include <cmath>

namespace hexapod {
namespace {

// 当前命令小于该值时认为已经完全停止。
constexpr float kCommandEpsilon = 1.0e-5F;

// A组为0/2/4，B组为1/3/5，两组相差半个周期。
constexpr float kLegPhaseOffset[kLegCount] = {
    0.0F, 0.5F, 0.0F, 0.5F, 0.0F, 0.5F,
};
static_assert(kLegCount == 6U, "三脚分组只适用于六条腿");

// 将数值限制在指定范围。
float clampFloat(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

// 检查三维坐标是否全部有效。
bool positionIsFinite(const Position3f& position)
{
    return std::isfinite(position.x) &&
           std::isfinite(position.y) &&
           std::isfinite(position.z);
}

// 步态类单独使用时也必须拒绝会造成除零或无效轨迹的配置。
bool gaitParametersAreValid(const HexapodConfig& config)
{
    return std::isfinite(config.max_stride_mm) &&
           config.max_stride_mm > 0.0F &&
           std::isfinite(config.max_yaw_step_rad) &&
           config.max_yaw_step_rad >= 0.0F &&
           config.max_yaw_step_rad <= kPi &&
           std::isfinite(config.step_height_mm) &&
           config.step_height_mm >= 0.0F &&
           std::isfinite(config.gait_period_ms) &&
           config.gait_period_ms > 0.0F &&
           std::isfinite(config.stance_ratio) &&
           config.stance_ratio >= 0.5F &&
           config.stance_ratio <= 0.90F &&
           std::isfinite(config.command_deadband) &&
           config.command_deadband >= 0.0F &&
           config.command_deadband < 1.0F &&
           std::isfinite(config.command_slew_per_second) &&
           config.command_slew_per_second > 0.0F &&
           std::isfinite(config.max_update_dt_seconds) &&
           config.max_update_dt_seconds > 0.0F;
}

// 将任意有限相位转换到 0 到 1 的循环范围。
float wrapPhase(float phase)
{
    return phase - std::floor(phase);
}

// 让当前值最多移动 max_delta，避免启动和停止时产生角度突变。
float moveToward(float current, float target, float max_delta)
{
    const float difference = target - current;
    if (difference > max_delta) return current + max_delta;
    if (difference < -max_delta) return current - max_delta;
    return target;
}

// 摆动腿使用平滑插值，起点和终点的水平速度均为零。
float smoothStep(float value)
{
    const float s = clampFloat(value, 0.0F, 1.0F);
    return s * s * (3.0F - 2.0F * s);
}

// 在两个数值之间进行线性插值。
float lerp(float from, float to, float progress)
{
    return from + (to - from) * progress;
}

} // namespace

// 保存控制器中的长期配置，不复制机械参数。
TripodGait::TripodGait(const HexapodConfig& config)
    : config_(config)
{
}

// 保存控制器计算出的默认足端，并建立干净的站立状态。
bool TripodGait::init(const Position3f neutral_feet[kLegCount])
{
    if (neutral_feet == nullptr || !gaitParametersAreValid(config_)) return false;

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        if (!positionIsFinite(neutral_feet[leg])) return false;
        neutral_feet_[leg] = neutral_feet[leg];
    }

    initialized_ = true;
    reset();
    return true;
}

// 恢复默认站立；本函数只修改轨迹状态，不发送舵机命令。
void TripodGait::reset()
{
    target_command_ = {};
    active_command_ = {};
    body_position_mm_ = {};
    phase_ = 0.0F;
    setStandingTargets();
}

// 保存归一化命令，并在进入步态计算前处理限幅和死区。
bool TripodGait::setCommand(const MotionCommand& command)
{
    if (!std::isfinite(command.vx) ||
        !std::isfinite(command.vy) ||
        !std::isfinite(command.yaw)) return false;
    if (!gaitParametersAreValid(config_)) return false;

    MotionCommand normalized;
    normalized.vx = clampFloat(command.vx, -1.0F, 1.0F);
    normalized.vy = clampFloat(command.vy, -1.0F, 1.0F);
    normalized.yaw = clampFloat(command.yaw, -1.0F, 1.0F);

    // 对角移动时保持方向不变，同时限制平移命令总长度不超过1。
    const float translation = std::sqrt(normalized.vx * normalized.vx +
                                        normalized.vy * normalized.vy);
    if (!std::isfinite(translation)) return false;
    if (translation > 1.0F) {
        normalized.vx /= translation;
        normalized.vy /= translation;
    } else if (translation < config_.command_deadband) {
        normalized.vx = 0.0F;
        normalized.vy = 0.0F;
    }

    if (std::fabs(normalized.yaw) < config_.command_deadband) normalized.yaw = 0.0F;
    target_command_ = normalized;
    return true;
}

// 保存机身平移，下一次 update() 会据此反向移动六个足端。
bool TripodGait::setBodyPosition(const Position3f& body_position_mm)
{
    if (!positionIsFinite(body_position_mm)) return false;
    body_position_mm_ = body_position_mm;
    return true;
}

// 平滑改变三个命令分量，避免目标命令突变直接传给舵机。
bool TripodGait::updateActiveCommand(float dt_seconds)
{
    const float max_delta = config_.command_slew_per_second * dt_seconds;
    if (!std::isfinite(max_delta) || max_delta <= 0.0F) return false;

    active_command_.vx = moveToward(active_command_.vx, target_command_.vx, max_delta);
    active_command_.vy = moveToward(active_command_.vy, target_command_.vy, max_delta);
    active_command_.yaw = moveToward(active_command_.yaw, target_command_.yaw, max_delta);
    return true;
}

// 判断平滑后的实际命令是否已经归零。
bool TripodGait::activeCommandIsZero() const
{
    return std::fabs(active_command_.vx) < kCommandEpsilon &&
           std::fabs(active_command_.vy) < kCommandEpsilon &&
           std::fabs(active_command_.yaw) < kCommandEpsilon;
}

// 生成加入机身偏移后的默认站立足端。
void TripodGait::setStandingTargets()
{
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        foot_targets_[leg].x = neutral_feet_[leg].x - body_position_mm_.x;
        foot_targets_[leg].y = neutral_feet_[leg].y - body_position_mm_.y;
        foot_targets_[leg].z = neutral_feet_[leg].z - body_position_mm_.z;
    }
}

// 使用每条腿的前后落点统一生成直行、横移、转向和混合运动。
bool TripodGait::calculateFootTargets()
{
    if (!gaitParametersAreValid(config_)) return false;

    Position3f standing[kLegCount] = {};                      // 加入机身平移后的站立点
    Position3f front[kLegCount] = {};                         // 每条腿摆动结束时的前落点
    Position3f rear[kLegCount] = {};                          // 每条腿支撑结束时的后落点

    // 平移命令决定一个周期内足端前后落点的距离。
    const float translation_x = active_command_.vx * config_.max_stride_mm;
    const float translation_y = active_command_.vy * config_.max_stride_mm;

    // 转向命令决定一个周期内机身绕中心转过的角度。
    const float half_yaw = 0.5F * active_command_.yaw * config_.max_yaw_step_rad;
    const float cosine = std::cos(half_yaw);
    const float sine = std::sin(half_yaw);
    if (!std::isfinite(cosine) || !std::isfinite(sine)) return false;

    float max_pace_mm = 0.0F;
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        // standing_local是相对本腿髋关节的站立点。
        standing[leg].x = neutral_feet_[leg].x - body_position_mm_.x;
        standing[leg].y = neutral_feet_[leg].y - body_position_mm_.y;
        standing[leg].z = neutral_feet_[leg].z - body_position_mm_.z;
        if (!positionIsFinite(standing[leg]) ||
            !positionIsFinite(config_.legs[leg].mount_position_mm)) return false;

        // 转到机身中心坐标系后，才能正确计算原地旋转。
        const float body_x = standing[leg].x + config_.legs[leg].mount_position_mm.x;
        const float body_y = standing[leg].y + config_.legs[leg].mount_position_mm.y;

        // 前落点使用正半角和正半步，后落点使用负半角和负半步。
        const float front_body_x = cosine * body_x - sine * body_y + 0.5F * translation_x;
        const float front_body_y = sine * body_x + cosine * body_y + 0.5F * translation_y;
        const float rear_body_x = cosine * body_x + sine * body_y - 0.5F * translation_x;
        const float rear_body_y = -sine * body_x + cosine * body_y - 0.5F * translation_y;

        // 最终输出仍使用相对本腿髋关节的坐标。
        front[leg].x = front_body_x - config_.legs[leg].mount_position_mm.x;
        front[leg].y = front_body_y - config_.legs[leg].mount_position_mm.y;
        front[leg].z = standing[leg].z;
        rear[leg].x = rear_body_x - config_.legs[leg].mount_position_mm.x;
        rear[leg].y = rear_body_y - config_.legs[leg].mount_position_mm.y;
        rear[leg].z = standing[leg].z;

        if (!positionIsFinite(front[leg]) || !positionIsFinite(rear[leg])) return false;

        const float pace_x = front[leg].x - rear[leg].x;
        const float pace_y = front[leg].y - rear[leg].y;
        const float pace_mm = std::sqrt(pace_x * pace_x + pace_y * pace_y);
        if (!std::isfinite(pace_mm)) return false;
        max_pace_mm = std::max(max_pace_mm, pace_mm);
    }

    // 平移和转向叠加后，完整落点偏移使用同一比例缩小。
    if (max_pace_mm > config_.max_stride_mm) {
        const float scale = config_.max_stride_mm / max_pace_mm;
        for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
            front[leg].x = standing[leg].x +
                           (front[leg].x - standing[leg].x) * scale;
            front[leg].y = standing[leg].y +
                           (front[leg].y - standing[leg].y) * scale;
            rear[leg].x = standing[leg].x +
                          (rear[leg].x - standing[leg].x) * scale;
            rear[leg].y = standing[leg].y +
                          (rear[leg].y - standing[leg].y) * scale;
        }
        max_pace_mm = config_.max_stride_mm;
    }

    // 小命令时同步降低抬脚高度，使启动和停止保持连续。
    const float motion_amount = clampFloat(max_pace_mm / config_.max_stride_mm, 0.0F, 1.0F);
    const float lift_height_mm = config_.step_height_mm * motion_amount;

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        const float leg_phase = wrapPhase(phase_ + kLegPhaseOffset[leg]);

        if (leg_phase < config_.stance_ratio) {
            // 支撑相：脚从前落点匀速移向后落点，推动机身运动。
            const float progress = leg_phase / config_.stance_ratio;
            foot_targets_[leg].x = lerp(front[leg].x, rear[leg].x, progress);
            foot_targets_[leg].y = lerp(front[leg].y, rear[leg].y, progress);
            foot_targets_[leg].z = front[leg].z;
        } else {
            // 摆动相：脚从后落点平滑回到前落点。
            const float swing_phase = (leg_phase - config_.stance_ratio) /
                                      (1.0F - config_.stance_ratio);
            const float horizontal_progress = smoothStep(swing_phase);
            foot_targets_[leg].x = lerp(rear[leg].x, front[leg].x, horizontal_progress);
            foot_targets_[leg].y = lerp(rear[leg].y, front[leg].y, horizontal_progress);

            // 余弦曲线保证抬脚和落脚时的竖直速度均为零。
            const float lift = 0.5F * lift_height_mm *
                               (1.0F - std::cos(2.0F * kPi * swing_phase));
            foot_targets_[leg].z = rear[leg].z + lift;
        }

        if (!positionIsFinite(foot_targets_[leg])) return false;
    }
    return true;
}

// 推进一次步态；调用周期必须与传入的 dt_seconds 一致。
bool TripodGait::update(float dt_seconds)
{
    if (!initialized_ || !std::isfinite(dt_seconds) || dt_seconds <= 0.0F ||
        dt_seconds > config_.max_update_dt_seconds) return false;
    if (!gaitParametersAreValid(config_)) return false;
    if (!updateActiveCommand(dt_seconds)) return false;

    if (activeCommandIsZero()) {
        active_command_ = {};
        phase_ = 0.0F;
        setStandingTargets();
        return true;
    }

    phase_ = wrapPhase(phase_ + dt_seconds * 1000.0F / config_.gait_period_ms);
    return calculateFootTargets();
}

// 返回最近一次生成的六个足端位置。
const Position3f* TripodGait::footTargets() const
{
    return foot_targets_;
}

// 当前方案使用固定周期，速度由步幅大小决定。
float TripodGait::gaitPeriodMs() const
{
    return config_.gait_period_ms;
}

// 平滑命令尚未归零时，控制任务仍需继续调用 update()。
bool TripodGait::moving() const
{
    const bool target_is_zero =
        std::fabs(target_command_.vx) < kCommandEpsilon &&
        std::fabs(target_command_.vy) < kCommandEpsilon &&
        std::fabs(target_command_.yaw) < kCommandEpsilon;
    return !activeCommandIsZero() || !target_is_zero;
}

} // namespace hexapod
