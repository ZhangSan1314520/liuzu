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

// 检查末端足迹的三维坐标是否全部有效。
bool positionIsFinite(const Position3f& position)
{
    return std::isfinite(position.x) &&
           std::isfinite(position.y) &&
           std::isfinite(position.z);
}

// 检查机器人固定参数是否有效，避免除零和无效计算。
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

//去掉整数部分，只保留小数部分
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

// 线性插值f(s)=3s2−2s3 开始慢，中间快，结束又慢。
//起点和终点的斜率都是 0，防止机器人在抬脚和落脚时产生速度突变。
float smoothStep(float value)
{
    const float s = clampFloat(value, 0.0F, 1.0F);
    return s * s * (3.0F - 2.0F * s);
}

// 斜波函数 from起点 to终点，progress是当前输入的进度，范围0到1，返回当前值。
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

// 转存控制器计算出的默认足端，并建立干净的站立状态。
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

//复位所有命令和机身偏移，并生成加入机身偏移后的默认站立足端。
void TripodGait::reset()
{
    target_command_ = {};
    active_command_ = {};
    body_position_mm_ = {};
    phase_ = 0.0F;
    setStandingTargets(); //生成加入机身偏移后的默认站立足端。
}

//根据用户输入的移动命令 重新计算转存机器人的运动指令归一化速度限制到[-1,1] 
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

// 判断平滑后的实际命令是否已经归零。 如果归零 则机器人已经停止移动，步态相位不再推进。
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

// 根据当前平滑命令active_command_和全局相位 phase_ ，生成六条腿的足端目标（脚尖相对本腿髋的 xyz）。
// 思路：先算每条腿的「前落点/后落点」，再按支撑/摆动相位在两点间插值。
bool TripodGait::calculateFootTargets()
{
    if (!gaitParametersAreValid(config_)) return false;

    // 三个数组都是「相对本腿髋关节」的坐标，不是相对机身中心。
    Position3f standing[kLegCount] = {};                      // 站立中点：默认足端再叠加机身平移
    Position3f front[kLegCount] = {};                         // 前落点：摆动结束、脚落下时的位置
    Position3f rear[kLegCount] = {};                          // 后落点：支撑结束、脚离地前的位置

    // 把归一化速度命令换算成一个周期内的水平位移（mm）。
    // 例：vx=1 且 max_stride_mm=40 → 本周期横移最多 40mm。
    const float translation_x = active_command_.vx * config_.max_stride_mm;
    const float translation_y = active_command_.vy * config_.max_stride_mm;

    // 转向：满舵时一周期最多转 max_yaw_step_rad；前后落点各用一半，夹住站立中点。
    const float half_yaw = 0.5F * active_command_.yaw * config_.max_yaw_step_rad;
    const float cosine = std::cos(half_yaw);                  // 2D 旋转矩阵用
    const float sine = std::sin(half_yaw);
    if (!std::isfinite(cosine) || !std::isfinite(sine)) return false;

    float max_pace_mm = 0.0F;                                 // 六条腿中最大的「前—后」距离，用于后面限步幅
    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        // 站立中点 = 默认站立足端 − 机身平移（机身往前则脚相对往后）。
        standing[leg].x = neutral_feet_[leg].x - body_position_mm_.x;
        standing[leg].y = neutral_feet_[leg].y - body_position_mm_.y;
        standing[leg].z = neutral_feet_[leg].z - body_position_mm_.z;
        if (!positionIsFinite(standing[leg]) ||
            !positionIsFinite(config_.legs[leg].mount_position_mm)) return false;

        // 旋转必须绕机身中心，不能绕单个髋。
        // 加 mount：髋系 → 机身中心系；算完再减 mount 变回髋系。
        const float body_x = standing[leg].x + config_.legs[leg].mount_position_mm.x;
        const float body_y = standing[leg].y + config_.legs[leg].mount_position_mm.y;

        // 前落点：+half_yaw 旋转，再 + 半步；后落点：−half_yaw，再 − 半步。
        // 半步 + 半步 = 一个完整步幅；旋转前后对称，机身才绕中心转。
        const float front_body_x = cosine * body_x - sine * body_y + 0.5F * translation_x;
        const float front_body_y = sine * body_x + cosine * body_y + 0.5F * translation_y;
        const float rear_body_x = cosine * body_x + sine * body_y - 0.5F * translation_x;
        const float rear_body_y = -sine * body_x + cosine * body_y - 0.5F * translation_y;

        // 输出仍用「相对本腿髋」的坐标；z 不参与水平旋转，直接用站立高度。
        front[leg].x = front_body_x - config_.legs[leg].mount_position_mm.x;
        front[leg].y = front_body_y - config_.legs[leg].mount_position_mm.y;
        front[leg].z = standing[leg].z;
        rear[leg].x = rear_body_x - config_.legs[leg].mount_position_mm.x;
        rear[leg].y = rear_body_y - config_.legs[leg].mount_position_mm.y;
        rear[leg].z = standing[leg].z;

        if (!positionIsFinite(front[leg]) || !positionIsFinite(rear[leg])) return false;

        // 统计该腿前后落点间距，保留六条腿里的最大值。
        const float pace_x = front[leg].x - rear[leg].x;
        const float pace_y = front[leg].y - rear[leg].y;
        const float pace_mm = std::sqrt(pace_x * pace_x + pace_y * pace_y);
        if (!std::isfinite(pace_mm)) return false;
        max_pace_mm = std::max(max_pace_mm, pace_mm);
    }

    // 平移和转向叠加后，个别腿的前后距可能超过 max_stride_mm。
    // 以站立中点为基准，把所有落点偏移按同一比例缩小，保证不超步幅上限。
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

    // 抬脚高度随实际步幅变化：走满才抬满，起步/停步时更连续。
    const float motion_amount = clampFloat(max_pace_mm / config_.max_stride_mm, 0.0F, 1.0F);
    const float lift_height_mm = config_.step_height_mm * motion_amount;

    for (uint8_t leg = 0U; leg < kLegCount; ++leg) {
        // 该腿相位 = 全局相位 + 腿偏移（A 组 0，B 组 0.5），再折到 [0,1)。
        const float leg_phase = wrapPhase(phase_ + kLegPhaseOffset[leg]);

        if (leg_phase < config_.stance_ratio) {
            // 支撑相（约 stance_ratio）：脚踩地，从前落点匀速拖到后落点 → 推动机身。
            const float progress = leg_phase / config_.stance_ratio;   // 0→1
            foot_targets_[leg].x = lerp(front[leg].x, rear[leg].x, progress);
            foot_targets_[leg].y = lerp(front[leg].y, rear[leg].y, progress);
            foot_targets_[leg].z = front[leg].z;                       // 贴地，不抬脚
        } else {
            // 摆动相（约 1-stance_ratio）：脚离地，从后落点平滑回到前落点。
            const float swing_phase = (leg_phase - config_.stance_ratio) /
                                      (1.0F - config_.stance_ratio);   // 0→1
            // smoothStep：水平方向起步/落脚速度趋近 0，避免冲击。
            const float horizontal_progress = smoothStep(swing_phase);
            foot_targets_[leg].x = lerp(rear[leg].x, front[leg].x, horizontal_progress);
            foot_targets_[leg].y = lerp(rear[leg].y, front[leg].y, horizontal_progress);

            // 余弦抬脚：0 → 最高 → 0，起脚和落脚时竖直速度均为零。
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
    //相位前进一小截
    phase_ = wrapPhase(phase_ + dt_seconds * 1000.0F / config_.gait_period_ms);
    //按新相位算六足目标足端位置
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



