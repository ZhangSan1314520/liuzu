#include "hexapod_kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace hexapod {
namespace {

// 奇异位置判断阈值和关节角浮点比较容差。
constexpr float kMinimumGeometryMm = 1.0e-5F;
constexpr float kAngleToleranceRad = 1.0e-3F / 180.0F * kPi;

// 限制数值范围，同时防止浮点误差使 acos() 得到无效输入。
float clampFloat(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

} // namespace

// 保存机构尺寸和关节范围，后续计算都使用同一份配置。
HexapodKinematics::HexapodKinematics(const HexapodConfig& config)
    : config_(config)
{
}

// 正运动学 根据三个关节角，计算足端相对髋关节的位置。
Position3f HexapodKinematics::forward(const JointAngles& angles) const
{
    const float theta1 = angles.value[0];                     // 第一关节角
    const float theta2 = angles.value[1];                     // 第二关节角
    const float theta23 = theta2 + angles.value[2];           // 第二、三关节的合成角

    // 先计算三段腿在水平面的总长度。
    const float horizontal = config_.link1_mm + config_.link2_mm * std::cos(theta2) +
                             config_.link3_mm * std::cos(theta23);

    Position3f position;
    position.x = std::cos(theta1) * horizontal;
    position.y = std::sin(theta1) * horizontal;
    position.z = config_.link2_mm * std::sin(theta2) +
                 config_.link3_mm * std::sin(theta23);
    return position;
}

// 逆运动学 根据足端位置反算三个关节角，目标超出腿的活动范围时返回 false。
bool HexapodKinematics::inverse(const Position3f& position, JointAngles& angles) const
{
    // 非有限坐标和无效腿长不能参与几何计算。
    if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z)) return false;
    if (!std::isfinite(config_.link1_mm) || !std::isfinite(config_.link2_mm) ||
        !std::isfinite(config_.link3_mm) || config_.link1_mm <= 0.0F ||
        config_.link2_mm <= 0.0F || config_.link3_mm <= 0.0F) return false;
    if (!std::isfinite(config_.joint2_min_rad) ||
        !std::isfinite(config_.joint2_max_rad) ||
        !std::isfinite(config_.joint3_min_rad) ||
        !std::isfinite(config_.joint3_max_rad) ||
        config_.joint2_min_rad >= config_.joint2_max_rad ||
        config_.joint3_min_rad >= config_.joint3_max_rad) return false;

    // 足端到第一关节转轴的水平距离。
    const float radial = std::sqrt(position.x * position.x + position.y * position.y);
    if (!std::isfinite(radial) || radial < kMinimumGeometryMm) return false;

    // 扣除第一段腿长，剩下部分由第二、三段腿完成。
    const float planar = radial - config_.link1_mm;

    // 第二关节到目标点的直线距离。
    const float reach = std::sqrt(position.z * position.z + planar * planar);
    const float reach_min = std::fabs(config_.link2_mm - config_.link3_mm);
    const float reach_max = config_.link2_mm + config_.link3_mm;
    const float workspace_tolerance = std::max(
        1.0e-4F,
        1.0e-5F * (config_.link2_mm + config_.link3_mm));

    // 容差只用于吸收边界浮点误差，不会把明显不可达目标强行拉回。
    if (!std::isfinite(reach) || reach < reach_min - workspace_tolerance ||
        reach > reach_max + workspace_tolerance ||
        reach < kMinimumGeometryMm) return false;

    // 根据三条边长计算第二、三关节需要转动的角度。
    const float cos_alpha1 = (config_.link2_mm * config_.link2_mm + reach * reach -
                              config_.link3_mm * config_.link3_mm) /
                             (2.0F * reach * config_.link2_mm);
    const float cos_alpha2 = (reach * reach + config_.link3_mm * config_.link3_mm -
                              config_.link2_mm * config_.link2_mm) /
                             (2.0F * reach * config_.link3_mm);

    const float alpha_r = std::atan2(-position.z, planar);
    const float alpha1 = std::acos(clampFloat(cos_alpha1, -1.0F, 1.0F));
    const float alpha2 = std::acos(clampFloat(cos_alpha2, -1.0F, 1.0F));

    JointAngles candidate;
    candidate.value[0] = std::atan2(position.y, position.x);
    candidate.value[1] = alpha1 - alpha_r;
    candidate.value[2] = -(alpha1 + alpha2);

    // 关节超限时直接失败，不能截断后继续冒充原目标可达。
    if (!std::isfinite(candidate.value[0]) ||
        !std::isfinite(candidate.value[1]) ||
        !std::isfinite(candidate.value[2])) return false;
    if (candidate.value[1] < config_.joint2_min_rad - kAngleToleranceRad ||
        candidate.value[1] > config_.joint2_max_rad + kAngleToleranceRad ||
        candidate.value[2] < config_.joint3_min_rad - kAngleToleranceRad ||
        candidate.value[2] > config_.joint3_max_rad + kAngleToleranceRad) return false;

    // 仅修正落在容差范围内的边界误差，成功输出仍对应原足端目标。
    candidate.value[1] = clampFloat(candidate.value[1], config_.joint2_min_rad, config_.joint2_max_rad);
    candidate.value[2] = clampFloat(candidate.value[2], config_.joint3_min_rad, config_.joint3_max_rad);
    angles = candidate;
    return true;
}

} // namespace hexapod




