#include "hexapod_kinematics.hpp"

#include <cmath>

namespace hexapod {
namespace {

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

// 根据三个关节角，计算足端相对髋关节的位置。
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

// 根据足端位置反算三个关节角，目标超出腿的活动范围时返回 false。
bool HexapodKinematics::inverse(const Position3f& position, JointAngles& angles) const
{
    // 足端到第一关节转轴的水平距离。
    const float radial = std::sqrt(position.x * position.x + position.y * position.y);

    // 扣除第一段腿长，剩下部分由第二、三段腿完成。
    const float planar = radial - config_.link1_mm;

    // 第二关节到目标点的直线距离。
    const float reach = std::sqrt(position.z * position.z + planar * planar);
    const float reach_min = std::fabs(config_.link2_mm - config_.link3_mm);
    const float reach_max = config_.link2_mm + config_.link3_mm;

    // 距离过近、过远或数据无效时都没有可用解。
    if (!std::isfinite(reach) || reach < reach_min || reach > reach_max || reach < 1.0e-5F) return false;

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

    angles.value[0] = std::atan2(position.y, position.x);
    angles.value[1] = clampFloat(alpha1 - alpha_r, config_.joint2_min_rad, config_.joint2_max_rad);
    angles.value[2] = clampFloat(-(alpha1 + alpha2), config_.joint3_min_rad, config_.joint3_max_rad);

    // 阻止无效角度继续传到舵机控制层。
    return std::isfinite(angles.value[0]) &&
           std::isfinite(angles.value[1]) &&
           std::isfinite(angles.value[2]);
}

} // namespace hexapod
