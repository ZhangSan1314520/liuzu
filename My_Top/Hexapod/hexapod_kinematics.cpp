#include "hexapod_kinematics.hpp"

#include <cmath>

namespace hexapod {
namespace {

/**
 * @brief 将浮点数限制在指定闭区间内。
 *
 * 这里既用于关节角安全限幅，也用于把 acos 的输入限制到 [-1, 1]。
 * 浮点误差可能让理论上等于 1 的结果变成 1.0000001，若直接调用 acos
 * 会得到 NaN，因此逆运动学必须先做该保护。
 */
float clampFloat(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

} // namespace

/**
 * @brief 保存外部机构配置引用。
 *
 * 运动学对象不会修改配置，也不会复制整套六腿参数。控制器中的 config_
 * 生命周期覆盖 kinematics_，因此这里保存引用是安全的。
 */
HexapodKinematics::HexapodKinematics(const HexapodConfig& config)
    : config_(config)
{
}

/**
 * @brief 三自由度单腿正运动学。
 *
 * 计算过程分成两部分：
 * 1. 第二、第三连杆在腿的竖直平面内叠加，得到水平投影和 Z 高度；
 * 2. 第一关节 theta1 绕 Z 轴旋转该水平投影，得到最终 X、Y。
 *
 * 公式对应：
 * horizontal = L1 + L2*cos(theta2) + L3*cos(theta2+theta3)
 * x = horizontal*cos(theta1)
 * y = horizontal*sin(theta1)
 * z = L2*sin(theta2) + L3*sin(theta2+theta3)
 */
Position3f HexapodKinematics::forward(const JointAngles& angles) const
{
    const float theta1 = angles.value[0];                     // 髋关节水平旋转角
    const float theta2 = angles.value[1];                     // 第二关节相对第一段的俯仰角
    const float theta23 = theta2 + angles.value[2];           // 第三连杆相对水平面的累计角

    // 三段连杆在水平面内的总投影长度；第一段 L1 始终保持水平。
    const float horizontal = config_.link1_mm + config_.link2_mm * std::cos(theta2) +
                             config_.link3_mm * std::cos(theta23);

    Position3f position;
    position.x = std::cos(theta1) * horizontal;               // 绕 Z 轴旋转得到 X 分量
    position.y = std::sin(theta1) * horizontal;               // 绕 Z 轴旋转得到 Y 分量
    position.z = config_.link2_mm * std::sin(theta2) +
                 config_.link3_mm * std::sin(theta23);        // 两段俯仰连杆的高度之和
    return position;
}

/**
 * @brief 三自由度单腿解析逆运动学。
 *
 * 第一关节通过 atan2(y, x) 直接求得。去掉第一段水平连杆 L1 后，
 * 剩余 L2、L3 与目标点构成一个平面三角形，再使用余弦定理求第二、
 * 第三关节角。
 *
 * 返回 false 的典型原因：
 * - 足端距离大于 L2+L3，腿伸不到；
 * - 足端距离小于 |L2-L3|，腿无法折叠到该位置；
 * - 输入或中间结果不是有限数。
 */
bool HexapodKinematics::inverse(const Position3f& position, JointAngles& angles) const
{
    // 足端到髋关节 Z 轴的水平距离，先消除 theta1 对平面逆解的影响。
    const float radial = std::sqrt(position.x * position.x + position.y * position.y);

    // 扣除始终水平的第一段连杆 L1，得到 L2/L3 平面三角形的水平边。
    const float planar = radial - config_.link1_mm;

    // reach 是第二关节到足端目标的直线距离，也是余弦定理中的第三条边。
    const float reach = std::sqrt(position.z * position.z + planar * planar);
    const float reach_min = std::fabs(config_.link2_mm - config_.link3_mm);
    const float reach_max = config_.link2_mm + config_.link3_mm;

    // 两连杆只能到达 [|L2-L3|, L2+L3] 范围，超出时不存在真实几何解。
    if (!std::isfinite(reach) || reach < reach_min || reach > reach_max || reach < 1.0e-5F) return false;

    // 余弦定理分别计算 L2 侧和 L3 侧的两个三角形内角。
    const float cos_alpha1 = (config_.link2_mm * config_.link2_mm + reach * reach -
                              config_.link3_mm * config_.link3_mm) /
                             (2.0F * reach * config_.link2_mm);
    const float cos_alpha2 = (reach * reach + config_.link3_mm * config_.link3_mm -
                              config_.link2_mm * config_.link2_mm) /
                             (2.0F * reach * config_.link3_mm);

    // atan2 同时保留象限信息，并避免参考代码 atan(-z/planar) 在 planar=0 时除零。
    const float alpha_r = std::atan2(-position.z, planar);
    const float alpha1 = std::acos(clampFloat(cos_alpha1, -1.0F, 1.0F));
    const float alpha2 = std::acos(clampFloat(cos_alpha2, -1.0F, 1.0F));

    // theta1 决定腿在水平面内的朝向；theta2、theta3 按参考机构符号约定组合。
    angles.value[0] = std::atan2(position.y, position.x);
    angles.value[1] = clampFloat(alpha1 - alpha_r, config_.joint2_min_rad, config_.joint2_max_rad);
    angles.value[2] = clampFloat(-(alpha1 + alpha2), config_.joint3_min_rad, config_.joint3_max_rad);

    // 最终再检查一次，确保后续零位转换和舵机输出不会接收到 NaN 或无穷大。
    return std::isfinite(angles.value[0]) &&
           std::isfinite(angles.value[1]) &&
           std::isfinite(angles.value[2]);
}

} // namespace hexapod
