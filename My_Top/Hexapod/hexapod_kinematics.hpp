#pragma once

#include "hexapod_types.hpp"

namespace hexapod {

/**
 * @brief 单腿三自由度正、逆运动学计算器。
 *
 * 本类只处理一条腿相对其髋关节原点的几何关系：
 * - 输入和输出位置单位为毫米；
 * - 输入和输出关节角单位为弧度；
 * - 不处理舵机零位、方向、协议值和通信。
 *
 * 类内部保存 HexapodConfig 的引用，因此传入的配置对象必须比本对象活得久。
 */
class HexapodKinematics {
public:
    /**
     * @brief 绑定机构参数。
     * @param config 六足配置，主要使用三段腿长和关节角范围。
     */
    explicit HexapodKinematics(const HexapodConfig& config);

    /**
     * @brief 根据三个关节角计算足端位置。
     * @param angles 髋、膝、踝机构角，单位为弧度。
     * @return 足端相对本腿髋关节原点的位置，单位为毫米。
     *
     * 该接口主要用于由默认站立角生成六条腿的默认站立坐标。
     */
    Position3f forward(const JointAngles& angles) const;

    /**
     * @brief 根据足端目标位置解析三个关节角。
     * @param position 足端相对本腿髋关节原点的位置，单位为毫米。
     * @param angles 成功时写入髋、膝、踝机构角，单位为弧度。
     * @return 目标位于工作空间且计算结果有效时返回 true，否则返回 false。
     *
     * 函数会检查两连杆可达范围，并限制 acos 输入，防止 NaN 进入舵机层。
     */
    bool inverse(const Position3f& position, JointAngles& angles) const;

private:
    const HexapodConfig& config_;                             // 外部配置引用，不在本类中复制或修改
};

} // namespace hexapod
