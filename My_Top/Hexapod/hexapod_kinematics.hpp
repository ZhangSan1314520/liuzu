#pragma once

#include "hexapod_types.hpp"

namespace hexapod {

// 负责单条腿的坐标和关节角转换，不处理舵机通信。
class HexapodKinematics {
public:
    // 保存机械尺寸配置，后续计算都使用这份配置。
    explicit HexapodKinematics(const HexapodConfig& config);

    // 输入三个机构角(rad)，计算足端相对髋关节的位置(mm)。
    Position3f forward(const JointAngles& angles) const;

    // 输入足端位置(mm)，成功时输出三个机构角(rad)。
    bool inverse(const Position3f& position, JointAngles& angles) const;

private:
    const HexapodConfig& config_;                             // 控制器持有的长期配置，只读取不修改
};

} // namespace hexapod
