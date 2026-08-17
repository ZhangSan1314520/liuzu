#pragma once

#include "hexapod_kinematics.hpp"

namespace hexapod {

// 生成三角步态，并把六个足端位置转换为六组关节角。
// A组为腿0、2、4，B组为腿1、3、5，两组交替抬脚。
class TripodGait {
public:
    // 保存配置，并创建单腿运动学计算对象。
    explicit TripodGait(const HexapodConfig& config);

    // 根据默认站立角计算六条腿的默认足端位置。
    bool init();

    // 清空命令和机身偏移，恢复默认站立状态。
    void reset();

    // 设置X移动、Y移动和旋转命令，函数内部会限制最大值。
    void setCommand(const MotionCommand& command);

    // 设置机身相对默认站立位置的偏移，单位为毫米。
    void setBodyPosition(const Position3f& body_position_mm);

    // 推进一次步态。dt单位为秒，output输出六条腿关节角。
    bool update(float dt_seconds, JointAngles output[kLegCount], uint16_t& move_time_ms);

    // 返回最近一次计算出的六个足端目标。
    const Position3f* footTargets() const;

    // 返回当前完整步态周期，单位为毫秒。
    float gaitPeriodMs() const;

private:
    // 根据移动命令计算转弯中心、步幅和步态周期。
    bool calculateCenterAndPace(Position3f& center, float& step_radius_mm, float& period_ms) const;

    // 根据当前步态进度计算六个足端目标。
    bool calculateFootTargets(const Position3f& center, float step_radius_mm);

    // 三个移动命令都接近0时返回true。
    bool commandIsZero() const;

    const HexapodConfig& config_;                             // 机械参数和步态参数
    HexapodKinematics kinematics_;                            // 单腿坐标计算
    Position3f default_feet_[kLegCount] = {};                 // 默认足端位置
    Position3f standing_feet_[kLegCount] = {};                // 加入机身偏移后的站立位置
    Position3f foot_targets_[kLegCount] = {};                 // 当前足端目标
    Position3f body_position_mm_;                             // 当前机身偏移
    MotionCommand command_;                                  // 当前移动命令
    float phase_ = 0.0F;                                     // 当前步态进度，范围0到1
    float gait_period_ms_ = 1000.0F;                          // 当前完整步态周期
    bool initialized_ = false;                               // 是否完成初始化
};

} // namespace hexapod
