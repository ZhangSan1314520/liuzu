#pragma once

#include "hexapod_types.hpp"

namespace hexapod {

// 生成六条腿的三脚步态足端轨迹，不处理逆运动学和舵机通信。
class TripodGait {
public:
    // 保存控制器持有的配置，配置对象必须比本对象存活更久。
    explicit TripodGait(const HexapodConfig& config);

    // 保存六条腿的默认足端位置，并进入默认站立状态。
    bool init(const Position3f neutral_feet[kLegCount]);

    // 清除运动命令、机身偏移和步态相位，恢复默认站立目标。
    void reset();

    // 设置归一化运动命令，输入范围为 -1.0 到 1.0。
    bool setCommand(const MotionCommand& command);

    // 设置机身相对默认站立位置的平移，单位为毫米。
    bool setBodyPosition(const Position3f& body_position_mm);

    // 按实际时间推进步态，并更新六个足端目标。
    bool update(float dt_seconds);

    // 返回最近一次计算出的六个足端目标。
    const Position3f* footTargets() const;

    // 返回固定的完整步态周期，单位为毫秒。
    float gaitPeriodMs() const;

    // 命令仍在渐变或机器人仍在行走时返回 true。
    bool moving() const;

private:
    // 将当前命令以配置的最大变化速度靠近目标命令。
    bool updateActiveCommand(float dt_seconds);

    // 根据当前命令、相位和机身偏移生成六个足端目标。
    bool calculateFootTargets();

    // 让六个足端回到加入机身偏移后的站立位置。
    void setStandingTargets();

    // 当前平滑命令接近零时返回 true。
    bool activeCommandIsZero() const;

    const HexapodConfig& config_;                             // 控制器持有的机械和步态配置
    Position3f neutral_feet_[kLegCount] = {};                 // 默认站立足端位置
    Position3f foot_targets_[kLegCount] = {};                 // 当前足端目标
    Position3f body_position_mm_;                             // 脚不动机身平移多少位置
    MotionCommand target_command_;                            // 上层最近设置的目标命令
    MotionCommand active_command_;                            // 经过斜率限制的当前命令
    float phase_ = 0.0F;                                     // 全局步态相位，范围为 0 到 1
    bool initialized_ = false;                               // 是否已经保存默认足端
};

} // namespace hexapod
