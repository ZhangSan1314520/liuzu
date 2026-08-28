#pragma once

#include "hexapod_controller.hpp"
#include "remote_receiver.hpp"

#include <cstdint>

namespace remote_control {

// 把通用遥控命令安全地转换成 HexapodController 调用。
class HexapodRemoteControl {
public:
    // 绑定接收邮箱和唯一的六足控制器。
    HexapodRemoteControl(RemoteReceiver& receiver, hexapod::HexapodController& controller);

    // 只初始化算法并接管串口，不会自动站立或驱动舵机。
    bool init(Serial& serial, uint32_t timeout_ms = kDefaultControlTimeoutMs,
              uint16_t stand_move_time_ms = 1500U);

    // 由唯一的六足控制任务周期调用，建议初期使用 20～50 ms。
    RemoteControlStatus update(uint32_t now_ms, float dt_seconds);

    // 返回当前遥控安全状态。
    RemoteControlState state() const;

    // 返回最近一次六足控制器结果，便于定位故障。
    hexapod::ControlStatus lastControllerStatus() const;

    // 返回串口和控制器是否初始化成功。
    bool initialized() const;

private:
    // 处理站立、解锁和停止等一次性动作。
    RemoteControlStatus handleAction(RemoteAction action, const RemoteSnapshot& snapshot,
                                     uint32_t now_ms);

    // 判断三个运动轴是否均在零位阈值内。
    static bool motionIsNeutral(const RemoteMotion& motion);

    // 把六足控制器结果转换成遥控层状态。
    RemoteControlStatus handleControllerResult(hexapod::ControlStatus status);

    RemoteReceiver& receiver_;                               // 串口接收和命令邮箱
    hexapod::HexapodController& controller_;                 // 唯一的六足控制器
    RemoteControlState state_ = RemoteControlState::WaitingForStand;
    hexapod::ControlStatus last_controller_status_ =
        hexapod::ControlStatus::NotInitialized;
    uint16_t stand_move_time_ms_ = 1500U;                    // 显式站立动作时间
    uint32_t stand_complete_ms_ = 0U;                        // 物理站立动作预计完成时间
    bool initialized_ = false;
    bool has_stood_ = false;                                 // 是否完成过站立等待门禁
};

} // namespace remote_control
