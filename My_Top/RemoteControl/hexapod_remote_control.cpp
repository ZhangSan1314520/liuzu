#include "hexapod_remote_control.hpp"

#include <cmath>

namespace remote_control {
namespace {

constexpr float kNeutralThreshold = 0.001F;
constexpr uint32_t kStandGuardMarginMs = 100U;                // 给舵机动作和任务抖动留余量

} // namespace

// 适配层只保存引用，不创建第二套六足控制对象。
HexapodRemoteControl::HexapodRemoteControl(RemoteReceiver& receiver,
                                           hexapod::HexapodController& controller)
    : receiver_(receiver), controller_(controller)
{
}

// 初始化控制算法和接收器，但不发送站立或运动指令。
bool HexapodRemoteControl::init(Serial& serial, uint32_t timeout_ms,
                                uint16_t stand_move_time_ms)
{
    initialized_ = false;
    has_stood_ = false;
    stand_complete_ms_ = 0U;
    state_ = RemoteControlState::WaitingForStand;
    last_controller_status_ = hexapod::ControlStatus::NotInitialized;

    if (timeout_ms == 0U || stand_move_time_ms == 0U) return false;
    if (!controller_.init()) return false;                    // 只验证和计算，不发送舵机命令

    receiver_.reset();
    receiver_.setControlTimeoutMs(timeout_ms);
    if (!receiver_.attach(serial)) return false;

    stand_move_time_ms_ = stand_move_time_ms;
    initialized_ = true;
    return true;
}

// 检查摇杆是否处于允许解锁的零位范围。
bool HexapodRemoteControl::motionIsNeutral(const RemoteMotion& motion)
{
    return std::fabs(motion.command.vx) <= kNeutralThreshold &&
           std::fabs(motion.command.vy) <= kNeutralThreshold &&
           std::fabs(motion.command.yaw) <= kNeutralThreshold;
}

// 统一保存并转换HexapodController返回值。
RemoteControlStatus HexapodRemoteControl::handleControllerResult(hexapod::ControlStatus status)
{
    last_controller_status_ = status;
    if (status == hexapod::ControlStatus::Ok) return RemoteControlStatus::Ok;

    if (status == hexapod::ControlStatus::NotReady ||
        status == hexapod::ControlStatus::NotInitialized) {
        state_ = RemoteControlState::WaitingForStand;
        has_stood_ = false;
        return RemoteControlStatus::WaitingForStand;
    }

    // dt 参数错误不会锁死 HexapodController，应用修正周期后可以继续。
    if (status == hexapod::ControlStatus::InvalidArgument) {
        return RemoteControlStatus::ControllerError;
    }

    state_ = RemoteControlState::Fault;
    return RemoteControlStatus::Fault;
}

// 执行一次性动作，并维护站立、解锁和故障状态。
RemoteControlStatus HexapodRemoteControl::handleAction(RemoteAction action,
                                                       const RemoteSnapshot& snapshot,
                                                       uint32_t now_ms)
{
    if (action == RemoteAction::None) return RemoteControlStatus::Ok;

    // Fault只能由StandRecover清除，停止命令不能伪装成“已经恢复”。
    if (state_ == RemoteControlState::Fault && action != RemoteAction::StandRecover) {
        return RemoteControlStatus::Fault;
    }

    if (action == RemoteAction::Stop || action == RemoteAction::Disarm) {
        if (state_ == RemoteControlState::Standing) return RemoteControlStatus::Standing;
        controller_.stop();                                  // 保持舵机力矩，只让步态平滑减速
        state_ = has_stood_ ? RemoteControlState::Disarmed
                            : RemoteControlState::WaitingForStand;
        return RemoteControlStatus::Disarmed;
    }

    if (action == RemoteAction::StandRecover) {
        if (!snapshot.connected) return RemoteControlStatus::LinkTimeout;
        if (state_ == RemoteControlState::Standing) return RemoteControlStatus::Standing;
        if (!motionIsNeutral(snapshot.motion) || snapshot.motion.deadman) {
            return RemoteControlStatus::StandRejected;
        }
        last_controller_status_ = controller_.stand(stand_move_time_ms_);
        if (last_controller_status_ == hexapod::ControlStatus::Ok) {
            has_stood_ = false;
            state_ = RemoteControlState::Standing;
            stand_complete_ms_ = now_ms + stand_move_time_ms_ + kStandGuardMarginMs;
            return RemoteControlStatus::Standing;
        }
        state_ = RemoteControlState::Fault;
        return RemoteControlStatus::Fault;
    }

    if (action == RemoteAction::Arm) {
        // 解锁必须满足：已经站立、链路在线、摇杆处于零位、当前没有故障。
        if (!has_stood_ || state_ != RemoteControlState::Disarmed ||
            !snapshot.connected || !snapshot.motion.deadman ||
            !motionIsNeutral(snapshot.motion)) {
            return RemoteControlStatus::ArmRejected;
        }
        state_ = RemoteControlState::Armed;
        return RemoteControlStatus::Armed;
    }

    return RemoteControlStatus::Ok;
}

// 控制任务每周期调用一次，所有Hexapod操作都集中在这里。
RemoteControlStatus HexapodRemoteControl::update(uint32_t now_ms, float dt_seconds)
{
    if (!initialized_) return RemoteControlStatus::NotInitialized;

    // 先取得一致快照，再按优先级处理一次性动作。
    const RemoteSnapshot snapshot = receiver_.snapshot(now_ms);
    const RemoteAction action = receiver_.takeAction();
    const RemoteControlStatus action_status = handleAction(action, snapshot, now_ms);
    if (action_status == RemoteControlStatus::Standing ||
        action_status == RemoteControlStatus::ArmRejected ||
        action_status == RemoteControlStatus::StandRejected ||
        action_status == RemoteControlStatus::LinkTimeout ||
        action_status == RemoteControlStatus::Fault) {
        return action_status;
    }

    // stand()只下发定时运动，因此必须等待动作时间结束后才允许解锁。
    if (state_ == RemoteControlState::Standing) {
        if (static_cast<int32_t>(now_ms - stand_complete_ms_) < 0) {
            return RemoteControlStatus::Standing;
        }
        has_stood_ = true;
        state_ = RemoteControlState::Disarmed;                // 完成站立后仍需用户再次明确解锁
        return RemoteControlStatus::StandCompleted;
    }

    if (!has_stood_) return RemoteControlStatus::WaitingForStand;
    if (state_ == RemoteControlState::Fault) return RemoteControlStatus::Fault;

    // 失联或deadman释放都会撤销解锁并请求平滑停止。
    bool link_timed_out = false;
    if (state_ == RemoteControlState::Armed &&
        (!snapshot.connected || !snapshot.motion.deadman)) {
        controller_.stop();
        state_ = RemoteControlState::Disarmed;
        link_timed_out = !snapshot.connected;
    }

    // 只有Armed状态才把最新摇杆值交给步态控制器。
    if (state_ == RemoteControlState::Armed) {
        const hexapod::MotionCommand command = {
            snapshot.motion.command.vx,
            snapshot.motion.command.vy,
            snapshot.motion.command.yaw,
        };
        if (!controller_.setCommand(command)) {
            state_ = RemoteControlState::Fault;
            return RemoteControlStatus::Fault;
        }
    }

    // 只有命令非零或平滑停止尚未完成时才发送新舵机目标。
    const bool should_update =
        controller_.moving() ||
        (state_ == RemoteControlState::Armed && !motionIsNeutral(snapshot.motion));
    if (should_update) {
        const RemoteControlStatus controller_status =
            handleControllerResult(controller_.update(dt_seconds));
        if (controller_status != RemoteControlStatus::Ok) return controller_status;
    }

    if (link_timed_out) return RemoteControlStatus::LinkTimeout;
    if (state_ == RemoteControlState::Armed) return RemoteControlStatus::Armed;
    return RemoteControlStatus::Disarmed;
}

// 返回当前安全状态。
RemoteControlState HexapodRemoteControl::state() const
{
    return state_;
}

// 返回最近一次底层控制结果。
hexapod::ControlStatus HexapodRemoteControl::lastControllerStatus() const
{
    return last_controller_status_;
}

// 返回适配层初始化状态。
bool HexapodRemoteControl::initialized() const
{
    return initialized_;
}

} // namespace remote_control
