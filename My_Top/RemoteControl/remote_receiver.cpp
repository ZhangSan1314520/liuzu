#include "remote_receiver.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include <cmath>

namespace remote_control {
namespace {

constexpr uint8_t kControlPayloadBytes = 8U;
constexpr uint8_t kActionPayloadBytes = 1U;
constexpr uint8_t kDeadmanFlag = 0x01U;
constexpr uint32_t kActionDuplicateWindowMs = 100U;
constexpr uint32_t kFrameAssemblyGapMs = 10U;                 // 115200下最大帧约6.5ms

// 从协议小端格式读取有符号16位摇杆值。
int16_t readI16Le(const uint8_t* data)
{
    const uint16_t raw = static_cast<uint16_t>(data[0]) |
                         static_cast<uint16_t>(static_cast<uint16_t>(data[1]) << 8U);
    return static_cast<int16_t>(raw);
}

// 拒绝超出线传归一化范围的摇杆值。
bool axisIsValid(int16_t value)
{
    return value >= -static_cast<int16_t>(kAxisWireLimit) &&
           value <= static_cast<int16_t>(kAxisWireLimit);
}

// 只允许协议定义过的离散动作。
bool actionIsValid(RemoteAction action)
{
    return action == RemoteAction::Arm ||
           action == RemoteAction::Disarm ||
           action == RemoteAction::Stop ||
           action == RemoteAction::StandRecover;
}

// 把动作枚举转换成待处理位图。
uint8_t actionBit(RemoteAction action)
{
    return static_cast<uint8_t>(1U << static_cast<uint8_t>(action));
}

} // namespace

// 构造阶段不进入FreeRTOS临界区，便于定义全局对象。
RemoteReceiver::RemoteReceiver()
{
    // 成员已有安全默认值；构造阶段调度器尚未启动，不能进入 FreeRTOS 临界区。
}

// 注册Serial回调；失败时清除绑定关系。
bool RemoteReceiver::attach(Serial& serial)
{
    if (!serial.is_ready()) return false;
    serial_ = &serial;
    if (serial.register_rx_msg_handler(serialCallback, this)) return true;
    serial_ = nullptr;
    return false;
}

// Serial静态回调通过args找回RemoteReceiver对象。
void RemoteReceiver::serialCallback(DataPack_t* pack, Serial* serial, void* args)
{
    if (pack == nullptr || serial == nullptr || args == nullptr) return;
    auto* receiver = static_cast<RemoteReceiver*>(args);
    if (receiver->serial_ != serial) return;
    receiver->feed(pack->pData, pack->size, pack->tick);
}

// 消费一个任意长度字节块，并返回其中完成的帧数。
uint32_t RemoteReceiver::feed(const uint8_t* data, uint16_t size, uint32_t now_ms)
{
    if (data == nullptr || size == 0U) return 0U;

    // 一帧不应在串口线上停顿10ms；超时后重新找帧头，避免错误长度吞掉后续帧。
    if (parser_.inProgress() && has_feed_ &&
        static_cast<uint32_t>(now_ms - last_feed_ms_) > kFrameAssemblyGapMs) {
        parser_.reset();
        taskENTER_CRITICAL();
        stats_.assembly_resets++;
        taskEXIT_CRITICAL();
    }
    last_feed_ms_ = now_ms;
    has_feed_ = true;

    taskENTER_CRITICAL();
    stats_.received_bytes += size;
    taskEXIT_CRITICAL();

    uint32_t complete_frames = 0U;
    for (uint16_t i = 0U; i < size; ++i) {
        RemoteFrame frame;
        const ParseResult result = parser_.input(data[i], frame);
        if (result == ParseResult::FrameReady) {
            taskENTER_CRITICAL();
            stats_.valid_frames++;
            taskEXIT_CRITICAL();
            handleFrame(frame, now_ms);
            complete_frames++;
        } else if (result != ParseResult::Incomplete) {
            countParseResult(result);
        }
    }
    return complete_frames;
}

// 记录协议层返回的CRC、版本或长度错误。
void RemoteReceiver::countParseResult(ParseResult result)
{
    taskENTER_CRITICAL();
    if (result == ParseResult::BadCrc) {
        stats_.crc_errors++;
    } else if (result == ParseResult::BadVersion) {
        stats_.version_errors++;
    } else if (result == ParseResult::BadLength) {
        stats_.length_errors++;
    }
    taskEXIT_CRITICAL();
}

// 将合法协议帧转换成控制命令、动作或心跳。
void RemoteReceiver::handleFrame(const RemoteFrame& frame, uint32_t now_ms)
{
    if (frame.type == MessageType::Control) {
        if (frame.payload_size != kControlPayloadBytes) {
            taskENTER_CRITICAL();
            stats_.payload_errors++;
            taskEXIT_CRITICAL();
            return;
        }

        const int16_t vx = readI16Le(&frame.payload[0]);
        const int16_t vy = readI16Le(&frame.payload[2]);
        const int16_t yaw = readI16Le(&frame.payload[4]);
        if (!axisIsValid(vx) || !axisIsValid(vy) || !axisIsValid(yaw)) {
            taskENTER_CRITICAL();
            stats_.payload_errors++;
            taskEXIT_CRITICAL();
            return;
        }

        RemoteMotion motion;
        motion.command.vx = static_cast<float>(vx) / static_cast<float>(kAxisWireLimit);
        motion.command.vy = static_cast<float>(vy) / static_cast<float>(kAxisWireLimit);
        motion.command.yaw = static_cast<float>(yaw) / static_cast<float>(kAxisWireLimit);
        motion.deadman = (frame.payload[6] & kDeadmanFlag) != 0U;

        // 接收任务只更新邮箱，不在这里直接调用 HexapodController。
        taskENTER_CRITICAL();
        latest_motion_ = motion;
        last_control_ms_ = now_ms;
        has_control_ = true;
        taskEXIT_CRITICAL();
        return;
    }

    if (frame.type == MessageType::Action) {
        if (frame.payload_size != kActionPayloadBytes) {
            taskENTER_CRITICAL();
            stats_.payload_errors++;
            taskEXIT_CRITICAL();
            return;
        }

        const RemoteAction action = static_cast<RemoteAction>(frame.payload[0]);
        if (!actionIsValid(action)) {
            taskENTER_CRITICAL();
            stats_.payload_errors++;
            taskEXIT_CRITICAL();
            return;
        }

        // 相同动作短时间重复发送时只执行一次。
        taskENTER_CRITICAL();
        const bool duplicate =
            has_action_sequence_ &&
            frame.sequence == last_action_sequence_ &&
            action == last_action_ &&
            static_cast<uint32_t>(now_ms - last_action_ms_) <= kActionDuplicateWindowMs;
        if (!duplicate) {
            pending_actions_ |= actionBit(action);
            last_action_sequence_ = frame.sequence;
            last_action_ms_ = now_ms;
            last_action_ = action;
            has_action_sequence_ = true;
        }
        taskEXIT_CRITICAL();
        return;
    }

    if (frame.type != MessageType::Heartbeat) {
        taskENTER_CRITICAL();
        stats_.payload_errors++;
        taskEXIT_CRITICAL();
    }
    // Heartbeat 不更新时间戳，防止旧的非零运动命令被错误延长。
}

// 复制最新命令，并根据接收时间计算链路是否在线。
RemoteSnapshot RemoteReceiver::snapshot(uint32_t now_ms) const
{
    RemoteSnapshot result;
    bool has_control = false;
    uint32_t timeout_ms = 0U;

    taskENTER_CRITICAL();
    result.motion = latest_motion_;
    result.last_control_ms = last_control_ms_;
    has_control = has_control_;
    timeout_ms = control_timeout_ms_;
    taskEXIT_CRITICAL();

    result.connected = has_control &&
                       static_cast<uint32_t>(now_ms - result.last_control_ms) <= timeout_ms;
    if (!result.connected) {
        result.motion.command = {};
        result.motion.deadman = false;
    }
    return result;
}

// 原子取走动作位图，并按停止优先顺序返回一个动作。
RemoteAction RemoteReceiver::takeAction()
{
    taskENTER_CRITICAL();
    const uint8_t actions = pending_actions_;
    pending_actions_ = 0U;
    taskEXIT_CRITICAL();

    // 同一控制周期内安全动作优先，避免先解锁再处理停止。
    if ((actions & actionBit(RemoteAction::Stop)) != 0U) return RemoteAction::Stop;
    if ((actions & actionBit(RemoteAction::Disarm)) != 0U) return RemoteAction::Disarm;
    if ((actions & actionBit(RemoteAction::StandRecover)) != 0U) return RemoteAction::StandRecover;
    if ((actions & actionBit(RemoteAction::Arm)) != 0U) return RemoteAction::Arm;
    return RemoteAction::None;
}

// 更新STM32侧命令看门狗时间。
void RemoteReceiver::setControlTimeoutMs(uint32_t timeout_ms)
{
    if (timeout_ms == 0U) return;
    taskENTER_CRITICAL();
    control_timeout_ms_ = timeout_ms;
    taskEXIT_CRITICAL();
}

// 在线程安全条件下读取超时时间。
uint32_t RemoteReceiver::controlTimeoutMs() const
{
    taskENTER_CRITICAL();
    const uint32_t timeout = control_timeout_ms_;
    taskEXIT_CRITICAL();
    return timeout;
}

// 在线程安全条件下复制调试统计。
RemoteLinkStats RemoteReceiver::stats() const
{
    taskENTER_CRITICAL();
    const RemoteLinkStats copy = stats_;
    taskEXIT_CRITICAL();
    return copy;
}

// 清除解析器、命令邮箱、动作邮箱和统计值。
void RemoteReceiver::reset()
{
    parser_.reset();
    taskENTER_CRITICAL();
    latest_motion_ = {};
    last_control_ms_ = 0U;
    last_feed_ms_ = 0U;
    pending_actions_ = 0U;
    last_action_sequence_ = 0U;
    last_action_ms_ = 0U;
    last_action_ = RemoteAction::None;
    has_control_ = false;
    has_feed_ = false;
    has_action_sequence_ = false;
    stats_ = {};
    taskEXIT_CRITICAL();
}

} // namespace remote_control
