#pragma once

#include "remote_protocol.hpp"
#include "serial.hpp"

#include <cstdint>

namespace remote_control {

// 把 Serial 收到的任意字节块解析成“最新运动命令 + 一次性动作”。
class RemoteReceiver {
public:
    // 构造阶段只建立安全默认状态，不操作串口和调度器。
    RemoteReceiver();

    // 接管指定 Serial 的接收处理函数；必须在接收启动前调用，且不能同时用于 CLI。
    bool attach(Serial& serial);

    // 不使用 Serial 时可由一种传输层喂入字节；运行期间只能有一个 feed() 调用者。
    uint32_t feed(const uint8_t* data, uint16_t size, uint32_t now_ms);

    // 控制任务调用，返回一致的数据快照。
    RemoteSnapshot snapshot(uint32_t now_ms) const;

    // 取出一项待处理动作；安全动作会覆盖同批次中的解锁动作。
    RemoteAction takeAction();

    // 修改合法 Control 帧的超时时间；0会被拒绝。
    void setControlTimeoutMs(uint32_t timeout_ms);

    // 返回当前 Control 超时时间。
    uint32_t controlTimeoutMs() const;

    // 返回一份线程安全的链路统计快照。
    RemoteLinkStats stats() const;

    // 仅在接收尚未启动或已经停止时调用，不能与 feed() 并发。
    void reset();

private:
    // Serial接收任务的静态入口，把数据转给对应对象。
    static void serialCallback(DataPack_t* pack, Serial* serial, void* args);

    // 解释完整帧并更新运动邮箱或动作邮箱。
    void handleFrame(const RemoteFrame& frame, uint32_t now_ms);

    // 把解析错误计入对应统计项。
    void countParseResult(ParseResult result);

    Serial* serial_ = nullptr;                                // 当前绑定的唯一串口实例
    RemoteProtocolParser parser_;                             // 流式帧解析状态机
    RemoteMotion latest_motion_;                             // 最近合法运动命令
    uint32_t last_control_ms_ = 0U;                          // 最近 Control 帧时间
    uint32_t control_timeout_ms_ = kDefaultControlTimeoutMs; // STM32 侧看门狗
    uint32_t last_feed_ms_ = 0U;                             // 上一字节块的接收时间
    uint8_t pending_actions_ = 0U;                           // 尚未由控制任务取走的动作位
    uint16_t last_action_sequence_ = 0U;                     // 去除重复动作帧
    uint32_t last_action_ms_ = 0U;                           // 只在短时间内按序号去重
    RemoteAction last_action_ = RemoteAction::None;          // 上次收到的离散动作
    bool has_control_ = false;                               // 是否至少收到过一帧 Control
    bool has_feed_ = false;                                  // 是否收到过任意字节块
    bool has_action_sequence_ = false;                       // 动作序号是否已经建立
    RemoteLinkStats stats_;                                  // 接收统计
};

} // namespace remote_control
