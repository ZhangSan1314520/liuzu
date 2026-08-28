#pragma once

#include <cstdint>

namespace remote_control {

constexpr uint8_t kProtocolVersion = 1U;                      // 当前串口协议版本
constexpr uint16_t kAxisWireLimit = 1000U;                   // 线传摇杆绝对值上限
constexpr uint32_t kDefaultControlTimeoutMs = 300U;           // STM32 运动命令超时

// 串口帧的业务类型，数值同时被 ESP32-C3 固件使用。
enum class MessageType : uint8_t {
    Control = 0x01U,                                         // 三轴运动命令
    Action = 0x02U,                                          // 站立、解锁或停止
    Heartbeat = 0x03U,                                       // 仅表示链路存在，不延长运动命令
};

// 必须由用户明确触发的离散动作。
enum class RemoteAction : uint8_t {
    None = 0U,
    Arm = 1U,                                                 // 允许接收非零运动命令
    Disarm = 2U,                                              // 平滑停止并解除运动使能
    Stop = 3U,                                                // 用户停止请求，当前同样采用平滑停止
    StandRecover = 4U,                                       // 回默认站姿并清除 Hexapod 故障
};

// 与具体机器人无关的三轴归一化命令。
struct RemoteAxes {
    float vx = 0.0F;                                         // X方向，范围-1.0～1.0
    float vy = 0.0F;                                         // Y方向，范围-1.0～1.0
    float yaw = 0.0F;                                        // 原地转向，范围-1.0～1.0
};

// 接收层保存的最新运动命令。
struct RemoteMotion {
    RemoteAxes command;                                      // 已换算到 -1.0～1.0
    bool deadman = false;                                    // 网页是否仍允许运动
};

// 控制任务一次性取得的线程安全快照。
struct RemoteSnapshot {
    RemoteMotion motion;
    uint32_t last_control_ms = 0U;                            // 最近合法 Control 帧时间
    bool connected = false;                                  // Control 帧是否仍在超时窗口内
};

// 用于定位接线、协议版本和 CRC 问题的累计统计。
struct RemoteLinkStats {
    uint32_t received_bytes = 0U;                             // 串口累计字节数
    uint32_t valid_frames = 0U;                              // 完整合法帧数量
    uint32_t crc_errors = 0U;                                // CRC错误数量
    uint32_t version_errors = 0U;                            // 协议版本错误数量
    uint32_t length_errors = 0U;                             // 帧长度错误数量
    uint32_t payload_errors = 0U;                            // 业务负载错误数量
    uint32_t assembly_resets = 0U;                            // 帧间隔过长而放弃的不完整帧
};

// Hexapod 遥控适配层的安全状态。
enum class RemoteControlState : uint8_t {
    WaitingForStand = 0U,                                    // 已初始化，但尚未执行默认站姿
    Standing,                                                // 舵机正在执行默认站姿动作
    Disarmed,                                                // 已站立，禁止非零运动
    Armed,                                                   // 已解锁，可执行运动命令
    Fault,                                                   // 六足控制器出错，等待 StandRecover
};

// 每次执行遥控控制循环后的结果。
enum class RemoteControlStatus : uint8_t {
    Ok = 0U,                                                  // 本周期正常
    NotInitialized,                                          // 遥控适配层尚未初始化
    WaitingForStand,                                         // 等待用户执行站立复位
    Standing,                                                // 站立动作仍在计时
    StandCompleted,                                          // 站立等待门禁已经结束
    Disarmed,                                                // 禁止执行运动命令
    Armed,                                                   // 已允许执行运动命令
    LinkTimeout,                                             // Control帧接收超时
    ArmRejected,                                             // 解锁条件不满足
    StandRejected,                                           // 站立条件不满足
    ControllerError,                                         // 可恢复的控制参数错误
    Fault,                                                   // 六足控制器故障
};

} // namespace remote_control
