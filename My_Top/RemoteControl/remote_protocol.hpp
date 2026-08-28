#pragma once

#include "remote_types.hpp"

#include <cstdint>

namespace remote_control {

constexpr uint8_t kFrameStart1 = 0xA5U;                      // 帧头第1字节
constexpr uint8_t kFrameStart2 = 0x5AU;                      // 帧头第2字节
constexpr uint16_t kMaxPayloadBytes = 64U;                   // 最大业务负载

// 解析成功后输出的逻辑帧，不依赖编译器结构体对齐。
struct RemoteFrame {
    MessageType type = MessageType::Heartbeat;                // 业务消息类型
    uint16_t sequence = 0U;                                   // 发送端帧序号
    uint16_t payload_size = 0U;                              // 实际负载长度
    uint8_t payload[kMaxPayloadBytes] = {};                  // 已去除帧头和CRC的数据
};

enum class ParseResult : uint8_t {
    Incomplete = 0U,                                         // 还需要更多字节
    FrameReady,                                              // 得到一帧完整有效数据
    BadCrc,                                                  // CRC16 不匹配
    BadVersion,                                              // 协议版本不支持
    BadLength,                                               // 负载长度超过限制
};

// 逐字节状态机，可处理任意拆包、粘包和帧间噪声。
class RemoteProtocolParser {
public:
    // 创建后处于等待帧头状态。
    RemoteProtocolParser();

    // 丢弃当前不完整帧，重新等待帧头。
    void reset();

    // 当前已经收到部分帧时返回 true。
    bool inProgress() const;

    // 输入一个字节；仅 FrameReady 时 output 有效。
    ParseResult input(uint8_t byte, RemoteFrame& output);

    // CRC16-CCITT-FALSE：poly=0x1021、init=0xFFFF。
    static uint16_t crc16(const uint8_t* data, uint16_t size);

private:
    enum class State : uint8_t {
        WaitStart1 = 0U,                                     // 等待0xA5
        WaitStart2,                                          // 已收到0xA5，等待0x5A
        ReadBody,                                            // 接收固定字段、负载和CRC
    };

    static constexpr uint16_t kFixedBodyBytes = 6U;           // version、type、seq、length
    static constexpr uint16_t kCrcBytes = 2U;
    static constexpr uint16_t kBodyBufferBytes =
        kFixedBodyBytes + kMaxPayloadBytes + kCrcBytes;

    State state_ = State::WaitStart1;                         // 当前解析阶段
    uint8_t body_[kBodyBufferBytes] = {};                    // 不含两字节帧头
    uint16_t received_body_bytes_ = 0U;                      // 已接收正文长度
    uint16_t expected_body_bytes_ = 0U;                      // 解析长度字段后确定
};

} // namespace remote_control
