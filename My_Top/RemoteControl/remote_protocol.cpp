#include "remote_protocol.hpp"

#include <cstring>

namespace remote_control {
namespace {

// 从协议的小端字节序读取16位整数。
uint16_t readU16Le(const uint8_t* data)
{
    return static_cast<uint16_t>(data[0]) |
           static_cast<uint16_t>(static_cast<uint16_t>(data[1]) << 8U);
}

} // namespace

// 构造时清空所有解析状态。
RemoteProtocolParser::RemoteProtocolParser()
{
    reset();
}

// 放弃当前内容并重新搜索帧头。
void RemoteProtocolParser::reset()
{
    state_ = State::WaitStart1;
    received_body_bytes_ = 0U;
    expected_body_bytes_ = 0U;
}

// 用于接收层判断是否存在等待完成的帧。
bool RemoteProtocolParser::inProgress() const
{
    return state_ != State::WaitStart1;
}

// 计算协议使用的 CRC16-CCITT-FALSE。
uint16_t RemoteProtocolParser::crc16(const uint8_t* data, uint16_t size)
{
    if (data == nullptr && size != 0U) return 0U;

    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 0U; i < size; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8U;
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) ? static_cast<uint16_t>((crc << 1U) ^ 0x1021U)
                                  : static_cast<uint16_t>(crc << 1U);
        }
    }
    return crc;
}

// 逐字节推进帧头、正文和CRC解析状态。
ParseResult RemoteProtocolParser::input(uint8_t byte, RemoteFrame& output)
{
    // 第一阶段：忽略噪声，寻找帧头第一个字节。
    if (state_ == State::WaitStart1) {
        if (byte == kFrameStart1) state_ = State::WaitStart2;
        return ParseResult::Incomplete;
    }

    // 第二阶段：确认帧头第二个字节；连续0xA5仍可作为新起点。
    if (state_ == State::WaitStart2) {
        if (byte == kFrameStart2) {
            state_ = State::ReadBody;
            received_body_bytes_ = 0U;
            expected_body_bytes_ = 0U;
        } else if (byte != kFrameStart1) {
            state_ = State::WaitStart1;
        }
        return ParseResult::Incomplete;
    }

    // 第三阶段：缓存正文，防止任何异常长度越过固定缓冲区。
    if (received_body_bytes_ >= sizeof(body_)) {
        reset();
        return ParseResult::BadLength;
    }
    body_[received_body_bytes_++] = byte;

    // 收齐固定字段后才能知道整帧还需要多少字节。
    if (received_body_bytes_ == kFixedBodyBytes) {
        if (body_[0] != kProtocolVersion) {
            reset();
            return ParseResult::BadVersion;
        }

        const uint16_t payload_size = readU16Le(&body_[4]);
        if (payload_size > kMaxPayloadBytes) {
            reset();
            return ParseResult::BadLength;
        }
        expected_body_bytes_ = kFixedBodyBytes + payload_size + kCrcBytes;
    }

    if (expected_body_bytes_ == 0U || received_body_bytes_ < expected_body_bytes_) {
        return ParseResult::Incomplete;
    }

    // 正文收齐后先校验CRC，再向上层输出业务帧。
    const uint16_t payload_size = readU16Le(&body_[4]);
    const uint16_t received_crc = readU16Le(&body_[kFixedBodyBytes + payload_size]);
    const uint16_t calculated_crc = crc16(body_, kFixedBodyBytes + payload_size);
    if (received_crc != calculated_crc) {
        reset();
        return ParseResult::BadCrc;
    }

    output.type = static_cast<MessageType>(body_[1]);
    output.sequence = readU16Le(&body_[2]);
    output.payload_size = payload_size;
    if (payload_size > 0U) std::memcpy(output.payload, &body_[kFixedBodyBytes], payload_size);

    reset();
    return ParseResult::FrameReady;
}

} // namespace remote_control
