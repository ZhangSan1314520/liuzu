#include "remote_serial.hpp"

namespace remote_control {

// 用中断模式创建ESP32-C3专用UART通道。
bool initRemoteSerial(Serial& serial, UART_HandleTypeDef* uart)
{
    if (uart == nullptr) return false;

    Serial_Config config = {};
    config.rx_mode = Serial_Mode::IT;                         // 空闲中断接收，不依赖 DMA 可访问内存
    config.tx_mode = Serial_Mode::IT;                         // 遥控低带宽，中断发送已经足够
    // Serial队列保存的是缓冲区指针；1KB可提供16个64B槽，超过8项队列容量。
    config.rx_buf_size = 1024U;
    config.tx_buf_size = 512U;                               // 预留后续状态回传空间
    config.rx_pack_size = 64U;                               // 单次 ReceiveToIdle 最大接收长度
    config.tx_pack_size = 128U;                              // 单次发送数据上限
    config.rx_queue_len = 8U;                                // 队列满时由命令超时保护停机
    config.tx_queue_len = 8U;                                // 预留少量状态回传队列
    return serial.init("web_remote", &config, uart);
}

} // namespace remote_control
