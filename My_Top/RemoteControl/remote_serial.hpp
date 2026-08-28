#pragma once

#include "serial.hpp"

namespace remote_control {

// 使用低带宽且不受 H7 DMA 内存区域影响的中断模式初始化遥控串口。
bool initRemoteSerial(Serial& serial, UART_HandleTypeDef* uart);

} // namespace remote_control
