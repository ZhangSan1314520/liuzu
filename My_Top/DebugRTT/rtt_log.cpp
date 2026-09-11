#include "rtt_log.hpp"
#include "SEGGER/SEGGER_RTT.h"
#include "stm32h7xx.h"
#include "../../Lib/serial/printf.h"

int rtt_printf(const char* format, ...) {
    if (format == nullptr || __get_IPSR() != 0U) return -1; // 格式化日志只在任务中使用

    char text[256]; // 每次调用独立，避免多个任务覆盖格式化结果
    va_list args;
    va_start(args, format);
    const int length = vsnprintf_(text, sizeof(text), format, args); // 复用工程浮点格式库
    va_end(args);
    if (length <= 0) return length;

    const unsigned count = length < static_cast<int>(sizeof(text)) ? static_cast<unsigned>(length) : sizeof(text) - 1U;
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq(); // 仅保护初始化和短缓冲复制，格式化不在临界区内
    const unsigned written = SEGGER_RTT_Write(0, text, count); // 满缓冲丢弃，不等待电脑
    __set_PRIMASK(irq_state);
    return static_cast<int>(written);
}
