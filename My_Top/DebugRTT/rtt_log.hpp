#pragma once

// 任务中调用，格式与 printf 相同，支持 %.2f；首次调用自动初始化。
// 返回写入字节数；满缓冲返回 0；空格式或中断调用返回 -1。
// 单条最多 255 字节，超长截断；禁止在中断中调用。
int rtt_printf(const char* format, ...) __attribute__((format(__printf__, 1, 2)));
