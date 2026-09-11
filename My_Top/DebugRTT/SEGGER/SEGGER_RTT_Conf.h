#ifndef SEGGER_RTT_CONF_H
#define SEGGER_RTT_CONF_H

// 项目适配配置；同目录其他 SEGGER 文件保持官方原样。
#define SEGGER_RTT_MAX_NUM_UP_BUFFERS 1
#define SEGGER_RTT_MAX_NUM_DOWN_BUFFERS 1
#define BUFFER_SIZE_UP 1024
#define BUFFER_SIZE_DOWN 16
#define SEGGER_RTT_MODE_DEFAULT 0 // 满时整条丢弃，未连接调试器也不会卡住
#define RTT_USE_ASM 0 // 使用 C 实现，无须额外汇编源文件
#define RTT__DMB() __asm volatile ("dmb" ::: "memory") // M7 发布缓冲内容前保证写入顺序

// 现有链接脚本把 .bss 放入 DTCM，不受 D-Cache 影响。
// 改用其他 RAM 的项目需要重新确认缓存属性，不能直接照搬。
#define SEGGER_RTT_CPU_CACHE_LINE_SIZE 0

#endif
