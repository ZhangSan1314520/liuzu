# RTT 输出：只看这一页

使用现有 SWDIO、SWCLK、GND、VTref 四根线，日志显示在 VS Code 底部终端。不需要串口线，不需要 RTT Viewer。

## 1. 怎么看输出

1. 使用 VS Code 的 **WSL: dev** 窗口打开本工程。现有调试工具都在 WSL 中。
2. 让 WSL 识别 CMSIS-DAP。Windows 插上 USB 不等于 WSL 已经能用，见下方说明。
3. 左侧打开“运行和调试”，选择 **RTT 日志（CMSIS-DAP）**，按 **F5**。
4. 第一次会编译、下载并停在 `main`，再按一次 **F5** 继续运行。
5. 打开底部“终端”，从终端列表选择 **RTT 日志**。这里每秒显示测试消息；不是“输出”或“调试控制台”。

已经在 `Task_Test.cpp` 加入测试：

```text
RTT 已启动
RTT 正常，系统节拍=...
```

启动调试会复位并下载固件，运行后会执行原有任务。首次验证请先断开舵机动力电源、保留主控供电。

## 2. 你自己的代码怎么打印

在任务所在的 `.cpp` 引入头文件，然后直接调用；不用单独初始化：

```cpp
#include "rtt_log.hpp"

void print_angle(float angle_deg) {
    rtt_printf("角度=%.2f 度\r\n", static_cast<double>(angle_deg)); // 在 RTT 终端输出
}
```

- 支持 `%d`、`%lu`、`%s`、`%.2f` 等项目已有格式。
- 原来的 `printf()` 仍走串口；需要 RTT 输出的地方使用 `rtt_printf()`。
- 只在任务中调用，每条最多 255 字节，超长截断；中断调用返回 -1。
- 输出缓冲共 1024 字节，满了丢弃新日志，不等待电脑。日志可能丢失，不用于可靠数据存储。
- 先用每秒 1～10 次打印，别在高速控制循环里每次都打印。

## 3. 接入了哪些文件

| 文件 | 用途 |
|---|---|
| `SEGGER/SEGGER_RTT.c`、`.h`、`SEGGER_RTT_ConfDefaults.h` | 官方 RTT 底层，通常不用看 |
| `SEGGER/SEGGER_RTT_Conf.h` | 本工程缓冲大小、非阻塞和 M7 内存屏障配置 |
| `rtt_log.hpp` / `rtt_log.cpp` | 你使用的 `rtt_printf()` 接口和实现 |
| `openocd_rtt.cfg` | 独立的 CMSIS-DAP 四线调试配置 |
| 工程 `.vscode/launch.json` | 新增 RTT 日志入口，保留原入口 |
| `Task_Test.cpp` | 每秒一次的输出示例，可按需要移除 |

现有 STM32 for VSCode 配置已包含 `My_Top/**`，通过插件构建时应收集新源码。若出现找不到 `rtt_printf` / `SEGGER_RTT_Write` 的链接错误，检查插件的源文件列表是否已刷新，并用插件重新构建；直接调用旧 `STM32Make.make` 不会自动包含新文件。本次没有修改它。

CubeMX 无须额外设置 RTT。如果重新初始化 VS Code 插件覆盖了 `launch.json`，在原 OpenOCD 调试条目中恢复以下属性即可（嵌入原 JSON，注意逗号）：

```json
"rttConfig": {
    "enabled": true,
    "address": "auto",
    "polling_interval": 20,
    "rtt_start_retry": 500,
    "decoders": [{"label": "RTT 日志", "port": 0, "type": "console"}]
}
```

## 4. WSL 看不到 DAP 怎么办

Windows 已安装 usbipd-win。插好调试器后，在 Windows PowerShell 执行：

```powershell
usbipd list
```

作用：列出 USB 设备；原因：找出真实 CMSIS-DAP 的 BUSID；结果：获得类似 `1-2` 的编号。不要选键盘、鼠标等“USB 输入设备”，除非已通过产品信息确认它就是 DAP。

下面 `1-2` 只是示例，必须换成实际编号。首次共享需要管理员 PowerShell：

```powershell
usbipd bind --busid 1-2
```

作用：允许该调试器转交 WSL；原因：默认 USB 不共享；结果：该设备成为可附加状态。

然后在 PowerShell 执行：

```powershell
usbipd attach --wsl --busid 1-2
```

作用：把该调试器连接到 WSL；原因：本工程 OpenOCD 在 WSL 中；结果：WSL 可以使用该 USB 设备，附加期间 Windows 工具不能同时使用它。拔插或重启后可能需要再次附加。

## 环境与验证

2026-09-11 检查：已存在 Cortex-Debug 1.12.1、OpenOCD 0.12.0 和 ARM GCC；已补装原配置缺少的 `gdb-multiarch`。不需要 CubeCLT。

RTT 控制块及缓冲沿用当前链接脚本的 `.bss`，位于不经过 D-Cache 的 DTCM。移植到其他工程或修改链接脚本时需要重新确认内存位置。

官方源文件来自 [SEGGER RTT](https://github.com/SEGGERMicro/RTT)，按 2026-09-11 获取版本保留原样；许可证位于 `SEGGER/LICENSE.md`。只引入日志核心，未引入 J-Link 驱动或替换现有格式库。原厂源码注释保留英文，本工程封装及配置使用中文。

软件已编译链接验证；当前未读取到板上真实日志，需 DAP 被 WSL 识别后再实测。检查版产物放在 `build/rtt-check/`，VS Code 日常使用 `build/debug/liuzu.elf`。
