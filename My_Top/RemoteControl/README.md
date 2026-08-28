# ESP32-C3 网页遥控的 STM32 端

## 1. 模块关系

~~~text
手机网页
   ↓ Wi-Fi HTTP
ESP32-C3
   ↓ UART二进制帧
Serial（中断收发）
   ↓ 任意长度字节块
RemoteProtocolParser
   ↓ 完整且CRC正确的帧
RemoteReceiver
   ↓ 最新命令快照/一次性动作
HexapodRemoteControl
   ↓
HexapodController → Servo_Manager → 18个舵机
~~~

串口接收任务只更新命令邮箱。只有一个六足控制任务可以调用
HexapodController，避免步态计算和舵机总线并发冲突。

当前工程只加入了遥控模块，没有改 Task_SystemInit、Task_Test 或自动启动
机器人。接线后还必须按照第 6、7 节完成应用接入，否则网页不会控制六足。

## 2. 建议阅读顺序

从底层往上看：

1. **remote_types.hpp**
   - 协议类型、运动命令、状态和统计。
2. **remote_protocol.hpp/.cpp**
   - 帧头搜索、拆包、粘包、长度和 CRC16。
3. **remote_serial.hpp/.cpp**
   - 用 UART 中断模式初始化项目已有的 Serial。
4. **remote_receiver.hpp/.cpp**
   - 解析业务负载，保存最新命令，处理 300 ms 超时。
5. **hexapod_remote_control.hpp/.cpp**
   - 站立、解锁、停止、失联和 Hexapod 故障状态。

## 3. 当前串口分配

工程现状：

| 串口 | 用途 |
|---|---|
| USART1～USART6 | 六条 LX224 舵机总线 |
| UART7 | 当前 CLI，PE7=RX，PE8=TX |

没有空闲的第八路串口。因此第一版使用 UART7 专门连接 ESP32-C3。

UART7 接入遥控后：

- 不要再调用 MC_Serial::init() 初始化同一个 UART7。
- UART7 不再接收交互式 CLI 命令。
- 不允许创建两个 Serial 对象同时绑定 UART7。
- 遥控使用 115200、8N1、ReceiveToIdle IT，不使用 DMA。
- 遥控专用接收缓冲为 1 KB，内部含 16 个 64 字节槽，队列最多积压 8 项。

## 4. 接线

~~~text
STM32 PE8 / UART7_TX  →  ESP32-C3 RX（示例GPIO4）
STM32 PE7 / UART7_RX  ←  ESP32-C3 TX（示例GPIO5）
STM32 GND             ↔  ESP32-C3 GND
~~~

两端都是 3.3 V 串口电平。第一次调试建议 ESP32-C3 单独用 USB 供电，只
连接 TX、RX 和公共地，避免舵机电源噪声导致 ESP32 重启。

## 5. 串口帧格式

~~~text
A5 5A | version:u8 | type:u8 | sequence:u16LE |
payload_length:u16LE | payload | crc16:u16LE
~~~

- version：当前为 1。
- payload_length：最大 64 字节。
- crc16：CRC16-CCITT-FALSE，覆盖 version 到 payload。
- 多字节整数全部使用小端。
- 不直接传输 C++ 结构体，不依赖编译器对齐。
- 一帧在串口线上停顿超过 10 ms 会放弃并重新找帧头，避免错误长度长期
  吞掉后续正常帧。

RemoteReceiver::feed() 是单生产者接口：运行时只能由 Serial 回调或另一种
传输层中的一个调用者喂入数据；attach() 和 reset() 只能在接收启动前调用。

### Control，type=0x01

负载固定 8 字节：

| 字节 | 内容 |
|---|---|
| 0～1 | vx，int16，-1000～1000 |
| 2～3 | vy，int16，-1000～1000 |
| 4～5 | yaw，int16，-1000～1000 |
| 6 | flags，bit0=网页允许运动 |
| 7 | 保留，当前为0 |

STM32 换算后得到 -1.0～1.0。只有合法 Control 帧才更新时间戳；
Heartbeat 不能延长旧的运动命令。

### Action，type=0x02

负载固定 1 字节：

| 值 | 动作 |
|---|---|
| 1 | Arm，解锁运动 |
| 2 | Disarm，平滑停止并解除使能 |
| 3 | Stop，网页停止按钮；当前底层行为同样是平滑停止 |
| 4 | StandRecover，回默认站姿并恢复故障 |

ESP32 会把动作重复三次，但使用同一序号；STM32 会去重。
去重只覆盖 100 ms 的重复发送窗口，ESP32 单独重启后可以重新建立序号。

## 6. 初始化

必须先初始化舵机，再初始化 UART7 遥控串口。不要同时初始化 CLI：

~~~cpp
#include "Servo_Manager.hpp"
#include "bsp.hpp"
#include "remote_serial.hpp"
#include "remote_receiver.hpp"
#include "hexapod_remote_control.hpp"

static Serial remote_serial;
static remote_control::RemoteReceiver remote_receiver;
static remote_control::HexapodRemoteControl remote_app(
    remote_receiver, hexapod::g_hexapod_controller);

bool initWebRemote()
{
    if (!g_servo_mgr.init()) return false;
    if (!remote_control::initRemoteSerial(remote_serial, CLI_huart)) return false;

    // 这里只验证 Hexapod 参数并绑定接收，不会驱动舵机。
    return remote_app.init(remote_serial, 300U, 1500U);
}
~~~

如果把这些对象定义在全局，构造函数不会驱动硬件；真正初始化仍由
initWebRemote() 完成。

STM32-for-VSCode.config.yaml 已配置 My_Top/** 自动收集。新增目录会在
下次“更新工程”时进入生成结果；本次没有手工修改你指定不能动的
STM32Make.make。

## 7. 唯一控制任务

启用网页遥控时，应完全删除或停用当前 Task_Test 中每 100 ms 执行的
read_all_positions()。推荐把该任务改为：

~~~cpp
#include "HAL_System.hpp"

void Task_Test(void* argument)
{
    vTaskDelay(pdMS_TO_TICKS(1000U));

    if (!initWebRemote()) {
        vTaskDelete(nullptr);
    }

    TickType_t last_wake = xTaskGetTickCount();
    while (true) {
        const uint32_t now_ms = HAL_System::get_tick_ms();
        const remote_control::RemoteControlStatus status =
            remote_app.update(now_ms, 0.02F);

        // WaitingForStand：等待网页点击“站立复位”。
        // Fault：检查 lastControllerStatus()，修复后再点击“站立复位”。
        (void)status;
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20U));
    }
}
~~~

Task_SystemInit 中不要再重复调用 g_servo_mgr.init() 和 MC_Serial::init()。
初始化只保留一个位置。

如果实测 18 个舵机发送一轮超过 20 ms，把任务周期统一改为 40 或
50 ms，并把 update() 的 dt_seconds 同步改为 0.04F 或 0.05F。

## 8. 安全流程

上电后的状态顺序：

~~~text
WaitingForStand
   └─ 链路在线、摇杆归零、deadman关闭、用户点击站立复位
Standing（等待设定动作时间再加100ms余量）
   └─ 计时结束；这表示允许继续，不代表读取舵机确认到位
Disarmed
   └─ 链路在线、摇杆归零、deadman开启、用户点击解锁
Armed
~~~

以下情况会请求平滑停止并回到 Disarmed：

- 300 ms 没有收到合法 Control 帧。
- Control 帧的 deadman 位清零。
- 网页点击停止或解除使能。
- ESP32 网页 250 ms 没有收到浏览器更新。

停止不会自动卸掉舵机力矩，否则机器人可能直接塌下。运动学、限位或
舵机发送失败会进入 Fault，只能由用户再次执行 StandRecover 恢复。

需要特别注意：

- 当前 Stop 和 Disarm 都调用 HexapodController::stop()，不是硬件急停。
- 最大命令从收到停止请求后约需 0.5 s 平滑归零；纯失联还要先等待最长
  300 ms 超时，因此最坏约 0.8 s 后才完全停止步态。
- Standing 已经把定时位置命令发给舵机，当前适配层不能中途取消该动作。
- 真机旁必须准备独立的舵机电源断电开关；网页红色按钮不能代替它。

## 9. 调试统计

~~~cpp
remote_control::RemoteLinkStats stats = remote_receiver.stats();

// stats.received_bytes
// stats.valid_frames
// stats.crc_errors
// stats.version_errors
// stats.length_errors
// stats.payload_errors
// stats.assembly_resets
~~~

完全没有字节先检查 TX/RX 是否交叉和是否共地；有字节但 CRC 持续增加，
再检查波特率、供电噪声和两端协议版本。
