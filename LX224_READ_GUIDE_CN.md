# LX224 代码阅读与验证指南

本文档对应当前工程中的 LX224 驱动实现。当前版本已经把 LX224 的 UART 收发从 DMA 改为中断模式：

- 发送：`HAL_UART_Transmit_IT()`
- 接收：`HAL_UARTEx_ReceiveToIdle_IT()`
- 任务等待：FreeRTOS 二值信号量
- 总线方向：独立的 TXEN/RXEN GPIO

阅读目标不是一次记住所有代码，而是先建立一条完整调用链，再逐层理解协议、总线和中断回调。

---

## 1. 先建立整体概念

整个模块分为四层：

```text
Task_Test / 运动控制任务
        ↓
Servo_Manager：腿、关节、角度等应用概念
        ↓
LX224_Bus：协议组帧、方向切换、UART收发、超时和回包解析
        ↓
STM32 HAL：USART中断、GPIO、FreeRTOS信号量
        ↓
LX224物理舵机
```

六条腿分别使用六个 UART，每条物理总线上有三个舵机。因为是六条相互独立的总线，所以每条总线都可以使用舵机 ID `1、2、3`，不会互相冲突。

---

## 2. 文件清单与职责

建议先知道每个文件负责什么，不要一开始逐行阅读全部代码。

| 文件 | 作用 |
|---|---|
| `My_Top/Task/Task_Launch.cpp` | 创建系统初始化任务和测试任务 |
| `My_Top/Task/Task_SystemInit.cpp` | 初始化时间、CLI 和 `g_servo_mgr` |
| `My_Top/Task/Task_Test.cpp` | 当前实际调用 LX224 的测试入口 |
| `My_Top/System/bsp.hpp` | 六条腿与 UART 外设的对应关系 |
| `My_Top/LX224/Servo/LX224_Types.hpp` | 总线配置、舵机状态结构体 |
| `My_Top/LX224/Servo/LX224_Protocol.hpp` | 指令码、广播 ID、校验和算法 |
| `My_Top/LX224/Servo/LX224_Bus.hpp` | 单条 LX224 总线类的接口和成员变量 |
| `My_Top/LX224/Servo/LX224_Bus.cpp` | 组帧、UART中断收发、方向切换和回包解析 |
| `My_Top/LX224/Servo_Control/Servo_Manager.hpp` | 六条总线的应用层接口 |
| `My_Top/LX224/Servo_Control/Servo_Manager.cpp` | 腿/关节映射、角度转换和六路总线初始化 |
| `Core/Src/usart.c` | CubeMX 生成的 UART 参数和 NVIC 配置 |
| `Core/Src/stm32h7xx_it.c` | UART IRQHandler，最终调用 HAL 中断处理函数 |

---

## 3. 推荐阅读顺序

不要从最长的 `LX224_Bus.cpp` 第一行直接往下硬读。按下面顺序阅读，每一步都做一个小验证。

---

## 第一步：从任务入口看“谁在调用”

先看：

- [`My_Top/Task/Task_Launch.cpp`](My_Top/Task/Task_Launch.cpp)
- [`My_Top/Task/Task_SystemInit.cpp`](My_Top/Task/Task_SystemInit.cpp)
- [`My_Top/Task/Task_Test.cpp`](My_Top/Task/Task_Test.cpp)

### 3.1 任务创建顺序

`Task_Launch.cpp` 中创建两个相关任务：

```cpp
xTaskCreate(Task_SystemInit, "SystemInit", 256, NULL,
            osPriorityHigh, &SystemInitHandle);

xTaskCreate(Task_Test, "Test", 256, NULL,
            osPriorityLow, &TestHandle);
```

重要关系：

- `Task_SystemInit` 是高优先级。
- `Task_Test` 是低优先级。
- 系统初始化任务会先运行。
- `Task_Test` 还主动延时 1000ms，所以正常情况下总线已经初始化完成。

### 3.2 总线初始化入口

`Task_SystemInit.cpp` 中：

```cpp
if (!g_servo_mgr.init())
{
    printf("LX224 init failed\r\n");
}
```

这一步会初始化六个 `LX224_Bus` 对象、创建信号量并注册 UART 回调。

### 3.3 当前测试调用

`Task_Test.cpp` 当前主要调用：

```cpp
g_servo_mgr.move_single(0, 1, jiao, 100);
```

当前 `jiao = -40`，所以它代表：

```text
第0条腿
第1个关节
目标角度 -40°
运动时间 100ms
```

### 怎么验证第一步

1. 在 `Task_SystemInit()` 的 `g_servo_mgr.init()` 处打断点。
2. 确认 `g_servo_mgr.init()` 返回 `true`。
3. 在 `Task_Test()` 的 `move_single()` 处打断点。
4. 确认先命中初始化断点，再命中测试断点。

如果输出 `LX224 init failed`，先不要继续看协议，应检查 UART 句柄或初始化流程。

### 当前测试代码的注意事项

`Task_Test.cpp` 里手动设置六组 TXEN/RXEN 的代码已经不是必需的：

```cpp
HAL_GPIO_WritePin(L1_TXEN_GPIO_Port, L1_TXEN_Pin, GPIO_PIN_SET);
HAL_GPIO_WritePin(L1_RXEN_GPIO_Port, L1_RXEN_Pin, GPIO_PIN_RESET);
```

`LX224_Bus::set_dir()` 会自动管理方向。理解驱动时应把方向控制权视为属于 `LX224_Bus`，不要在其他任务里同时修改这些引脚。

---

## 第二步：看硬件映射

打开 [`My_Top/System/bsp.hpp`](My_Top/System/bsp.hpp)。

当前映射：

```cpp
#define LEG1_huart (&huart1)
#define LEG2_huart (&huart2)
#define LEG3_huart (&huart3)
#define LEG4_huart (&huart4)
#define LEG5_huart (&huart5)
#define LEG6_huart (&huart6)
```

在代码中 `leg_id` 从 0 开始，因此实际对应关系是：

| `leg_id` | `buses_[leg_id]` | 硬件 UART |
|---:|---:|---|
| 0 | `buses_[0]` | USART1 |
| 1 | `buses_[1]` | USART2 |
| 2 | `buses_[2]` | USART3 |
| 3 | `buses_[3]` | UART4 |
| 4 | `buses_[4]` | UART5 |
| 5 | `buses_[5]` | USART6 |

所以：

```cpp
move_single(0, 1, ...)
```

最终走 USART1，而不是数组中的“第1条腿”。

### 怎么验证第二步

1. 在 `Servo_Manager::init()` 中观察 `cfg0.huart`。
2. 它应该等于 `&huart1`。
3. 在 `LX224_Bus::send_frame()` 中观察 `cfg_.huart->Instance`。
4. 第0条腿应该是 `USART1`。

硬件上用逻辑分析仪测量第0条腿对应的 TX 线路，不要测 UART7；UART7 是 CLI 输出。

---

## 第三步：看配置结构体和状态结构体

打开 [`My_Top/LX224/Servo/LX224_Types.hpp`](My_Top/LX224/Servo/LX224_Types.hpp)。

### 3.1 `LX224_BusCfg`

它描述一条物理总线需要的全部硬件信息：

```cpp
struct LX224_BusCfg
{
    UART_HandleTypeDef* huart;
    GPIO_TypeDef* txe_port;
    uint16_t txe_pin;
    GPIO_TypeDef* rxe_port;
    uint16_t rxe_pin;
    uint32_t tx_timeout_ms;
    uint32_t rx_timeout_ms;
    uint32_t dir_switch_delay_us;
};
```

理解它的方式：

- `huart`：这条总线使用哪个串口。
- `txe_*`：发送驱动器使能。
- `rxe_*`：接收驱动器使能。
- `tx_timeout_ms`：发送中断迟迟不完成时最多等多久。
- `rx_timeout_ms`：读取命令最多等待舵机回复多久。
- `dir_switch_delay_us`：半双工发送/接收切换时的硬件稳定时间。

### 3.2 `LX224_ServoState`

它是上层保存舵机状态的容器，例如位置、角度、电压、温度和负载状态。它不是 UART 接收帧本身。

### 怎么验证第三步

在 `Servo_Manager::init()` 中观察 `cfg0`：

```text
huart               = &huart1
tx_timeout_ms       = 50
rx_timeout_ms       = 50
dir_switch_delay_us = 200
```

如果发送正常但读取经常丢帧，重点用逻辑分析仪检查 `dir_switch_delay_us = 200` 是否太长，导致舵机已经开始回复而 MCU 还没进入接收状态。

---

## 第四步：看协议常量和校验和

打开 [`My_Top/LX224/Servo/LX224_Protocol.hpp`](My_Top/LX224/Servo/LX224_Protocol.hpp)。

### 4.1 指令码

例如：

```cpp
MOVE_TIME_WRITE = 1;
POS_READ        = 28;
LOAD_UNLOAD_WRITE = 31;
```

上层函数最终只是把不同的命令码和参数交给同一个 `transceive()`。

### 4.2 帧格式

发送帧格式：

```text
55 55 | ID | Length | Cmd | Param0 ... ParamN | Checksum
```

代码中总帧长：

```cpp
frame_len = len + 3;
```

### 4.3 校验和

```cpp
inline uint8_t checksum(const uint8_t* data, uint8_t len)
{
    uint16_t sum = 0;
    for (uint8_t i = 0; i < len; i++)
        sum += data[i];

    return static_cast<uint8_t>(~sum);
}
```

计算范围从 ID 开始，不包含两个 `0x55` 帧头，也不包含校验字节自身。

### 当前测试命令的预期帧

当前调用：

```cpp
g_servo_mgr.move_single(0, 1, -40, 100);
```

默认 ID 表中，第0条腿第1个关节的 ID 是 2。

角度转换：

```text
(-40 + 120) / 240 × 1000 = 333
333 = 0x014D
```

时间：

```text
100ms = 0x0064
```

所以参数按小端排列为：

```text
4D 01 64 00
```

完整预期帧：

```text
55 55 02 07 01 4D 01 64 00 43
```

校验计算：

```text
02 + 07 + 01 + 4D + 01 + 64 + 00 = BC
~BC = 43
```

### 怎么验证第四步

方法一：调试器

1. 在 `LX224_Bus::send_frame()` 调用 `HAL_UART_Transmit_IT()` 前打断点。
2. 查看 `tx_buf_` 的十六进制内容。
3. 当前测试应当看到：

```text
55 55 02 07 01 4D 01 64 00 43
```

方法二：逻辑分析仪

USART1 当前配置为：

```text
115200 baud
8 data bits
No parity
1 stop bit
```

即常说的 `115200 8N1`。解码结果应与上面的10字节一致。

---

## 第五步：看 `Servo_Manager`

先看：

- [`My_Top/LX224/Servo_Control/Servo_Manager.hpp`](My_Top/LX224/Servo_Control/Servo_Manager.hpp)
- [`My_Top/LX224/Servo_Control/Servo_Manager.cpp`](My_Top/LX224/Servo_Control/Servo_Manager.cpp)

建议按这个函数顺序阅读：

```text
Servo_Manager::init()           第5行
Servo_Manager::get_id()         第102行
Servo_Manager::move_single()    第120行
Servo_Manager::read_single_pos() 第133行
Servo_Manager::move_leg()       第164行
```

### 5.1 全局管理器

```cpp
Servo_Manager g_servo_mgr;
```

内部包含：

```cpp
LX224_Bus buses_[6];
uint8_t servo_ids_[18];
```

`servo_ids_` 的索引公式：

```cpp
servo_ids_[leg_id * 3 + joint_id]
```

例如：

```text
leg_id=0, joint_id=1
索引 = 0×3+1 = 1
默认ID = 2
```

### 5.2 角度转换

`move_single()` 接收的是人容易理解的角度：

```text
-120° 到 +120°
```

它转换成 LX224 协议值：

```text
0 到 1000
```

然后调用：

```cpp
return buses_[leg_id].move(id, protocol_val, time_ms);
```

### 怎么验证第五步

在 `move_single()` 中观察：

```text
leg_id       = 0
joint_id     = 1
id           = 2
angle_deg    = -40
protocol_val = 333
time_ms      = 100
```

如果舵机方向与机械期望相反，问题更可能在角度映射、安装方向或 ID 表，而不是 UART 层。

---

## 第六步：看 `LX224_Bus.hpp`

打开 [`My_Top/LX224/Servo/LX224_Bus.hpp`](My_Top/LX224/Servo/LX224_Bus.hpp)。

先把成员分成四组理解。

### 6.1 配置和方向

```cpp
LX224_BusCfg cfg_;
Dir dir_;
```

`Dir` 有三种状态：

```text
IDLE：TXEN和RXEN都关闭
TX：关闭接收，打开发送
RX：关闭发送，打开接收
```

### 6.2 数据缓冲区

```cpp
uint8_t tx_buf_[16];
uint8_t rx_buf_[16];
```

当前使用 UART IT 收发，CPU 在 UART 中断里访问这些数组，所以它们可以位于 DTCM，不再有 DMA 无法访问的问题。

### 6.3 完成状态和信号量

```cpp
volatile bool tx_done_;
volatile bool rx_done_;
volatile uint16_t rx_size_;

SemaphoreHandle_t tx_sem_;
SemaphoreHandle_t rx_sem_;
```

真正让任务等待和唤醒的是信号量。`tx_done_`、`rx_done_` 更像调试状态标志。

### 6.4 UART到对象的映射表

```cpp
static UART_HandleTypeDef* s_huarts_[8];
static LX224_Bus* s_buses_[8];
```

HAL 回调只提供 `UART_HandleTypeDef*`，不知道它属于哪个 C++ 对象。这个映射表负责完成：

```text
&huart1 → buses_[0]
&huart2 → buses_[1]
...
```

---

## 第七步：看总线初始化和回调注册

打开 [`My_Top/LX224/Servo/LX224_Bus.cpp`](My_Top/LX224/Servo/LX224_Bus.cpp)，先看这些位置：

```text
register_instance()       第11行
find_instance()           第19行
tx_cplt_trampoline()      第26行
rx_event_trampoline()     第31行
init()                    第36行
```

### 7.1 `init()` 做的事情

```text
保存 cfg
  ↓
设置默认超时
  ↓
创建 tx_sem 和 rx_sem
  ↓
把总线方向设置为 IDLE
  ↓
注册 UART → LX224_Bus 映射
  ↓
绑定 TxCpltCallback 和 RxEventCallback
```

关键代码：

```cpp
cfg_.huart->TxCpltCallback = tx_cplt_trampoline;
cfg_.huart->RxEventCallback = rx_event_trampoline;
```

因为 HAL 回调必须是普通函数或静态函数，不能直接绑定普通 C++ 成员函数，所以代码先进入静态 trampoline，再查表转发到具体对象。

### 怎么验证第七步

1. 在 `register_instance()` 打断点。
2. 初始化期间应该进入6次。
3. 依次观察 `huart1` 到 `huart6`。
4. 初始化结束后 `s_count_` 应为6。
5. 检查 `tx_sem_` 和 `rx_sem_` 都不是 `nullptr`。

不要反复调用 `g_servo_mgr.init()`。当前注册表没有去重逻辑，重复初始化会重复注册实例。

---

## 第八步：完整理解“写命令”调用链

以移动命令为例：

```text
Task_Test
  ↓
g_servo_mgr.move_single(0, 1, -40, 100)
  ↓
get_id()：获得 ID=2
  ↓
deg_to_protocol()：-40° → 333
  ↓
buses_[0].move(2, 333, 100)
  ↓
构造4字节参数 4D 01 64 00
  ↓
transceive(ID=2, Cmd=1, 参数, rx_len=0)
  ↓
send_frame()
  ↓
set_dir(TX)
  ↓
HAL_UART_Transmit_IT()
  ↓
wait_tx_done()：任务阻塞等待信号量
  ↓
USART发送完成中断
  ↓
HAL_UART_IRQHandler()
  ↓
TxCpltCallback
  ↓
tx_cplt_trampoline()
  ↓
on_tx_complete()
  ↓
xSemaphoreGiveFromISR(tx_sem_)
  ↓
任务恢复
  ↓
因为 rx_len=0，不等回复，set_dir(IDLE)
  ↓
move_single() 返回 true
```

### “中断发送”为什么函数仍然会等待

`HAL_UART_Transmit_IT()` 本身会立即返回，但 `transceive()` 随后执行：

```cpp
wait_tx_done(cfg_.tx_timeout_ms);
```

因此：

- CPU 不会忙等，其他 FreeRTOS 任务可以运行。
- 但是调用 `move_single()` 的这个任务，会等发送完成后才返回。
- 对上层来说，这是“同步接口”；底层传输方式是中断。

这种设计让 `tx_buf_` 的生命周期很安全：在函数返回前，发送已经完成。

### 怎么验证第八步

按下面顺序放断点：

1. `LX224_Bus::send_frame()` 中 `HAL_UART_Transmit_IT()` 前。
2. `LX224_Bus::on_tx_complete()`。
3. `transceive()` 中 `wait_tx_done()` 后。

预期顺序必须是：

```text
send_frame → on_tx_complete → wait_tx_done之后
```

如果没有进入 `on_tx_complete()`：

- 检查 UART 全局中断是否启用。
- 检查 `stm32h7xx_it.c` 是否调用 `HAL_UART_IRQHandler()`。
- 检查 `TxCpltCallback` 是否被其他模块覆盖。
- 检查 HAL 返回值是否为 `HAL_BUSY` 或 `HAL_ERROR`。

注意：在中断里停断点会改变总线时序。第一次确认回调可以用断点，之后最好改用逻辑分析仪或调试计数变量。

---

## 第九步：完整理解“读命令”调用链

以读取位置为例：

```text
read_single_pos()
  ↓
buses_[leg_id].read_pos()
  ↓
transceive(ID, POS_READ, 无发送参数, rx_len=2)
  ↓
先发送读命令
  ↓
等待发送完成
  ↓
set_dir(RX)
  ↓
HAL_UARTEx_ReceiveToIdle_IT(rx_buf_, 16)
  ↓
wait_rx_done()：任务等待
  ↓
舵机回复，UART产生RXNE/IDLE中断
  ↓
HAL_UART_IRQHandler()
  ↓
RxEventCallback(huart, size)
  ↓
rx_event_trampoline()
  ↓
on_rx_event(size)
  ↓
释放 rx_sem_
  ↓
任务恢复
  ↓
parse_response()
  ↓
检查帧头、ID、长度、命令和校验和
  ↓
复制2字节位置参数
  ↓
协议值转换成角度
```

### `ReceiveToIdle_IT` 的意义

舵机回包长度可能因命令不同而不同。`ReceiveToIdle_IT` 不必提前知道精确总长度：

- 收到字节时由 UART 中断搬入 `rx_buf_`。
- 总线出现空闲时产生 `RxEventCallback`。
- 回调参数 `size` 告诉代码实际收到多少字节。

### 怎么验证第九步

建议先只连接一个舵机，并测试：

```cpp
float angle = 0.0f;
bool ok = g_servo_mgr.read_single_pos(0, 1, angle);
```

依次观察：

1. `HAL_UARTEx_ReceiveToIdle_IT()` 返回 `HAL_OK`。
2. `on_rx_event(size)` 被调用。
3. `size` 至少为6，并且不大于16。
4. `rx_buf_[0]`、`rx_buf_[1]` 都是 `0x55`。
5. `rx_buf_[2]` 等于请求的舵机 ID。
6. `parse_response()` 返回 `true`。
7. `angle` 得到合理值。

如果完全收不到回包：

- 检查 TXEN 是否在发送完成后关闭。
- 检查 RXEN 是否打开。
- 检查舵机是否支持并启用了回复。
- 检查 200us 方向切换延时是否错过回复开头。
- 检查线路是否共地、收发方向是否接反。

如果能收到但 `parse_response()` 失败：

- 先记录 `rx_size_`。
- 按十六进制查看整个 `rx_buf_`。
- 判断是帧头、ID、命令、长度还是校验和不匹配。

---

## 第十步：看 UART 中断如何进入 HAL

打开：

- [`Core/Src/usart.c`](Core/Src/usart.c)
- [`Core/Src/stm32h7xx_it.c`](Core/Src/stm32h7xx_it.c)

USART1 当前参数：

```text
115200 baud
8位数据
1位停止位
无校验
TX/RX模式
```

CubeMX 已启用 UART 全局中断，并且中断处理函数中有：

```cpp
void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart1);
}
```

`HAL_UART_IRQHandler()` 负责检查 TXE、TC、RXNE、IDLE 和错误状态，再调用前面注册的完成回调。

UART 中断优先级为5，工程中的：

```cpp
configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5
```

因此当前 UART 回调可以调用 `xSemaphoreGiveFromISR()`。

---

## 4. `set_dir()`：半双工方向控制

LX224 总线不是普通全双工串口。驱动通过 TXEN/RXEN 控制外部收发器。

### 发送模式

```text
关闭RX
  ↓
等待 dir_switch_delay_us
  ↓
打开TX
```

### 接收模式

```text
关闭TX
  ↓
等待 dir_switch_delay_us
  ↓
打开RX
```

### 空闲模式

```text
关闭TX
关闭RX
```

### 怎么验证方向控制

用逻辑分析仪同时观察：

- UART TX
- TXEN
- RXEN

发送时应该看到：

```text
TXEN有效 → UART产生10字节 → UART最后停止位结束 → TXEN关闭
```

读命令还应看到：

```text
发送结束 → TXEN关闭 → RXEN打开 → 舵机开始回复
```

如果 TXEN 在最后一个停止位结束前关闭，最后一个字节会损坏。当前 HAL 的 `TxCpltCallback` 基于 TC 完成事件，正常情况下会在最后一位真正发送完以后触发。

---

## 5. 写命令和读命令的区别

### 写命令

例如：

```cpp
move()
set_load()
set_led()
```

调用 `transceive()` 时：

```cpp
rx_buf = nullptr;
rx_len = 0;
```

发送完成后直接返回，不启动接收。

### 读命令

例如：

```cpp
read_pos()
read_vin()
read_temp()
```

调用 `transceive()` 时传入接收目标和期望参数长度。发送读指令后会切换为 RX，等待舵机回复并解析。

---

## 6. 推荐的分阶段验证方法

不要一开始就同时测试18个舵机。按下面顺序逐步扩大范围。

### 阶段A：只验证初始化

目标：

```text
g_servo_mgr.init() 返回 true
s_count_ == 6
所有 tx_sem_ / rx_sem_ 有效
```

此阶段可以暂时不连接舵机。

### 阶段B：只验证一条总线发送

只连接第0条腿的一个舵机，执行：

```cpp
bool ok = g_servo_mgr.move_single(0, 1, -40.0f, 100);
```

验证：

```text
ok == true
逻辑分析仪得到 55 55 02 07 01 4D 01 64 00 43
on_tx_complete() 被调用
```

### 阶段C：验证一个舵机回复

```cpp
float angle = 0.0f;
bool ok = g_servo_mgr.read_single_pos(0, 1, angle);
```

验证 `on_rx_event()`、`rx_size_` 和 `parse_response()`。

### 阶段D：验证一条腿

```cpp
float angles[3] = {-20.0f, 0.0f, 20.0f};
bool ok = g_servo_mgr.move_leg(0, angles, 300);
```

注意：当前 `move_leg()` 是顺序调用三个 `move_single()`，不是三个舵机严格同时收到命令。

### 阶段E：验证六条总线

逐条把 `leg_id` 从0增加到5，确认 UART 和方向引脚映射都正确。不要一上来调用 `set_all_load(true)`，避免 ID、机械角度或接线错误导致18个舵机同时动作。

---

## 7. 常见失败位置和判断方法

| 现象 | 最可能停止的位置 | 检查内容 |
|---|---|---|
| `move_single()` 立即返回 false | `send_frame()` | HAL是否返回 `HAL_BUSY/HAL_ERROR` |
| 等待50ms后返回 false | `wait_tx_done()` | UART IRQ、TxCpltCallback、NVIC |
| 逻辑分析仪没有波形 | `set_dir(TX)` 或 UART引脚 | TXEN、GPIO复用、UART映射 |
| 帧能发但舵机不动 | 协议/硬件层 | ID、波特率、校验、供电、共地 |
| 写命令正常，读命令超时 | RX方向/回复时序 | RXEN、200us延时、舵机是否回复 |
| 收到数据但读取函数返回 false | `parse_response()` | 帧头、ID、命令、长度、校验 |
| 偶发 `HAL_BUSY` | 同一UART被重复使用 | 是否有两个任务同时调用同一条总线 |

---

## 8. 当前设计的并发限制

每条 `LX224_Bus` 只有一组：

```cpp
tx_buf_[16]
rx_buf_[16]
tx_sem_
rx_sem_
```

所以同一条总线不能被两个任务同时调用。否则可能出现：

- 第二个任务覆盖 `tx_buf_`。
- 信号量被错误的调用者取走。
- UART返回 `HAL_BUSY`。
- 回包被另一个命令解析。

六条不同总线理论上可以并行，因为每个 `buses_[i]` 有独立的 UART、缓冲区和信号量。

如果以后多个任务会控制同一条腿，应在 `LX224_Bus` 或 `Servo_Manager` 中增加互斥锁。

---

## 9. 当前最值得记住的五条调用链

### 初始化

```text
MX_FREERTOS_Init
→ MC_ScheduleStart
→ MC_TaskStart
→ Task_SystemInit
→ g_servo_mgr.init
→ buses_[0..5].init
```

### 单舵机运动

```text
move_single
→ get_id
→ deg_to_protocol
→ LX224_Bus::move
→ transceive
```

### 发送

```text
transceive
→ send_frame
→ set_dir(TX)
→ HAL_UART_Transmit_IT
→ wait_tx_done
```

### 发送完成中断

```text
USARTx_IRQHandler
→ HAL_UART_IRQHandler
→ tx_cplt_trampoline
→ on_tx_complete
→ xSemaphoreGiveFromISR
```

### 读取回复

```text
transceive
→ set_dir(RX)
→ HAL_UARTEx_ReceiveToIdle_IT
→ rx_event_trampoline
→ on_rx_event
→ parse_response
```

只要能在脑中说清这五条链路，整个 LX224 驱动的主体就已经理解了。

---

## 10. 建议的实际阅读清单

每完成一项再进入下一项：

- [ ] 看懂 `Task_Launch.cpp` 中两个任务的优先级。
- [ ] 确认 `Task_SystemInit.cpp` 调用了 `g_servo_mgr.init()`。
- [ ] 能解释 `move_single(0, 1, -40, 100)` 四个参数。
- [ ] 能从 `bsp.hpp` 找到第0条腿对应 USART1。
- [ ] 能从默认 ID 表算出第0条腿第1关节的 ID 是2。
- [ ] 能手工算出 -40° 对应协议值333。
- [ ] 能手工算出测试帧 `55 55 02 07 01 4D 01 64 00 43`。
- [ ] 能解释 `set_dir(TX/RX/IDLE)` 三种状态。
- [ ] 能解释为什么 `HAL_UART_Transmit_IT()` 返回后任务还要等信号量。
- [ ] 能从 `USART1_IRQHandler` 追踪到 `on_tx_complete()`。
- [ ] 能从 `ReceiveToIdle_IT` 追踪到 `parse_response()`。
- [ ] 能用逻辑分析仪验证 UART 数据和 TXEN/RXEN 时序。
- [ ] 能判断一次失败发生在应用层、协议层、UART层还是物理层。

完成以上清单后，再阅读剩余的 `set_id()`、`read_vin()`、`read_temp()` 等函数会很容易，因为它们只是不同的命令码、参数编码和结果解码。

