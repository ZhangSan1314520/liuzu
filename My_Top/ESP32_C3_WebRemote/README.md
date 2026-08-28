# ESP32-C3 网页遥控固件

## 1. 文件用途

**ESP32_C3_WebRemote.ino** 是独立的 ESP32-C3 Arduino 固件，不属于
STM32 固件，也不会被 STM32 的 C++ 编译器收集。

它完成四件事：

1. 建立 Wi-Fi 热点。
2. 在 192.168.4.1 提供手机控制网页。
3. 把网页摇杆转换成带 CRC16 的 UART 二进制帧。
4. 网页失联 250 ms 后自动归零并发送 Disarm。

只使用 Arduino-ESP32 自带的 WiFi 和 WebServer，不需要安装额外库。

当前交付内容是“ESP32 固件 + STM32 遥控框架”。STM32 的任务和 UART7 CLI
没有被自动改动，必须先完成
../RemoteControl/README.md 的第 6、7 节接入，才能真正控制机器人。

## 2. 烧录

1. 在 Arduino IDE 2.x 的开发板管理器安装 **esp32 by Espressif Systems**。
2. 用 Arduino IDE 打开 ESP32_C3_WebRemote.ino。
3. SuperMini 一般可先选 **ESP32C3 Dev Module**；若卖家提供专用定义则按
   卖家说明选择。
4. 选择正确串口并烧录。
5. 首次测试让 ESP32-C3 通过 USB 单独供电。

代码只使用 Arduino-ESP32 2.x/3.x 都提供的常用接口。USB CDC 设置只影响
USB 调试串口，不影响 GPIO4/5 上的 Serial1。

如果开发板不是常见 SuperMini，先根据开发板引脚图修改：

~~~cpp
constexpr int kRobotUartRxPin = 4;
constexpr int kRobotUartTxPin = 5;
~~~

## 3. 接线

| ESP32-C3 | STM32H750 | 说明 |
|---|---|---|
| GPIO4 / RX | PE8 / UART7_TX | 接收 STM32 数据 |
| GPIO5 / TX | PE7 / UART7_RX | 发送遥控帧 |
| GND | GND | 必须公共地 |

不要把 TX 接 TX、RX 接 RX。两端串口均为 3.3 V 电平。

Wi-Fi 发射瞬间电流较大。正式装机时使用稳定电源，并做好舵机电源与
逻辑电源的去耦；不要直接假定 STM32 板上的普通 3.3 V 引脚能够可靠
给 ESP32-C3 供电。

只允许按开发板标注给 5V/VBUS 或 3V3 引脚供电，不能把舵机电池电压
直接接到 ESP32-C3。

## 4. 使用

烧录并重启后：

1. 手机连接热点 Hexapod-Control。
2. 默认密码是 hexapod123。
3. 浏览器打开 http://192.168.4.1。
4. 先架空机器人。
5. 点击“站立复位”。
6. 检查默认站姿正确后点击“解锁”。
7. 使用圆形摇杆控制平移，使用滑条控制转向。

网页上的文字只表示请求已经送到 ESP32。当前没有 STM32 状态回传，因此
“站立请求已发送”不等于舵机已经到位，“解锁请求已发送”也不等于 STM32
一定接受了解锁。

正式使用前修改：

~~~cpp
const char* kAccessPointName = "Hexapod-Control";
const char* kAccessPointPassword = "hexapod123";
~~~

热点密码至少 8 个字符。

## 5. 网页和链路保护

- 网页每 50 ms 把最新摇杆值发给 ESP32。
- ESP32 每 50 ms 把最新 Control 帧发给 STM32。
- 网页 250 ms 没有更新：ESP32 归零并发送 Disarm。
- STM32 300 ms 没有合法 Control 帧：STM32 再次平滑停止。
- 网页失焦、切到后台、触摸取消或关闭页面：立即请求 Stop。
- 点击停止后，后续每一帧 Control 都保持 deadman 关闭；即使一次 Stop
  动作帧丢失，也不会继续刷新已解锁的运动命令。
- 每个离散动作重复发送三次，序号相同，STM32 只执行一次。
- 热点最多允许一台 Wi-Fi 设备连接；同一手机上的多个页面还会使用会话
  租约，只有一个页面能控制。

CRC 只能检测串口传输错误，不是加密。无线访问安全依靠 Wi-Fi 热点密码。

网页 Stop/Disarm 目前都是步态平滑停止，不是断电急停。最大命令停止约需
0.5 s，纯失联还要加 STM32 的 300 ms 检测时间。真机旁必须另备舵机电源
断电开关。

## 6. 可修改参数

~~~cpp
constexpr uint32_t kControlPeriodMs = 50U;  // UART控制发送周期
constexpr uint32_t kWebTimeoutMs = 250U;    // 浏览器更新超时
constexpr uint32_t kUartBaud = 115200U;     // 必须与STM32一致
~~~

第一版不解析 STM32 返回内容。ESP32 会丢弃收到的串口字节，后续可在同一
帧协议上增加状态回传。

UART7 接入遥控后不能再由 STM32 CLI 占用，Task_Test 中原有的 18 舵机
周期读取也必须停用，具体见 ../RemoteControl/README.md。

## 7. 第一次真机测试

1. 机器人架空，舵机电源旁准备急停。
2. 只点击站立，先确认腿编号、机械零位和方向。
3. 解锁后只给 0.10～0.20 的小命令。
4. 分别测试前后、左右和原地旋转。
5. 关闭手机页面，确认机器人会平滑停止且不会卸力塌下。
6. 最后再让机器人落地承重。
