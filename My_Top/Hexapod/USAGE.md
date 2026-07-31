# 六足控制最小调用方法

## 1. 初始化

必须先初始化现有舵机管理器，再初始化六足控制器：

```cpp
#include "Servo_Manager.hpp"
#include "hexapod_controller.hpp"

bool initHexapod()
{
    if (!g_servo_mgr.init()) {
        return false;
    }

    if (!hexapod::g_hexapod_controller.init()) {
        return false;
    }

    // 用 1 秒缓慢进入默认站立姿态。
    return hexapod::g_hexapod_controller.stand(1000U) ==
           hexapod::ControlStatus::Ok;
}
```

首次测试必须将机器人架空，避免零位或方向不一致导致机构碰撞。

## 2. 设置运动命令

控制器不依赖遥控器，直接设置运动命令即可：

```cpp
hexapod::MotionCommand command;
command.vx = 20.0F;
command.vy = 0.0F;
command.yaw = 0.0F;

hexapod::g_hexapod_controller.setCommand(command);
```

三个命令的含义：

```text
vx   ：机身 X 方向运动
vy   ：机身 Y 方向运动
yaw  ：绕机身 Z 轴旋转
```

为了保持参考项目行为，这些值沿用原算法的输入尺度，不是毫米每秒或弧度每秒。

建议调试范围：

```text
首次架空测试：10~20
正常允许范围：-198~198
```

常用命令：

```cpp
command = {20.0F, 0.0F, 0.0F};   // X 方向运动
command = {0.0F, 20.0F, 0.0F};   // Y 方向运动
command = {0.0F, 0.0F, 15.0F};   // 原地旋转
command = {20.0F, 0.0F, 10.0F};  // 移动并转弯

hexapod::g_hexapod_controller.setCommand(command);
```

## 3. 周期调用

当前舵机管理器逐个发送 18 个舵机命令，建议先使用 20 ms 控制周期：

```cpp
void Task_Hexapod(void *argument)
{
    TickType_t last_wake = xTaskGetTickCount();
    constexpr TickType_t task_period = pdMS_TO_TICKS(20U);
    constexpr float dt_seconds = 0.02F;

    while (true) {
        const hexapod::ControlStatus status =
            hexapod::g_hexapod_controller.update(dt_seconds);

        if (status != hexapod::ControlStatus::Ok) {
            // 清零运动命令，下一次成功更新时回到站立状态。
            hexapod::g_hexapod_controller.stop();
        }

        vTaskDelayUntil(&last_wake, task_period);
    }
}
```

传给 `update()` 的时间必须和任务实际周期一致：

```text
10 ms → update(0.01F)
20 ms → update(0.02F)
50 ms → update(0.05F)
```

控制器按真实时间推进步态相位，因此改变任务周期不会直接改变完整步态周期。

## 4. 停止和站立

停止行走：

```cpp
hexapod::g_hexapod_controller.stop();
```

`stop()` 只将运动命令清零，必须继续周期调用 `update()`，站立角度才会下发。

主动进入站立姿态：

```cpp
const hexapod::ControlStatus status =
    hexapod::g_hexapod_controller.stand(1000U);
```

参数 `1000U` 表示舵机使用 1000 ms 移动到默认站立角度。

## 5. 调整机身位置

设置机身相对默认站立位置的偏移：

```cpp
hexapod::Position3f body_position;
body_position.x = 0.0F;
body_position.y = 0.0F;
body_position.z = 10.0F;

hexapod::g_hexapod_controller.setBodyPosition(body_position);
```

单位为毫米。修改后由后续 `update()` 计算新的六腿目标角度。

## 6. 修改舵机方向和零位

如果实机方向或零位不一致，在控制器初始化前修改配置：

```cpp
hexapod::HexapodConfig config = hexapod::makeDefaultConfig();

// 示例：反转腿0髋关节方向。
config.legs[0].servo_direction[0] = -1.0F;

// 示例：腿0髋关节零位增加5度。
config.legs[0].servo_zero_rad[0] +=
    5.0F / 180.0F * hexapod::kPi;

hexapod::g_hexapod_controller.setConfig(config);
hexapod::g_hexapod_controller.init();
```

调用 `setConfig()` 后必须重新调用 `init()`。

数组下标定义：

```text
legs[0~5]              ：腿0到腿5
servo_direction[0~2]  ：髋、膝、踝方向
servo_zero_rad[0~2]   ：髋、膝、踝零位
```

## 7. 状态码

`update()` 和 `stand()` 返回 `ControlStatus`：

```text
Ok                 ：执行成功
NotInitialized     ：尚未调用 init()
InvalidArgument    ：调用周期参数无效
KinematicsError    ：足端超出工作空间或逆运动学失败
ServoError         ：舵机命令发送失败
```

## 8. 推荐调试顺序

1. 将机器人架空。
2. 调用 `init()`，但暂时不要发送行走命令。
3. 调用 `stand(1000U)`，检查六条腿默认站立姿态。
4. 检查每条腿三个关节的方向和零位。
5. 使用 `10~20` 的小命令测试直行。
6. 再测试横移、原地旋转和移动转弯。
7. 全部正确后再让机器人落地承重。
