# 六足三角步态控制模块

## 模块范围

本模块移植自参考项目的六足控制算法，包含：

- 六足机构默认尺寸和安装位置。
- 单腿三自由度正、逆运动学。
- 1/3/5 腿与 2/4/6 腿交替的三角步态。
- 直行、横移、原地旋转和平移转弯。
- 机构关节角到 LX224 舵机角度的零位、方向和限位转换。
- 通过现有 `Servo_Manager` 输出六条腿。

本模块不包含遥控器、机械臂、MPU9250 姿态控制和 DMP。

## 文件说明

- `hexapod_types.hpp`：公共类型、机构配置、腿安装参数和状态码。
- `hexapod_kinematics.hpp/.cpp`：单腿正运动学、逆运动学和工作空间检查。
- `tripod_gait.hpp/.cpp`：参考项目的转弯圆心算法和两组三角步态轨迹。
- `hexapod_controller.hpp/.cpp`：调用步态、转换舵机角并使用 `Servo_Manager` 下发。

## 默认腿编号

默认配置与参考项目一致：

```text
               机器人前方

          腿0             腿3
          腿1             腿4
          腿2             腿5
```

三角步态分组：

```text
A 组：腿0、腿2、腿4
B 组：腿1、腿3、腿5
```

## 默认舵机零位

默认零位来自参考项目：

```text
关节0：每条腿各自的安装朝向
关节1：90°
关节2：-40°
```

方向默认全部为 `+1`。如果实机方向不同，只修改配置：

```cpp
hexapod::HexapodConfig config = hexapod::makeDefaultConfig();

config.legs[0].servo_direction[0] = -1.0F;
config.legs[0].servo_zero_rad[0] += 5.0F / 180.0F * hexapod::kPi;

hexapod::g_hexapod_controller.setConfig(config);
hexapod::g_hexapod_controller.init();
```

`setConfig()` 后必须重新调用 `init()`。

## 最小调用示例

舵机管理器初始化完成后，初始化六足控制器：

```cpp
#include "hexapod_controller.hpp"

g_servo_mgr.init();
hexapod::g_hexapod_controller.init();
hexapod::g_hexapod_controller.stand(1000U);
```

控制任务建议先使用 20 ms 周期：

```cpp
void Task_Hexapod(void *argument)
{
    TickType_t last_wake = xTaskGetTickCount();
    const float dt_seconds = 0.02F;

    hexapod::MotionCommand command;
    command.vx = 30.0F;
    command.vy = 0.0F;
    command.yaw = 0.0F;
    hexapod::g_hexapod_controller.setCommand(command);

    while (true) {
        const hexapod::ControlStatus status = hexapod::g_hexapod_controller.update(dt_seconds);
        if (status != hexapod::ControlStatus::Ok) {
            hexapod::g_hexapod_controller.stop();
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20U));
    }
}
```

停止：

```cpp
hexapod::g_hexapod_controller.stop();
```

`stop()` 只把运动命令清零，下一次 `update()` 才会下发站立角度。

## 运动命令

为了保持参考项目行为，`vx、vy、yaw` 沿用原项目的输入尺度，不是严格物理单位：

```text
建议范围：-198 ~ 198
低速调试：10 ~ 30
最大步幅通常在命令约 60 时达到
继续增大命令会缩短完整步态周期
```

示例：

```cpp
command = {30.0F, 0.0F, 0.0F};   // X 方向移动
command = {0.0F, 30.0F, 0.0F};   // Y 方向移动
command = {0.0F, 0.0F, 20.0F};   // 原地旋转
command = {30.0F, 0.0F, 10.0F};  // 前进并转弯
```

## 实机调试顺序

1. 机器人架空，暂时不要让足端接触地面。
2. 先调用 `stand(2000)`，确认六条腿不会撞击机构。
3. 分别检查六条腿的髋、膝、踝方向。
4. 若方向错误，修改对应 `servo_direction` 为 `-1`。
5. 若站立角偏移，修改对应 `servo_zero_rad`。
6. 使用 `10~20` 的小命令测试三角步态。
7. 确认腿编号和相位正确后再落地承重。

当前 `Servo_Manager::move_leg()` 会逐个等待三个舵机命令发送完成，建议先保持 20 ms 或更慢的任务周期。后续可增加每条腿三帧合并发送，进一步提高控制频率。
