# 六足控制调用方法

## 工程里的单次测试入口

已在 `My_Top/Task/Task_Root_Control.cpp` 接入：

1. 等待初始化标志 `g_servo_init_state`：0 等待，1 成功后继续，2 失败后退出。不重复初始化总线；没有超时，标志一直为 0 就一直等待。
2. 检查六足配置，发送 `stand(2000)`，再等待 2100ms。
3. 用 `setCommand({0.0f, 0.10f, 0.0f})` 前进 5 秒。每轮延时 20ms，`update(dt)` 使用实际间隔，包含上次发送耗时，并非严格的 20ms 周期。
4. 调用 `stop()` 后继续更新，直到 `moving()` 为 false，结束测试并保持最后姿态。

RTT 只打印运行阶段和失败提示，不打印栈余量和耗时。参数直接写在调用处：修改 `setCommand()` 调整方向，修改 `pdMS_TO_TICKS(5000)` 调整前进时长。错误时终止测试，不自动恢复或卸力；控制异常后保持最后指令，不保证机械上已经静止。实际更新间隔超过默认 0.06 秒时也会退出测试，需要检查任务调度或串口耗时。

首次必须架空机器人。测试会真实发送运动命令，但不会额外改变舵机力矩开关；若舵机已卸力，需要先确认安全再按现有方法上力矩。写指令成功不代表舵机已实际到位。

`Task_Launch.cpp` 暂停创建原 `Task_Test`，保留其源代码，避免两个任务同时收发舵机总线；底层目前没有任务间互斥。控制任务栈调整为 1024 字（4KB）。

使用现有 STM32 插件构建，确保新增 `Task_Root_Control.cpp` 被收集。无需手改 `STM32Make.make`。

## 1. 初始化

必须先初始化舵机管理器，再初始化六足算法，最后发送默认站姿：

~~~cpp
#include "Servo_Manager.hpp"
#include "hexapod_controller.hpp"

bool initHexapod()
{
    if (!g_servo_mgr.init()) return false;
    if (!hexapod::g_hexapod_controller.init()) return false;

    // 首次测试必须架空机器人。
    return hexapod::g_hexapod_controller.stand(2000U) ==
           hexapod::ControlStatus::Ok;
}
~~~

init()只计算和检查，不发送舵机命令。stand()成功前不能行走。

## 2. 设置运动命令

vx、vy、yaw统一使用 -1.0～1.0：

~~~cpp
hexapod::MotionCommand command;
command.vx = 0.0F;
command.vy = 0.20F;  // 默认配置中，正Y为机器人前方
command.yaw = 0.0F;

if (!hexapod::g_hexapod_controller.setCommand(command)) {
    // 控制器未就绪、处于故障状态或命令无效。
}
~~~

常用示例：

~~~cpp
command = {0.0F,  0.20F, 0.0F};  // 前进
command = {0.0F, -0.20F, 0.0F};  // 后退
command = {0.20F, 0.0F,  0.0F};  // X方向横移
command = {0.0F,  0.0F,  0.2F};  // 原地旋转
command = {0.0F,  0.2F,  0.1F};  // 前进并转弯
~~~

首次架空测试建议使用0.10～0.20，不要直接使用1.0。

## 3. 周期调用

建议先使用20ms周期：

~~~cpp
void Task_Hexapod(void *argument)
{
    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        const hexapod::ControlStatus status =
            hexapod::g_hexapod_controller.update(0.02F);

        if (status != hexapod::ControlStatus::Ok) {
            // 保存status并停止设置新命令。
            // 故障后控制器不会继续推进步态，也不会自动卸力。
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20U));
    }
}
~~~

dt必须等于实际任务周期，且默认不能超过0.06秒。如果一次update()执行
超过20ms，先改为50ms周期，并调用update(0.05F)。

## 4. 停止和站立

正常减速停止：

~~~cpp
hexapod::g_hexapod_controller.stop();
~~~

stop()后必须继续周期调用update()。当moving()返回false时，平滑停止
完成。

强制回默认站姿：

~~~cpp
hexapod::ControlStatus status =
    hexapod::g_hexapod_controller.stand(1000U);
~~~

stand()会清除命令、机身偏移和步态相位。它用于上电站立和故障恢复，
不建议代替正常行走中的stop()。

## 5. 设置机身位置

只能在机器人停止时设置：

~~~cpp
hexapod::Position3f body = {0.0F, 0.0F, 10.0F};
bool ok = hexapod::g_hexapod_controller.setBodyPosition(body);
~~~

单位为毫米，正Z表示机身向上。新位置在下一次update()中检查可达性。

## 6. 修改配置

配置应在init()之前修改：

~~~cpp
hexapod::HexapodConfig config = hexapod::makeDefaultConfig();

config.legs[0].servo_direction[0] = -1.0F;
config.legs[0].servo_zero_rad[0] +=
    5.0F / 180.0F * hexapod::kPi;

config.max_stride_mm = 30.0F;
config.step_height_mm = 15.0F;

if (!hexapod::g_hexapod_controller.setConfig(config)) {
    // 配置无效。
}

if (!hexapod::g_hexapod_controller.init()) {
    // 默认站姿不可达或舵机角度超限。
}
~~~

setConfig()成功后必须重新调用init()和stand()。

## 7. 状态码

~~~text
Ok                执行成功
NotInitialized    尚未成功调用init()
NotReady          init()成功，但尚未成功执行stand()
InvalidArgument   dt无效、为零或过大
KinematicsError   足端不可达或逆运动学失败
JointLimitError   目标超过舵机安全限位
ServoError        舵机命令发送失败
Fault             上一次更新失败，等待stand()恢复
~~~

发生KinematicsError、JointLimitError或ServoError后：

1. 不要继续设置新命令。
2. 检查参数、机械干涉和通信。
3. 确认安全后调用stand()恢复。

## 8. 调试数据

~~~cpp
const hexapod::Position3f* feet =
    hexapod::g_hexapod_controller.footTargets();
const hexapod::JointAngles* joints =
    hexapod::g_hexapod_controller.jointTargets();
const float (*servos)[hexapod::kJointCount] =
    hexapod::g_hexapod_controller.servoTargetsDeg();
~~~

footTargets()是最新轨迹目标。jointTargets()和servoTargetsDeg()只保存
最近一次通过整帧检查的数据。

## 9. 首次调试顺序

1. 架空机器人。
2. 确认18个舵机ID、方向和六条总线。
3. 调用init()和stand(2000U)。
4. 使用0.10前进命令检查A/B三脚分组。
5. 再测试横移、旋转和混合运动。
6. 测量update()耗时和FreeRTOS任务栈余量。
7. 全部正确后再落地承重。

步态计算不使用动态内存，但局部数组会占用数百字节任务栈，必须实测
栈余量。
