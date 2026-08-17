# Hexapod 代码阅读指南

## 1. 这份文档解决什么问题

`Hexapod` 文件夹负责把“机器人想怎么移动”转换成“18 个舵机应该转到什么角度”。

第一次阅读时不要从三角函数和逆运动学公式开始。建议先看外部接口和完整数据流，再逐层进入步态和运动学公式。

本模块的主数据流是：

```text
MotionCommand(vx、vy、yaw)
        ↓
TripodGait 计算步态相位和六个足端目标(mm)
        ↓
HexapodKinematics 逆运动学
        ↓
六条腿的机构关节角(rad)
        ↓
HexapodController 处理机械零位、安装方向和限位
        ↓
6×3 个舵机目标角(°)
        ↓
Servo_Manager
        ↓
LX224_Bus
        ↓
六路 UART、18 个 LX224 舵机
```

这个文件夹不负责：

- 遥控器或网络通信；
- MPU9250姿态控制；
- UART和GPIO初始化；
- LX224协议组帧与底层收发；
- FreeRTOS任务创建。

## 2. 文件分别是什么

| 文件 | 职责 | 第一遍阅读重点 |
|---|---|---|
| `README.md` | 模块范围、腿编号、默认零位和快速说明 | 先建立整体印象 |
| `USAGE.md` | 初始化、站立、设置命令和周期调用示例 | 先知道外部应该怎么调用 |
| `hexapod_types.hpp` | 公共数据类型、机构参数、每腿配置和状态码 | 认清每个数据的单位和含义 |
| `hexapod_controller.hpp` | 最上层控制器接口 | 看外部能够调用哪些函数 |
| `hexapod_controller.cpp` | 串联步态、逆解、舵机角转换和发送 | 重点看 `update()` 主流程 |
| `tripod_gait.hpp` | 三角步态类的接口和内部状态 | 看输入、输出和保存的状态 |
| `tripod_gait.cpp` | 步态周期、转弯圆心、足端轨迹和六腿分组 | 先看 `update()`，再看两个计算函数 |
| `hexapod_kinematics.hpp` | 单腿正逆运动学接口 | 明确输入输出坐标和单位 |
| `hexapod_kinematics.cpp` | 三自由度单腿几何公式 | 最后再看公式推导 |

`.hpp` 主要放类型和类的声明，回答“有什么数据、能调用什么接口”。

`.cpp` 放函数实现，回答“这个接口内部具体怎么执行”。

## 3. 推荐阅读顺序

### 第一步：先看 `USAGE.md`

目标：只弄懂模块如何被上层使用，不研究算法。

先记住四个调用：

```cpp
g_servo_mgr.init();
hexapod::g_hexapod_controller.init();
hexapod::g_hexapod_controller.setCommand(command);
hexapod::g_hexapod_controller.update(dt_seconds);
```

读完后应该能回答：

- 谁负责初始化舵机？
- 谁负责初始化六足算法？
- 运动命令在哪里设置？
- 哪个函数必须周期调用？

### 第二步：看 `hexapod_controller.hpp`

目标：认识整个模块的最上层入口。

按以下顺序看公开接口：

1. `init()`：初始化默认站立点；
2. `setCommand()`：设置前后、横移和旋转命令；
3. `update()`：完成一个控制周期；
4. `stop()`：清零运动命令；
5. `stand()`：发送默认站立姿态；
6. `setConfig()`：替换机械尺寸、零位、方向和限位；
7. 调试读取接口：`footTargets()`、`jointTargets()`、`servoTargetsDeg()`。

第一遍可以暂时跳过：

- `convertToServoTargets()`；
- `sendServoTargets()`；
- 成员数组的具体布局。

先把 `HexapodController` 理解成一个总调度器。

### 第三步：看 `hexapod_types.hpp`

目标：认清数据类型和单位。后面的公式只有在单位明确时才不会看乱。

必须记住：

| 类型或字段 | 含义 | 单位 |
|---|---|---|
| `MotionCommand` | 用户运动命令 | 原项目经验尺度，不是mm/s |
| `Position3f` | 足端位置、安装点或机身偏移 | mm |
| `JointAngles` | 运动学计算得到的三个机构角 | rad |
| `servo_targets_deg_` | 完成零位和方向转换后的舵机角 | ° |
| `move_time_ms` | LX224本次运动时间 | ms | 

数组下标固定为：

```text 
leg   = 0~5：六条腿
joint = 0：髋关节水平旋转
joint = 1：第二关节俯仰
joint = 2：第三关节俯仰
```

重点看三个配置结构：

- `LegConfig`：每条腿自己的安装位置、舵机零位、方向和限位；
- `HexapodConfig`：三段腿长、关节范围和步态参数；
- `ControlStatus`：一次更新为什么成功或失败。

### 第四步：看 `hexapod_controller.cpp` 的 `update()`

目标：掌握一次实时控制周期的调用链。

第一遍只看下面这个逻辑：

```cpp
ControlStatus HexapodController::update(float dt_seconds)
{
    // 1. 检查初始化和dt。
    // 2. gait_.update()生成六条腿机构角。
    // 3. convertToServoTargets()转换成舵机角。
    // 4. sendServoTargets()发送给Servo_Manager。
}
```

对应数据变化：

```text
command_
   ↓ gait_.update()
joint_targets_[6]
   ↓ convertToServoTargets()
servo_targets_deg_[6][3]
   ↓ sendServoTargets()
Servo_Manager::move_leg()
```

读到这里时暂时不要深入 `gait_.update()`，先确认自己能说清楚控制器的三段流程：计算、转换、发送。

### 第五步：看 `tripod_gait.hpp`

目标：弄清步态模块保存了哪些状态。

重点成员：

```text
command_           当前vx、vy、yaw命令
phase_             当前步态相位，范围[0,1)
default_feet_      默认站立足端位置
standing_feet_     加入机身平移后的站立中心
foot_targets_      当前周期六个足端目标
gait_period_ms_    完整步态周期
kinematics_        单腿正逆运动学对象
```

三角步态分组：

```text
A组：腿0、腿2、腿4
B组：腿1、腿3、腿5
```

两组相差半个周期。一组贴地支撑时，另一组抬脚摆动。

### 第六步：看 `tripod_gait.cpp` 的 `init()` 和 `update()`

先看 `init()`：

```text
默认站立关节角
        ↓ forward()正运动学
六条腿默认足端位置default_feet_
```

再看 `update()`。它有两个分支。

静止分支：

```text
vx、vy、yaw都接近0
        ↓
foot_targets_ = standing_feet_
        ↓
每条腿执行inverse()
        ↓
输出六条腿机构角
```

运动分支：

```text
calculateCenterAndPace()
计算转动圆心、步幅、周期
        ↓
phase_ += dt / period
        ↓
calculateFootTargets()
生成六个足端轨迹点
        ↓
每条腿执行inverse()
        ↓
输出六条腿机构角
```

第一遍只需要理解这个顺序，不需要马上推导圆心公式。

### 第七步：看 `hexapod_kinematics.hpp/.cpp`

目标：理解一条腿的足端坐标和三个关节角如何互相转换。

`forward()`是正运动学：

```text
三个关节角(rad) → 足端位置(mm)
```

当前代码主要在初始化时用它生成默认站立足端位置。

`inverse()`是逆运动学：

```text
足端目标(mm) → 三个机构关节角(rad)
```

正常行走时每个控制周期会对六条腿分别调用一次。

阅读 `inverse()` 时按照下面顺序理解：

1. `radial`：足端在水平面上到髋关节轴线的距离；
2. `planar`：减去第一段水平连杆后的距离；
3. `reach`：第二关节到足端的直线距离；
4. 检查 `reach` 是否位于两连杆可达范围；
5. 使用余弦定理计算第二、第三关节角；
6. 使用 `atan2(y, x)` 计算髋关节水平角；
7. 检查结果是否为有限数。

读懂标准是：知道逆解失败通常表示足端目标超出机械工作空间，而不是UART发送失败。

### 第八步：回到 `tripod_gait.cpp` 看轨迹公式

现在再看：

```cpp
calculateCenterAndPace();
calculateFootTargets();
```

`calculateCenterAndPace()`完成三件事：

- 根据平移和旋转命令计算瞬时转动圆心；
- 根据命令强度计算步幅；
- 步幅超过上限后，通过缩短周期表现更高速度。

`calculateFootTargets()`完成四件事：

- 计算每条腿相对转动圆心的半径；
- 按 `phase_` 判断当前属于上半周期还是下半周期；
- 根据腿号判断它处于支撑相还是摆动相；
- 摆动相使用上半圆形状产生抬脚高度。

理解时建议固定观察腿0和腿1：

```text
phase 0.0~0.5：腿0支撑，腿1摆动
phase 0.5~1.0：腿0摆动，腿1支撑
```

其余腿只是按照偶数腿、奇数腿重复同样规律。

### 第九步：回到 `hexapod_controller.cpp` 看舵机转换

重点看 `convertToServoTargets()`。每个关节依次执行：

```text
运动学机构角
    ↓ 减去servo_zero_rad
以机械零位为中心的角度
    ↓ wrap到[-PI,PI]
消除跨越±PI的等价角
    ↓ 乘servo_direction
适配舵机安装正反方向
    ↓ rad转换为degree
舵机角度
    ↓ servo_min/max限幅
最终安全目标角
```

这里是实机最容易需要修改配置的地方，但通常不应该修改转换公式。

最后看 `sendServoTargets()`：

```cpp
servo_manager_.move_leg(leg, servo_targets_deg_[leg], move_time_ms);
```

它只负责将六条腿的结果交给已有舵机模块。

### 第十步：沿调用链继续看底层舵机代码

`Hexapod`文件夹以外的后续调用链是：

```text
HexapodController::sendServoTargets()
        ↓
Servo_Manager::move_leg()
        ↓
Servo_Manager::move_single()
        ↓
LX224_Bus::move()
        ↓
LX224_Bus::transceive()
        ↓
HAL_UART_Transmit_IT()
```

想理解“角度如何变成串口数据”时，再从 `Servo_Manager.cpp` 和 `LX224_Bus.cpp` 继续向下看。步态算法本身不需要知道LX224帧格式。

## 4. 初始化和站立的实际流程

正确初始化顺序：

```text
1. HAL、GPIO、UART、FreeRTOS基础初始化
2. g_servo_mgr.init()
3. g_hexapod_controller.init()
4. 将机器人架空
5. g_hexapod_controller.stand(较长时间)
6. 确认零位和方向后再周期调用update()
```

`HexapodController::init()`内部：

```text
清空command_
    ↓
TripodGait::init()
    ↓
使用正运动学生成六个默认站立足端位置
```

`stand()`内部：

```text
stop()清零命令
    ↓
gait_.update()进入静止分支
    ↓
六腿逆运动学
    ↓
机械零位和方向转换
    ↓
发送18个舵机目标
```

## 5. 一次行走周期的实际流程

假设上层设置：

```cpp
hexapod::MotionCommand command = {20.0F, 0.0F, 0.0F};
hexapod::g_hexapod_controller.setCommand(command);
```

控制任务每次调用：

```cpp
hexapod::g_hexapod_controller.update(0.02F);
```

一次调用会完成：

1. 根据命令计算圆心、步幅和步态周期；
2. 根据 `0.02s` 推进步态相位；
3. 生成六条腿当前足端坐标；
4. 对六条腿做逆运动学，得到18个机构角；
5. 根据每条腿配置处理零位和安装方向；
6. 转换为18个舵机角度目标；
7. 通过6条LX224总线发送。

## 6. 当前工程的实际接入状态

当前在 `Hexapod` 文件夹之外没有搜索到以下函数的实际调用：

```cpp
hexapod::g_hexapod_controller.init();
hexapod::g_hexapod_controller.setCommand(...);
hexapod::g_hexapod_controller.update(...);
```

也就是说：

> 算法模块已经存在，但当前工程任务代码还没有真正启动六足控制器和周期步态更新。

现有 `Task_SystemInit.cpp` 初始化了 `g_servo_mgr`，但还没有初始化 `g_hexapod_controller`。现有 `Task_Test.cpp`仍以单舵机测试为主，并且还混用了 `Servo_Manager` 和直接UART发送。

因此在完成腿编号、零位和方向确认之前，不应直接让机器人落地运行。

## 7. 第一次调试时应该观察什么

建议在调试器中按数据链逐层观察：

| 阶段 | 建议观察的数据 | 正常现象 |
|---|---|---|
| 命令输入 | `command_` | 数值有限且没有超过配置上限 |
| 步态 | `phase_`、`gait_period_ms_` | 相位在 `[0,1)`循环，周期大于0 |
| 足端轨迹 | `foot_targets_[6]` | 数值连续变化，不突然跳成NaN |
| 逆运动学 | `joint_targets_[6]` | 六条腿都有有限弧度值 |
| 舵机转换 | `servo_targets_deg_[6][3]` | 位于每个舵机配置限位内 |
| 通信发送 | `ControlStatus` | 正常为 `ControlStatus::Ok` |

建议按以下实机顺序验证：

1. 不接舵机电源，只观察计算结果；
2. 机器人架空，单独确认每条腿三个舵机的编号；
3. 使用较长时间执行 `stand(2000U)`；
4. 确认六条腿机械零位；
5. 确认每个关节正方向；
6. 使用 `10~20` 的小命令观察腿0/2/4和腿1/3/5是否交替；
7. 测量一次 `update()`实际耗时，再确定任务周期；
8. 最后让机器人落地承重。

## 8. 第一遍可以暂时跳过的内容

下面这些内容不影响理解主流程，第一遍可以先跳过：

- `wrapRadians()`和`wrapPhase()`的边界细节；
- `acos()`输入限幅的浮点保护；
- `setConfig()`中的定位 `new`；
- 瞬时转动圆心的具体代数推导；
- 小步幅抬脚高度乘3的经验规则；
- 所有只读调试接口的返回指针语法。

先保证能够完整说出下面这句话：

> 上层设置运动命令，步态模块生成足端轨迹，逆运动学把足端坐标变成机构角，控制器根据实机零位和方向变成舵机角，最后由Servo_Manager发送。

能够说清楚这条数据流以后，再研究每个公式会容易很多。

## 9. 修改参数时应该改哪里

| 实际需求 | 应修改位置 | 不建议修改的位置 |
|---|---|---|
| 机械腿长变化 | `HexapodConfig::link1/2/3_mm` | 不要直接改逆运动学公式 |
| 髋关节安装位置变化 | `LegConfig::mount_position_mm` | 不要在步态函数中加固定偏移 |
| 腿编号或朝向变化 | `makeDefaultConfig()`中的腿配置 | 不要交换轨迹数组的临时结果 |
| 单个舵机方向相反 | `servo_direction[joint]` | 不要修改运动学角正负号 |
| 单个舵机机械零位偏差 | `servo_zero_rad[joint]` | 不要修改足端目标坐标 |
| 舵机允许角度缩小 | `servo_min_deg/max_deg` | 不要只依赖LX224协议极限 |
| 最大步幅变化 | `max_step_radius_mm` | 不要直接放大足端数组 |
| 默认步态速度变化 | `nominal_period_ms` | 不要伪造错误的`dt_seconds` |

## 10. 判断自己是否已经看懂

阅读完成后，应该能够回答：

1. `MotionCommand`最终经过哪些函数才变成LX224角度？
2. `Position3f`、`JointAngles`和舵机目标分别使用什么单位？
3. 为什么三角步态把腿分为0/2/4和1/3/5两组？
4. `phase_`从0变化到1时，两组腿分别做什么？
5. `inverse()`返回false代表什么？
6. `servo_zero_rad`和`servo_direction`分别解决什么实机差异？
7. `stop()`为什么必须配合后续`update()`才会真正下发站立目标？
8. 为什么修改配置后必须重新调用`init()`？
9. 当前工程为什么还不会自动运行这套步态？
10. 从哪里继续向下追踪到UART发送？

以上问题能够回答后，就已经掌握了该模块的整体流程。之后再结合实机数据调整参数和验证公式。










