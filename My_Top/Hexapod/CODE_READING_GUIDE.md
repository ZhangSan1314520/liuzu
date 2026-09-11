# Hexapod代码阅读指南

这份指南按照你喜欢的顺序：先底层，再中间，最后应用层。

## 1. 先记住完整数据流

~~~text
归一化运动命令
    ↓
六个足端位置
    ↓
六腿逆运动学
    ↓
18个机构角
    ↓
18个舵机角
    ↓
Servo_Manager发送
~~~

## 2. 第一层：公共类型

先看 **hexapod_types.hpp**。

重点只看这些类型：

- Position3f ： 三维位置，单位为毫米。
- JointAngles ： 一条腿的三个机构角，单位为弧度。
- MotionCommand ：vx、vy、yaw，范围为 -1.0～1.0。
- LegConfig ：一条腿的安装位置、零位、方向和舵机限位。
- HexapodConfig ：腿长、步幅、抬脚高度、周期等整机参数。
- ControlStatus ：一次控制为什么成功或失败。

数组下标固定为：

~~~text
leg   0～5：六条腿
joint 0～2：髋、第二关节、第三关节
~~~

这一层只有数据定义，没有控制过程。

## 3. 第二层：单腿运动学

先看 **hexapod_kinematics.cpp**，需要确认接口时再看对应的.hpp。

### forward()

~~~text
输入：一条腿三个关节角
输出：这条腿的足端位置
~~~

控制器初始化时用它把默认站立角转换为默认足端位置。

### inverse()

~~~text
输入：一条腿的足端目标
输出：这条腿需要的三个关节角
~~~

按下面顺序阅读：

1. 计算足端到髋关节的距离。
2. 判断目标是否在两段连杆的可达范围内。
3. 使用余弦定理计算第二、第三关节角。
4. 使用atan2计算髋关节水平角。
5. 检查有限数和关节限位。
6. 全部成功后才写入输出参数。

这里不会发送舵机。返回false表示几何目标不可达或关节超限。

## 4. 第三层：三脚步态

接着看 **tripod_gait.cpp**，需要查看成员时再看对应的.hpp。

六条腿分为：

~~~text
A组：0、2、4
B组：1、3、5
~~~

建议按这个顺序看函数：

1. init()：保存六条腿默认足端。
2. setCommand()：检查并保存归一化目标命令。
3. updateActiveCommand()：让实际命令平滑靠近目标。
4. calculateFootTargets()：生成六个足端轨迹。
5. update()：推进相位并调用前面的函数。

calculateFootTargets()的主线：

~~~text
平移和转向命令
    ↓
每条腿计算前落点、后落点
    ↓
组合步幅超过上限时六腿同比缩小
    ↓
根据A/B组相位判断支撑或摆动
    ↓
生成六个足端位置
~~~

支撑相：

~~~text
前落点 → 后落点，Z不变
~~~

摆动相：

~~~text
后落点 → 前落点，XY平滑移动，Z使用余弦曲线抬高
~~~

这一层只输出足端位置，不调用逆运动学，也不接触舵机。

## 5. 第四层：总控制器

然后看 **hexapod_controller.cpp**，最后看对应的.hpp公开接口。

先看init()：

~~~text
检查配置
    ↓
正运动学计算六个默认足端
    ↓
逆运动学和舵机限位检查
    ↓
初始化完成，但尚未发送舵机
~~~

再看stand()：

~~~text
清除运动状态
    ↓
重新计算默认站姿18个角度
    ↓
整帧检查
    ↓
发送六条腿
    ↓
控制器进入Ready
~~~

最后看update()，这是运行时主线：

~~~text
gait_.update()
生成六个足端
    ↓
solveFootTargets()
六腿全部完成逆运动学
    ↓
convertToServoTargets()
处理零位、方向和舵机限位
    ↓
commitTargets()
保存整帧有效结果
    ↓
sendServoTargets()
交给Servo_Manager
~~~

任何一步失败后都会进入Fault，不再继续推进步态。确认安全后使用
stand()恢复。

## 6. 第五层：应用调用

最后看 **USAGE.md**。

应用层只需要记住：

~~~cpp
g_servo_mgr.init();
hexapod::g_hexapod_controller.init();
hexapod::g_hexapod_controller.stand(2000U);

hexapod::MotionCommand command = {0.0F, 0.2F, 0.0F};
hexapod::g_hexapod_controller.setCommand(command);

// 固定周期重复调用。
hexapod::g_hexapod_controller.update(0.02F);
~~~

向下继续追踪舵机发送时，从这里开始：

~~~text
HexapodController::sendServoTargets()
    ↓
Servo_Manager::move_leg()
    ↓
Servo_Manager::move_single()
    ↓
LX224_Bus::move()
    ↓
UART
~~~

## 7. 第一遍可以跳过

第一次阅读可以先跳过：

- 余弦定理的详细推导；
- 浮点容差数值；
- wrapRadians()和wrapPhase()；
- 调试getter的数组指针语法；
- LX224协议帧格式。

先保证能说清楚：

> 步态层生成六个足端，运动学转换成18个机构角，控制器处理舵机零位和
> 方向，最后由Servo_Manager发送。
