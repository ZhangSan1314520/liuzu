# 六足三脚步态控制模块

## 1. 模块作用

本文件夹把归一化运动命令转换成18个LX224舵机目标：

~~~text
运动命令
    ↓
六个足端轨迹
    ↓
六腿逆运动学
    ↓
18个机构关节角
    ↓
机械零位和安装方向转换
    ↓
Servo_Manager发送
~~~

本模块不包含遥控器、MPU9250姿态控制、DMP和UART底层协议。

## 2. 文件说明

- **hexapod_types.hpp**
  - 公共坐标、关节角、运动命令、机械配置和状态码。

- **hexapod_kinematics.hpp/.cpp**
  - 单条腿的正运动学和逆运动学。
  - 目标不可达或关节超限时返回失败，不会强行截断角度。

- **tripod_gait.hpp/.cpp**
  - 只负责生成六个足端目标。
  - 不计算关节角，也不发送舵机。

- **hexapod_controller.hpp/.cpp**
  - 连接步态、逆运动学、舵机角转换和Servo_Manager。
  - 18个目标全部通过检查后才开始发送。

- **USAGE.md**
  - 初始化、站立、行走、停止和配置示例。

- **CODE_READING_GUIDE.md**
  - 按底层到上层的顺序阅读代码。

## 3. 坐标和单位

当前默认配置使用以下约定：

~~~text
足端位置和腿长：毫米
运动学内部角度：弧度
发送给LX224的角度：度
+Z：向上
默认配置中的+Y：机器人前方
正Yaw：从+Z方向看为逆时针
~~~

六条腿的足端X/Y坐标轴与机身X/Y坐标轴平行。每条腿朝向由
stand_hip_yaw_rad 和舵机机械零位表示。

## 4. 腿编号和三脚分组

~~~text
               机器人前方（+Y）

          腿0             腿3
          腿1             腿4
          腿2             腿5
~~~

三脚步态分为：

~~~text
A组：腿0、腿2、腿4
B组：腿1、腿3、腿5
~~~

两组相差半个周期。默认每条腿有60%的时间着地，因此每次换脚前后
存在短暂的六脚共同着地阶段。

## 5. 新步态怎样工作

每条腿先根据平移和转向命令计算两个位置：

~~~text
前落点：摆动腿准备落下的位置
后落点：支撑腿推动机身后的结束位置
~~~

随后按周期运行：

~~~text
支撑相：前落点 → 后落点，脚保持贴地
摆动相：后落点 → 前落点，同时抬脚
~~~

摆动腿的水平位置使用平滑插值，抬脚高度使用余弦曲线，因此起脚和
落脚时不会出现原来半圆轨迹的高度突变。

直行、横移、原地旋转和移动转弯共用这一套计算，不再使用虚拟转弯
圆心、除以Yaw或立方根步幅公式。

## 6. 运动命令

三个命令统一使用 -1.0～1.0：

~~~cpp
hexapod::MotionCommand command;
command.vx = 0.0F;   // 机身X方向
command.vy = 0.3F;   // 机身Y方向，默认配置中为向前
command.yaw = 0.0F;  // 绕Z轴旋转
~~~

超出范围的有限值会被限制到 -1.0～1.0。NaN或无穷大会被拒绝。
X/Y对角命令会保持方向并自动归一化。

当前命令不会瞬间跳到目标值，而是按照
command_slew_per_second 平滑变化。正常停止时必须继续调用
update()，直到 moving() 返回 false。

## 7. 默认步态参数

默认值位于 HexapodConfig：

~~~text
max_stride_mm             = 40 mm
max_yaw_step_rad          = 10°
step_height_mm            = 18 mm
gait_period_ms            = 1000 ms
stance_ratio              = 0.60
command_deadband          = 0.02
command_slew_per_second   = 2.0
max_update_dt_seconds     = 0.06 s
~~~

这些是树脂结构机器人第一次架空测试使用的保守值，不代表最终最优值。

## 8. 安全状态

调用顺序必须是：

~~~text
g_servo_mgr.init()
    ↓
g_hexapod_controller.init()
    ↓
g_hexapod_controller.stand()
    ↓
周期调用update()
~~~

init()只计算并验证默认姿态，不会驱动舵机。只有stand()成功后，
控制器才允许接收行走命令。

逆运动学失败、舵机角度超限或通信失败后，控制器进入Fault：

- 不再继续推进步态；
- 不会自动卸力，舵机保持已有目标；
- 排除原因后调用stand()，成功后恢复。

stand()是强制回默认站姿，不等同于正常减速停车。正常停车使用
stop()并继续周期调用update()。

## 9. 当前接入状态

目前工程中没有发现任务代码实际调用：

~~~cpp
hexapod::g_hexapod_controller.init();
hexapod::g_hexapod_controller.stand();
hexapod::g_hexapod_controller.update();
~~~

因此当前只是算法和舵机输出模块，尚未自动启动。接入前请先阅读
USAGE.md，并将机器人架空确认腿号、机械零位和安装方向。
