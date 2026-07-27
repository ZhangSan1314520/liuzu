# MPU9250 驱动与姿态融合

本目录包含两部分：

- `Mpu9250`：读取 MPU9250、AK8963 原始数据，转换为物理量并应用校准参数。
- `MahonyFilter`：使用四元数进行姿态融合，根据数据可信度自动选择陀螺仪主导、六轴融合或九轴融合。

## 文件说明

- `mpu9250.hpp`：驱动对外接口，定义原始数据、物理量、校准参数、初始化配置和 `Mpu9250` 类。
- `mpu9250.cpp`：MPU9250/AK8963 的 I2C 寄存器读写、初始化、原始数据读取、单位换算、坐标映射和校准应用。
- `mahony_filter.hpp`：Mahony 姿态融合对外接口，定义四元数、欧拉角、融合参数、融合状态和 `MahonyFilter` 类。
- `mahony_filter.cpp`：四元数融合实现，包含六轴/九轴自动切换、加速度/磁力计可信度判断、磁场权重渐变和欧拉角输出。
- `imu_calibrator.hpp`：校准工具对外接口，提供阻塞式加速度水平零偏校准和磁力计 min/max 校准。
- `imu_calibrator.cpp`：校准采样与计算实现，会临时关闭旧补偿，成功后把新参数写回 `Mpu9250`。
- `CALIBRATION.md`：实际校准操作说明，告诉你陀螺仪、加速度计、磁力计应该怎么放、怎么转、怎么保存结果。
- `README.md`：本目录的总说明和基本使用示例。

## 默认配置

- MPU9250 地址：`0x68`
- 加速度计量程：`±8 g`
- 陀螺仪量程：`±2000 °/s`
- 数字低通带宽：约 `41 Hz`
- 加速度计和陀螺仪采样率：`200 Hz`
- AK8963：`16 位、100 Hz` 连续测量
- 加速度单位：`m/s²`
- 角速度单位：`rad/s`
- 磁场单位：`μT`
- 欧拉角单位：度

## 基本使用

```cpp
#include "bsp.hpp"
#include "HAL_System.hpp"
#include "mpu9250.hpp"
#include "mahony_filter.hpp"

imu::Mpu9250 g_imu(MPU9250_hi2c);
imu::MahonyFilter g_attitude;

bool initializeImu()
{
    if (!g_imu.init())
    {
        return false;
    }

    // 执行期间设备必须静止。
    return g_imu.calibrateGyroscope(1000U, 5U);
}

bool updateImu()
{
    static uint64_t previous_time_us = HAL_System::get_tick_us();

    imu::ImuRawData raw = {};
    imu::ImuData data = {};
    if (!g_imu.read(raw, data))
    {
        return false;
    }

    const uint64_t current_time_us = HAL_System::get_tick_us();
    const float delta_time_s =
        static_cast<float>(current_time_us - previous_time_us) * 1.0e-6F;
    previous_time_us = current_time_us;

    if (!g_attitude.update(data, delta_time_s))
    {
        return false;
    }

    const imu::EulerAngles angles = g_attitude.eulerAngles();
    const imu::Quaternion quaternion = g_attitude.quaternion();
    const imu::FusionStatus status = g_attitude.status();

    // raw：同一次采样的 ADC 原始计数。
    // data：校准后的物理量。
    // angles：滚转角、俯仰角和航向角。
    // quaternion：内部姿态四元数。
    // status：当前融合模式和传感器可信度。
    return true;
}
```

第一次调用姿态更新前，必须保证 `HAL_System` 计时器已经初始化。正常运行时建议由 MPU9250 的数据就绪中断唤醒任务，或者以稳定的 `200 Hz` 周期调用。


## 最小调用示例

读取原始数据只需要初始化 `Mpu9250` 后调用 `readRaw()`：

```cpp
#include "bsp.hpp"
#include "mpu9250.hpp"

imu::Mpu9250 imu_sensor(MPU9250_hi2c);

void imuInit()
{
    imu_sensor.init();
}

void readRawOnly()
{
    imu::ImuRawData raw = {};
    if (imu_sensor.readRaw(raw))
    {
        // raw.accel_x / raw.accel_y / raw.accel_z 是加速度原始计数。
        // raw.gyro_x / raw.gyro_y / raw.gyro_z 是陀螺仪原始计数。
        // raw.mag_x / raw.mag_y / raw.mag_z 是磁力计原始计数。
    }
}
```

读取三个欧拉角需要同时使用 `Mpu9250` 和 `MahonyFilter`。实时任务里推荐固定 `200Hz` 左右调用，`delta_time_s` 必须是真实时间间隔：

```cpp
#include "bsp.hpp"
#include "HAL_System.hpp"
#include "mpu9250.hpp"
#include "mahony_filter.hpp"

imu::Mpu9250 imu_sensor(MPU9250_hi2c);
imu::MahonyFilter attitude_filter;
uint64_t last_imu_time_us = 0U;

bool imuInit()
{
    if (!imu_sensor.init())
    {
        return false;
    }

    // 推荐做。执行时模块必须静止。
    imu_sensor.calibrateGyroscope(1000U, 5U);

    last_imu_time_us = HAL_System::get_tick_us();
    attitude_filter.reset();
    return true;
}

bool imuUpdate()
{
    imu::ImuRawData raw = {};
    imu::ImuData data = {};
    if (!imu_sensor.read(raw, data))
    {
        return false;
    }

    const uint64_t now_us = HAL_System::get_tick_us();
    const float dt = static_cast<float>(now_us - last_imu_time_us) * 1.0e-6F;
    last_imu_time_us = now_us;

    if (!attitude_filter.update(data, dt))
    {
        return false;
    }

    const imu::EulerAngles euler = attitude_filter.eulerAngles();
    const float roll = euler.roll_deg;
    const float pitch = euler.pitch_deg;
    const float yaw = euler.yaw_deg;

    // 可选：查看当前是 GyroOnly / SixAxis / NineAxis。
    const imu::FusionStatus status = attitude_filter.status();
    (void)roll;
    (void)pitch;
    (void)yaw;
    (void)status;
    return true;
}
```

## 不校准会怎样

不校准也能读出原始数据，也能跑姿态融合，但精度和稳定性会明显差一些：

- 不做陀螺仪零偏校准：静止时角速度不为 0，姿态会慢慢漂。六轴模式下 yaw 漂得最明显。
- 不做加速度校准：roll/pitch 的零点可能有偏差，静止水平放置时角度不一定接近 0。
- 不做磁力计校准：yaw 可能偏很多，靠近电机、铁件或电流线时还可能跳。磁场异常时本模块会自动退回六轴，但此时 yaw 仍会漂。

最低建议是每次上电静止做一次 `calibrateGyroscope()`。加速度和磁力计可以先不做，等 raw 数据和轴方向确认正确后再做，并把结果保存到 Flash。

## 坐标轴映射

默认坐标映射保持传感器原始方向。由于不同 MPU9250 模块的 PCB 安装方向不同，使用前必须确认机体坐标系。

推荐机体坐标系：

- X 轴向前
- Y 轴向左
- Z 轴向上

如果模块方向不同，可分别设置六轴传感器和磁力计映射：

```cpp
imu::AxisTransform imu_transform = {
    0U, 1U, 2U,
    1, -1, -1
};

g_imu.setImuAxisTransform(imu_transform);
```

索引 `0、1、2` 分别代表传感器 X、Y、Z，符号只能为 `1` 或 `-1`。三个索引不能重复。磁力计可通过 `setMagAxisTransform()` 单独设置。

坐标轴映射必须在校准前设置，否则保存的校准参数与实际机体坐标系不一致。

## 校准参数

`calibrateGyroscope()` 可以在开机静止阶段自动计算陀螺仪零偏。

加速度计和磁力计参数通过 `ImuCalibration` 设置：

```cpp
imu::ImuCalibration calibration = imu::Mpu9250::defaultCalibration();

calibration.accel_bias_mps2 = {0.0F, 0.0F, 0.0F};
calibration.accel_scale = {1.0F, 1.0F, 1.0F};
calibration.mag_bias_ut = {0.0F, 0.0F, 0.0F};

g_imu.setCalibration(calibration);
```

`mag_soft_iron` 是三阶软铁修正矩阵。没有拟合结果时使用 `defaultCalibration()` 提供的单位矩阵。

建议将最终校准参数保存在 Flash 参数区，启动时加载。不要在机器人已经运动后执行陀螺仪静止校准。

## 自动切换

调用 `MahonyFilter::update()` 时会自动检查：

- 加速度模长是否处于默认的 `0.75 g～1.25 g`
- 磁场模长是否处于默认的 `10 μT～100 μT`
- 磁场模长相对基准值是否突变
- 磁力计是否连续异常或连续恢复

对应模式：

- `FusionMode::GyroOnly`：加速度不可信，只积分陀螺仪。
- `FusionMode::SixAxis`：加速度可信，但磁力计不可用或受到干扰。
- `FusionMode::NineAxis`：加速度和磁力计都可信。

磁力计重新恢复后，其修正权重会逐渐增加，避免航向角突然跳变。所有阈值均可通过 `MahonyConfig` 调整。

## 调试顺序

1. 检查 `whoAmI()` 是否为 `0x71`。
2. 静止检查原始加速度、陀螺仪、磁力计是否持续变化。
3. 确认静止时加速度模长接近 `9.80665 m/s²`。
4. 分别绕机体 X、Y、Z 正方向旋转，确认角速度符号。
5. 校准磁力计后，再启用九轴航向修正。
6. 舵机上电和运动时观察 `FusionStatus`，确认磁干扰时能退回六轴模式。
