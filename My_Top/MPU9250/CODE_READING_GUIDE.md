# MPU9250 代码阅读与使用指南

## 1. 推荐阅读顺序

按照“底层实现 → 校准 → 融合 → 应用”阅读：

```text
mpu9250.cpp / mpu9250.hpp
        ↓
imu_calibrator.cpp / imu_calibrator.hpp
        ↓
mahony_filter.cpp / mahony_filter.hpp
        ↓
应用层 imuInit() / imuUpdate()
```

数据流：`I2C寄存器 → ImuSample.raw → ImuSample.physical → Mahony四元数 → 欧拉角和融合状态`。

## 2. 七个文件的职责

| 文件 | 职责 |
|---|---|
| `mpu9250.hpp` | 定义原始数据、物理量、配置、校准参数和驱动接口 |
| `mpu9250.cpp` | 初始化芯片、读取寄存器、换算单位、统一坐标和应用校准 |
| `imu_calibrator.hpp` | 声明陀螺仪、加速度计和磁力计校准接口 |
| `imu_calibrator.cpp` | 阻塞采样并计算三种校准参数 |
| `mahony_filter.hpp` | 定义四元数、欧拉角、融合状态和公开接口 |
| `mahony_filter.cpp` | 实现 Mahony 融合与自动模式切换 |
| `CODE_READING_GUIDE.md` | 说明阅读顺序、数据含义和最小调用方法 |

先看 `.cpp` 的执行流程，再回到 `.hpp` 查看数据类型和公开接口。

## 3. 底层：读取与换算

先看 `mpu9250.cpp` 中的 `init()`、`readRaw()`、`updateMagnetometer()` 和 `convertRawData()`。
应用层只有一个读取接口：

```cpp
imu::ImuSample sample = {};
const bool ok = sensor.read(sample);
```

`ImuSample` 中有两份数据：

- `sample.raw`：寄存器原始计数，没有物理单位，也没有用户校准；
- `sample.physical`：已经换算单位、统一到机体坐标并应用校准。

`raw` 的加速度和陀螺仪来自 MPU9250 的一次连续读取。
`raw.mag_x/y/z` 保留 AK8963 芯片原始轴，与 MPU 原始轴方向不同。
驱动只在 `physical` 中完成固定的 AK8963 → MPU 坐标转换。
AK8963 独立以 100Hz 更新，因此九轴原始数据不是严格同时采到的。

- `magnetic_updated=true`：本次调用读到了新的磁场样本；
- `magnetic_valid=true`：磁场通信正常、没有溢出并且没有过期；
- 没有新磁场时，raw 可能保留最近计数，使用前必须检查标志。

一次 `read()` 可以取得：

- 九轴原始值：三轴加速度、三轴陀螺仪、三轴磁力计原始计数；
- SI 物理量：加速度 `m/s²`、角速度 `rad/s`、磁场 `μT`；
- 温度：原始温度计数和芯片温度 `℃`。

AK8963 初始化失败时，`init()` 仍返回 `true`，表示六轴主芯片可用。
此时 `magnetometerAvailable()` 返回 `false`。具体错误只能在 `init()` 刚返回时从
`status()` 读取；后续成功的 `read()` 会把状态改回 `Ok`，需要诊断时应立即保存。
长期判断九轴能力应使用 `magnetometerAvailable()`，后续读取会自动提供六轴数据。

## 4. 校准

三个校准入口是：

```cpp
imu::ImuCalibrator::calibrateGyroscope(sensor, 1000U, 5U);
imu::ImuCalibrator::calibrateAccelerometerLevel(sensor, 1000U, 5U);
imu::ImuCalibrator::calibrateMagnetometer(sensor, 1500U, 10U);
```

- 陀螺仪校准：模块必须保持静止；
- 加速度计校准：模块水平放置，机体 Z 轴朝上；
- 磁力计校准：缓慢转动机器人，尽量覆盖所有方向。

三个函数都会等待并连续采样，是阻塞函数，不能放进实时控制循环。
最低建议执行陀螺仪校准；加速度计和磁力计可在装配完成后校准一次。
必须先调用 `setAxisTransform()` 设置安装方向，再进行校准。
通过 `sensor.calibration()` 取得结果并保存到 Flash，下次启动用 `setCalibration()` 恢复。
安装方向、磁力计坐标规则或磁性结构改变后，必须重新校准磁力计。

## 5. Mahony 姿态融合

主要调用方法：

```cpp
filter.update(sample.physical, delta_time_s);
const imu::EulerAngles euler = filter.eulerAngles();
const imu::Quaternion quaternion = filter.quaternion();
const imu::FusionStatus status = filter.status();
```

自动模式规则：

- 加速度异常：`GyroOnly`，只积分陀螺仪；
- 加速度正常、磁场不可用：`SixAxis`；
- 加速度正常、本次新磁场已被接受：`NineAxis`。

只有 `magnetic_updated=true` 的新鲜磁场才参与姿态修正。
坏磁场会立即被拒绝；默认连续 10 个正常新磁场样本后才恢复九轴。
最终可取得 `EulerAngles`、`Quaternion` 和 `FusionStatus`。
yaw 指向磁北，不是真北；当前代码没有加入当地磁偏角补偿。

## 6. 100Hz 是什么意思

驱动内部没有后台任务。100Hz 表示应用层每 10ms 主动调用一次 `imuUpdate()`。
调用一次才执行一次 I2C 读取和一次 Mahony 更新。
`eulerAngles()`、`quaternion()` 和 `status()` 只读取最近结果，不会采样传感器。
`delta_time_s` 必须使用真实经过的时间，不能依赖不准确的固定值。

## 7. 当前工程的最小应用

```cpp
#include "bsp.hpp"
#include "HAL_System.hpp"
#include "mpu9250.hpp"
#include "imu_calibrator.hpp"
#include "mahony_filter.hpp"

imu::Mpu9250 g_imu(MPU9250_hi2c);
imu::MahonyFilter g_filter;
imu::ImuSample g_sample = {};
imu::EulerAngles g_euler = {};
imu::Quaternion g_quaternion = {};
imu::FusionStatus g_fusion_status = {};
imu::Mpu9250Status g_init_status = imu::Mpu9250Status::NotInitialized;
bool g_magnetometer_available = false;
uint64_t g_last_imu_time_us = 0U;

bool imuInit()
{
    if (!g_imu.init()) return false;
    g_init_status = g_imu.status();
    g_magnetometer_available = g_imu.magnetometerAvailable();
    // 非默认安装方向必须在校准前调用 setAxisTransform()。
    if (!imu::ImuCalibrator::calibrateGyroscope(g_imu, 1000U, 5U)) return false;
    g_filter.reset();
    g_last_imu_time_us = HAL_System::get_tick_us();
    return true;
}

bool imuUpdate()
{
    imu::ImuSample next_sample = {};
    if (!g_imu.read(next_sample)) return false;
    const uint64_t now_us = HAL_System::get_tick_us();
    const float dt = static_cast<float>(now_us - g_last_imu_time_us) * 1.0e-6F;
    g_last_imu_time_us = now_us;
    if (!g_filter.update(next_sample.physical, dt)) return false;
    g_sample = next_sample;
    g_euler = g_filter.eulerAngles();
    g_quaternion = g_filter.quaternion();
    g_fusion_status = g_filter.status();
    return true;
}
```

系统、I2C 和 `HAL_System` 初始化后调用一次 `imuInit()`，任务中每 10ms 调用一次 `imuUpdate()`。

## 8. 读取所有结果

```cpp
const imu::ImuRawData &raw = g_sample.raw;
// raw.accel_x/y/z、raw.gyro_x/y/z、raw.mag_x/y/z、raw.temperature
const imu::ImuData &physical = g_sample.physical;
// acceleration_mps2、angular_velocity_rads、magnetic_field_ut、temperature_c
const float roll = g_euler.roll_deg;
const float pitch = g_euler.pitch_deg;
const float yaw = g_euler.yaw_deg;
const imu::Quaternion &quaternion = g_quaternion;
const imu::FusionStatus &fusion = g_fusion_status;
const imu::Mpu9250Status driver_status = g_imu.status();
```

第一遍只需记住：`read()` 得到样本，`update()` 更新姿态，三个 getter 读取结果。
