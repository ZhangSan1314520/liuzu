# 校准操作

## 陀螺仪

设备保持完全静止，然后调用：

```cpp
const bool gyro_ok = g_imu.calibrateGyroscope(1000U, 5U);
```

该过程约持续 5 秒。不要在舵机动作、机身振动或正在搬动设备时执行。

## 加速度计水平零偏

设备保持水平、静止且机体 Z 轴朝上：

```cpp
#include "imu_calibrator.hpp"

const bool accel_ok =
    imu::ImuCalibrator::calibrateAccelerometerLevel(g_imu, 1000U, 5U);
```

该方法校准三个轴的零偏，不替代严格的六面比例校准。

## 磁力计

调用下面的函数后，在约 15 秒内缓慢转动设备，让每个轴的正反方向都朝向过空间中的不同方向：

```cpp
const bool mag_ok =
    imu::ImuCalibrator::calibrateMagnetometer(g_imu, 1500U, 10U);
```

该方法使用最小/最大值计算：

- 三轴硬铁偏置
- 三轴独立比例修正

它不能完整修正轴间耦合。需要更高精度时，应在电脑上进行椭球拟合，并把得到的完整三阶矩阵写入 `mag_soft_iron`。

## 保存结果

校准参数可以通过下面的接口取得：

```cpp
const imu::ImuCalibration calibration = g_imu.calibration();
```

建议把结果保存到项目的 Flash 参数区，之后启动时加载并调用：

```cpp
g_imu.setCalibration(calibration);
```

坐标轴映射必须在校准之前设置。如果之后修改坐标轴映射，原来的校准参数不能直接继续使用。
