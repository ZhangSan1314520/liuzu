// MPU9250/AK8963 底层驱动接口。
// 这个头文件只放类型、类和函数声明；所有寄存器操作与算法细节都在 mpu9250.cpp。
// 上层任务通常只需要创建 Mpu9250、调用 init/read，再把 ImuData 交给 MahonyFilter。
#pragma once

#include <stdint.h>

#include "i2c.h"

namespace imu
{

// 三轴浮点向量，驱动层统一用它表示加速度、角速度和磁场。
struct Vector3f
{
    float x; // X 轴分量。
    float y; // Y 轴分量。
    float z; // Z 轴分量。
};

// 传感器坐标到机体坐标的轴映射。
// x/y/z_index 取 0/1/2 表示原始 X/Y/Z，x/y/z_sign 取 1 或 -1 表示是否反向。
struct AxisTransform
{
    uint8_t x_index; // 输出 X 轴取自输入的第几个轴。
    uint8_t y_index; // 输出 Y 轴取自输入的第几个轴。
    uint8_t z_index; // 输出 Z 轴取自输入的第几个轴。
    int8_t x_sign;   // 输出 X 轴符号，必须为 1 或 -1。
    int8_t y_sign;   // 输出 Y 轴符号，必须为 1 或 -1。
    int8_t z_sign;   // 输出 Z 轴符号，必须为 1 或 -1。
};

// MPU9250 原始计数值。
// 加速度、陀螺仪、温度来自 MPU9250 的一次 14 字节连续读取；
// 磁力计来自 AK8963，可能低于主循环频率，所以用 magnetic_updated 标记是否是新样本。
struct ImuRawData
{
    int16_t accel_x;     // 加速度 X 原始计数。
    int16_t accel_y;     // 加速度 Y 原始计数。
    int16_t accel_z;     // 加速度 Z 原始计数。
    int16_t gyro_x;      // 陀螺仪 X 原始计数。
    int16_t gyro_y;      // 陀螺仪 Y 原始计数。
    int16_t gyro_z;      // 陀螺仪 Z 原始计数。
    int16_t mag_x;       // 磁力计 X 原始计数，来自上一帧或本帧 AK8963 数据。
    int16_t mag_y;       // 磁力计 Y 原始计数。
    int16_t mag_z;       // 磁力计 Z 原始计数。
    int16_t temperature; // MPU9250 温度原始计数。
    bool magnetic_valid; // true 表示 mag_x/y/z 当前可用于六轴到九轴融合判断。
    bool magnetic_updated; // true 表示本次读取拿到了 AK8963 新样本。
};

// 已换算并应用校准后的物理量。
// acceleration_mps2: m/s^2；angular_velocity_rads: rad/s；
// magnetic_field_ut: uT；temperature_c: 摄氏度。
struct ImuData
{
    Vector3f acceleration_mps2;      // 机体坐标系下的加速度，单位 m/s^2。
    Vector3f angular_velocity_rads; // 机体坐标系下的角速度，单位 rad/s。
    Vector3f magnetic_field_ut;     // 机体坐标系下的磁场，单位 uT。
    float temperature_c;            // 芯片温度，单位摄氏度。
    bool magnetic_valid;            // 磁场数据是否可信。
    bool magnetic_updated;          // 磁场数据是否为本次读取的新数据。
};

// 运行时校准参数。
// 陀螺仪/加速度偏置直接相减；加速度 scale 做逐轴比例修正；
// 磁力计先减硬铁偏置，再乘软铁 3x3 矩阵。
struct ImuCalibration
{
    Vector3f gyro_bias_rads;   // 陀螺仪零偏，单位 rad/s。
    Vector3f accel_bias_mps2;  // 加速度零偏，单位 m/s^2。
    Vector3f accel_scale;      // 加速度逐轴比例修正，默认 1。
    Vector3f mag_bias_ut;      // 磁力计硬铁偏置，单位 uT。
    float mag_soft_iron[3][3]; // 磁力计软铁修正矩阵，默认单位矩阵。
};

// MPU9250 加速度满量程设置。
enum class AccelRange : uint8_t
{
    G2 = 0,
    G4 = 1,
    G8 = 2,
    G16 = 3
};

// MPU9250 陀螺仪满量程设置。
enum class GyroRange : uint8_t
{
    Dps250 = 0,
    Dps500 = 1,
    Dps1000 = 2,
    Dps2000 = 3
};

// 数字低通滤波带宽，值直接对应 MPU9250 CONFIG/ACCEL_CONFIG2 的 DLPF_CFG。
enum class DlpfBandwidth : uint8_t
{
    Hz184 = 1,
    Hz92 = 2,
    Hz41 = 3,
    Hz20 = 4,
    Hz10 = 5,
    Hz5 = 6
};

// 传感器初始化参数。
// 默认配置约为 200Hz 主采样、41Hz DLPF、加速度 +-8g、陀螺仪 +-2000dps。
struct Mpu9250Config
{
    AccelRange accel_range;       // 加速度满量程，影响计数到 m/s^2 的换算比例。
    GyroRange gyro_range;         // 陀螺仪满量程，影响计数到 rad/s 的换算比例。
    DlpfBandwidth bandwidth;      // 内部数字低通滤波带宽，太高会吵，太低会慢。
    uint8_t sample_rate_divider;  // 采样分频；DLPF 开启时基础频率约 1kHz，4 表示约 200Hz。
    bool enable_magnetometer;     // 是否初始化 AK8963；关闭后姿态融合只能使用六轴。
    uint32_t io_timeout_ms;       // HAL I2C 读写超时时间。
};

// 最近一次驱动操作的状态，便于上层打印中文错误或做降级处理。
enum class Mpu9250Status : uint8_t
{
    Ok,
    InvalidArgument,
    MpuNotFound,
    MpuWriteFailed,
    MpuReadFailed,
    MagnetometerNotFound,
    MagnetometerWriteFailed,
    MagnetometerReadFailed,
    NotInitialized
};

class Mpu9250
{
public:
    // address 使用 7 位 I2C 地址，AD0 接地通常是 0x68。
    explicit Mpu9250(I2C_HandleTypeDef *i2c, uint8_t address = 0x68U);

    static Mpu9250Config defaultConfig();
    static ImuCalibration defaultCalibration();
    static AxisTransform identityTransform();

    bool init();
    bool init(const Mpu9250Config &config);
    // 只检查 WHO_AM_I，不会重新配置芯片。
    bool isConnected();
    // 读取原始计数值；磁力计异常时主加速度/陀螺仪仍可返回 true，姿态融合会自动退回六轴。
    bool readRaw(ImuRawData &data);
    // 读取并换算为物理量。
    bool read(ImuData &data);
    // 推荐实时任务使用这个重载，保证 raw 和 data 来自同一次采样。
    bool read(ImuRawData &raw, ImuData &data);
    // 静止时采样求陀螺仪零偏，校准期间请保持模块不动。
    bool calibrateGyroscope(uint16_t sample_count, uint32_t sample_interval_ms = 5U);

    void setCalibration(const ImuCalibration &calibration);
    const ImuCalibration &calibration() const;
    // 设置 MPU9250 加速度/陀螺仪坐标到机体坐标的映射。
    void setImuAxisTransform(const AxisTransform &transform);
    // 设置 AK8963 磁力计坐标到机体坐标的映射；磁力计芯片方向常常和 MPU 本体不同。
    void setMagAxisTransform(const AxisTransform &transform);

    bool initialized() const;
    bool magnetometerAvailable() const;
    uint8_t whoAmI() const;
    Mpu9250Status status() const;

private:
    // 以下私有函数是寄存器访问、磁力计更新、坐标变换和单位换算的内部工具。
    bool writeMpuRegister(uint8_t reg, uint8_t value);
    bool readMpuRegisters(uint8_t reg, uint8_t *data, uint16_t length);
    bool writeMagRegister(uint8_t reg, uint8_t value);
    bool readMagRegisters(uint8_t reg, uint8_t *data, uint16_t length);
    bool initMagnetometer();
    bool updateMagnetometer(ImuRawData &data);
    bool validTransform(const AxisTransform &transform) const;
    Vector3f applyTransform(const Vector3f &value, const AxisTransform &transform) const;
    Vector3f convertGyroscope(const ImuRawData &raw) const;
    void convertRawData(const ImuRawData &raw, ImuData &data) const;
    void updateScaleFactors();

    I2C_HandleTypeDef *i2c_;       // CubeMX 生成的 I2C 句柄，不由本类释放。
    uint8_t address_;              // MPU9250 7 位 I2C 地址。
    uint8_t who_am_i_;             // 最近一次读到的 WHO_AM_I 值，便于调试。
    Mpu9250Config config_;         // 当前初始化配置。
    ImuCalibration calibration_;   // 当前运行时校准参数。
    AxisTransform imu_transform_;  // 加速度/陀螺仪坐标映射。
    AxisTransform mag_transform_;  // 磁力计坐标映射。
    Mpu9250Status status_;         // 最近一次操作状态。
    float accel_scale_mps2_;       // 加速度每 LSB 对应的 m/s^2。
    float gyro_scale_rads_;        // 陀螺仪每 LSB 对应的 rad/s。
    float mag_factory_adjust_[3];  // AK8963 出厂灵敏度修正系数。
    int16_t last_mag_[3];          // 最近一次有效磁力计原始值，用于主循环快于磁力计时复用。
    bool initialized_;             // 主芯片是否已经初始化完成。
    bool magnetometer_available_;  // AK8963 是否已经初始化完成。
    bool has_magnetic_sample_;     // 是否至少读到过一次有效磁场样本。
};

} // imu 命名空间
