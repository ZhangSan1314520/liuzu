// MPU9250/AK8963 底层驱动接口。
// 这个头文件只放类型、类和函数声明；所有寄存器操作与算法细节都在 mpu9250.cpp。
// 上层任务通常只需要创建 Mpu9250、调用 init/read，再把 sample.physical 交给 MahonyFilter。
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

// MPU 坐标到机体坐标的轴映射。
// x/y/z_index 取 0/1/2 表示 MPU X/Y/Z，x/y/z_sign 取 1 或 -1 表示是否反向。
// 轴映射必须保持右手坐标系，否则四元数融合的旋转方向会错误。
struct AxisTransform
{
    uint8_t x_index; // 输出 X 轴取自输入的第几个轴。
    uint8_t y_index; // 输出 Y 轴取自输入的第几个轴。
    uint8_t z_index; // 输出 Z 轴取自输入的第几个轴。
    int8_t x_sign;   // 输出 X 轴符号，必须为 1 或 -1。
    int8_t y_sign;   // 输出 Y 轴符号，必须为 1 或 -1。
    int8_t z_sign;   // 输出 Z 轴符号，必须为 1 或 -1。
};

// MPU9250/AK8963 寄存器原始计数值。
// 加速度、陀螺仪、温度来自 MPU9250 的一次 14 字节连续读取；
// mag_x/y/z 保留 AK8963 芯片原始坐标，不做轴变换和校准。
// 磁力计独立更新，所以九轴原始值并不是严格同一时刻的快照。
struct ImuRawData
{
    int16_t accel_x;     // 加速度 X 原始计数。
    int16_t accel_y;     // 加速度 Y 原始计数。
    int16_t accel_z;     // 加速度 Z 原始计数。
    int16_t gyro_x;      // 陀螺仪 X 原始计数。
    int16_t gyro_y;      // 陀螺仪 Y 原始计数。
    int16_t gyro_z;      // 陀螺仪 Z 原始计数。
    int16_t mag_x;       // AK8963 X 轴原始计数，可能是最近一次有效样本。
    int16_t mag_y;       // AK8963 Y 轴原始计数，可能是最近一次有效样本。
    int16_t mag_z;       // AK8963 Z 轴原始计数，可能是最近一次有效样本。
    int16_t temperature; // MPU9250 温度原始计数。
    bool magnetic_valid; // true 表示磁场样本通信正常、未溢出且没有过期。
    bool magnetic_updated; // true 表示本次调用读取到了新的 AK8963 样本。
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

// 一次驱动读取的完整结果。
// raw 保留寄存器原始计数，physical 是同次读取换算、统一坐标并校准后的物理量。
struct ImuSample
{
    ImuRawData raw;
    ImuData physical;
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
// 默认配置约为 100Hz 主采样、41Hz DLPF、加速度 +-8g、陀螺仪 +-2000dps。
struct Mpu9250Config
{
    AccelRange accel_range;       // 加速度满量程，影响计数到 m/s^2 的换算比例。
    GyroRange gyro_range;         // 陀螺仪满量程，影响计数到 rad/s 的换算比例。
    DlpfBandwidth bandwidth;      // 内部数字低通滤波带宽，太高会吵，太低会慢。
    uint8_t sample_rate_divider;  // 采样分频；DLPF 开启时基础频率约 1kHz，9 表示约 100Hz。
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

    // true 表示 MPU 主芯片可用；AK8963 失败时仍返回 true，可通过 available/status 判断六轴降级。
    bool init();
    bool init(const Mpu9250Config &config);
    // 主要读取接口：同时获得原始计数和物理量，避免重复读取造成样本不一致。
    // 磁力计异常时仍返回 true，并通过 magnetic_valid=false 通知上层退回六轴。
    bool read(ImuSample &sample);

    void setCalibration(const ImuCalibration &calibration);
    const ImuCalibration &calibration() const;
    // 设置整个模块从 MPU 坐标到机体坐标的映射；无效或左手映射会返回 false。
    bool setAxisTransform(const AxisTransform &transform);

    bool magnetometerAvailable() const;
    Mpu9250Status status() const;

private:
    // 以下私有函数是寄存器访问、磁力计更新、坐标变换和单位换算的内部工具。
    bool writeMpuRegister(uint8_t reg, uint8_t value);
    bool readMpuRegisters(uint8_t reg, uint8_t *data, uint16_t length);
    bool writeMagRegister(uint8_t reg, uint8_t value);
    bool readMagRegisters(uint8_t reg, uint8_t *data, uint16_t length);
    bool initMagnetometer();
    bool readRaw(ImuRawData &data);
    bool updateMagnetometer(ImuRawData &data);
    bool validTransform(const AxisTransform &transform) const;
    Vector3f applyTransform(const Vector3f &value, const AxisTransform &transform) const;
    Vector3f convertGyroscope(const ImuRawData &raw) const;
    void convertRawData(const ImuRawData &raw, ImuData &data) const;
    void updateScaleFactors();

    I2C_HandleTypeDef *i2c_;       // CubeMX 生成的 I2C 句柄，不由本类释放。
    uint8_t address_;              // MPU9250 7 位 I2C 地址。
    Mpu9250Config config_;         // 当前初始化配置。
    ImuCalibration calibration_;   // 当前运行时校准参数。
    AxisTransform axis_transform_; // MPU 坐标到机体坐标的统一映射。
    Mpu9250Status status_;         // 最近一次操作状态。
    float accel_scale_mps2_;       // 加速度每 LSB 对应的 m/s^2。
    float gyro_scale_rads_;        // 陀螺仪每 LSB 对应的 rad/s。
    float mag_factory_adjust_[3];  // AK8963 出厂灵敏度修正系数。
    int16_t last_mag_[3];          // 最近一次有效磁力计原始值，用于主循环快于磁力计时复用。
    uint32_t last_mag_update_ms_;  // 最近一次新磁场样本的系统毫秒时间。
    bool initialized_;             // 主芯片是否已经初始化完成。
    bool magnetometer_available_;  // AK8963 是否已经初始化完成。
    bool has_magnetic_sample_;     // 是否至少读到过一次有效磁场样本。
};

} // imu 命名空间
