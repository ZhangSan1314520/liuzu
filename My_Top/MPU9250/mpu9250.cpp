#include "mpu9250.hpp"

// 本文件实现 MPU9250 主芯片和内部 AK8963 磁力计的 I2C 访问。
// 重要设计点：一次读取主芯片 14 字节保证加速度/温度/陀螺仪同步；
// 磁力计以 100Hz 独立更新，失败时不拖垮主采样，而是交给融合层自动退回六轴。
namespace
{

// MPU9250 主芯片寄存器地址。
constexpr uint8_t kMpuWhoAmIRegister = 0x75U;
constexpr uint8_t kMpuExpectedWhoAmI = 0x71U; // MPU9250 正常返回 0x71；如果是 0x73 可能是 MPU9255。
constexpr uint8_t kMpuPowerManagement1 = 0x6BU;
constexpr uint8_t kMpuPowerManagement2 = 0x6CU;
constexpr uint8_t kMpuSampleRateDivider = 0x19U;
constexpr uint8_t kMpuConfig = 0x1AU;
constexpr uint8_t kMpuGyroConfig = 0x1BU;
constexpr uint8_t kMpuAccelConfig = 0x1CU;
constexpr uint8_t kMpuAccelConfig2 = 0x1DU;
constexpr uint8_t kMpuInterruptPinConfig = 0x37U;
constexpr uint8_t kMpuAccelOutput = 0x3BU; // 从这里开始连续 14 字节：accel(6) + temp(2) + gyro(6)。

// AK8963 磁力计寄存器地址。MPU9250 里磁力计是独立 I2C 从机。
constexpr uint8_t kMagAddress = 0x0CU;
constexpr uint8_t kMagWhoAmIRegister = 0x00U;
constexpr uint8_t kMagExpectedWhoAmI = 0x48U;
constexpr uint8_t kMagStatus1 = 0x02U;
constexpr uint8_t kMagOutput = 0x03U; // 从这里开始连续 7 字节：mag(6) + ST2(1)。
constexpr uint8_t kMagControl1 = 0x0AU;
constexpr uint8_t kMagSensitivityAdjustment = 0x10U;

// AK8963 状态位和工作模式。
constexpr uint8_t kMagDataReady = 0x01U;
constexpr uint8_t kMagOverflow = 0x08U;
constexpr uint8_t kMagPowerDown = 0x00U;
constexpr uint8_t kMagFuseRomAccess = 0x0FU;
constexpr uint8_t kMagContinuous100Hz16Bit = 0x16U; // 0x10 表示 16 位输出，0x06 表示连续测量 2 模式 100Hz。

// 单位换算常量。
constexpr float kGravityMps2 = 9.80665F;
constexpr float kDegreesToRadians = 0.01745329251994329577F;
constexpr float kMagUtPerLsb16Bit = 0.15F;
constexpr uint32_t kMagneticStaleTimeoutMs = 50U; // 超过该时间没有新磁场就退回六轴。

// MPU9250 主数据寄存器是高字节在前。
int16_t readBigEndianInt16(const uint8_t *data)
{
    return static_cast<int16_t>(
        (static_cast<uint16_t>(data[0]) << 8U) |
        static_cast<uint16_t>(data[1]));
}

// AK8963 磁力计输出是低字节在前。
int16_t readLittleEndianInt16(const uint8_t *data)
{
    return static_cast<int16_t>(
        (static_cast<uint16_t>(data[1]) << 8U) |
        static_cast<uint16_t>(data[0]));
}

// 软铁补偿使用 3x3 矩阵乘法，默认矩阵为单位矩阵。
imu::Vector3f multiplyMatrix(const float matrix[3][3], const imu::Vector3f &value)
{
    imu::Vector3f result;
    result.x = matrix[0][0] * value.x + matrix[0][1] * value.y + matrix[0][2] * value.z;
    result.y = matrix[1][0] * value.x + matrix[1][1] * value.y + matrix[1][2] * value.z;
    result.z = matrix[2][0] * value.x + matrix[2][1] * value.y + matrix[2][2] * value.z;
    return result;
}

} // 匿名命名空间

namespace imu
{

Mpu9250::Mpu9250(I2C_HandleTypeDef *i2c, uint8_t address)
    : i2c_(i2c),
      address_(address),
      config_(defaultConfig()),
      calibration_(defaultCalibration()),
      axis_transform_(identityTransform()),
      status_(Mpu9250Status::NotInitialized),
      accel_scale_mps2_(0.0F),
      gyro_scale_rads_(0.0F),
      mag_factory_adjust_{1.0F, 1.0F, 1.0F},
      last_mag_{0, 0, 0},
      last_mag_update_ms_(0U),
      initialized_(false),
      magnetometer_available_(false),
      has_magnetic_sample_(false)
{
}

// 默认参数偏向机器人实时姿态：采样足够快，DLPF 又能压住一部分振动噪声。
Mpu9250Config Mpu9250::defaultConfig()
{
    Mpu9250Config config;
    // 舵机/机器人运动里偶尔会有冲击，+-8g 比 +-2g 更不容易饱和。
    config.accel_range = AccelRange::G8;
    // 先用最大陀螺仪量程，避免快速转动时削顶；如果噪声太大可以改小。
    config.gyro_range = GyroRange::Dps2000;
    // 41Hz 是一个折中值：姿态响应还够快，同时能压住部分机械振动。
    config.bandwidth = DlpfBandwidth::Hz41;
    // DLPF 开启时内部采样基准约 1kHz，divider=9 得到 1kHz/(1+9)=100Hz。
    config.sample_rate_divider = 9U;
    config.enable_magnetometer = true;
    config.io_timeout_ms = 5U;
    return config;
}

// 默认校准表示“不做补偿”：偏置为 0，比例和软铁矩阵为 1。
ImuCalibration Mpu9250::defaultCalibration()
{
    // {} 会把所有偏置清零，也把 3x3 矩阵清零；下面必须把比例项补成 1。
    ImuCalibration calibration = {};
    calibration.accel_scale.x = 1.0F;
    calibration.accel_scale.y = 1.0F;
    calibration.accel_scale.z = 1.0F;
    calibration.mag_soft_iron[0][0] = 1.0F;
    calibration.mag_soft_iron[1][1] = 1.0F;
    calibration.mag_soft_iron[2][2] = 1.0F;
    return calibration;
}

// 默认不改变坐标轴。实际装机后通常需要按 PCB 朝向重新设置。
AxisTransform Mpu9250::identityTransform()
{
    AxisTransform transform;
    transform.x_index = 0U;
    transform.y_index = 1U;
    transform.z_index = 2U;
    transform.x_sign = 1;
    transform.y_sign = 1;
    transform.z_sign = 1;
    return transform;
}

bool Mpu9250::init()
{
    return init(defaultConfig());
}

bool Mpu9250::init(const Mpu9250Config &config)
{
    // 重新初始化前先清状态，避免上一次残留的磁力计样本被误用。
    initialized_ = false;
    magnetometer_available_ = false;
    has_magnetic_sample_ = false;
    last_mag_[0] = 0;
    last_mag_[1] = 0;
    last_mag_[2] = 0;
    last_mag_update_ms_ = 0U;

    // 先校验枚举底层值，避免非法配置被移位后写进量程或滤波寄存器。
    const uint8_t accel_range_value = static_cast<uint8_t>(config.accel_range);
    const uint8_t gyro_range_value = static_cast<uint8_t>(config.gyro_range);
    const uint8_t bandwidth_value = static_cast<uint8_t>(config.bandwidth);
    // address_ 是 7 位 I2C 地址，所以合法范围最大 0x7F；timeout 为 0 会让 HAL 调用不可靠。
    if ((i2c_ == nullptr) ||
        (address_ > 0x7FU) ||
        (config.io_timeout_ms == 0U) ||
        (accel_range_value > static_cast<uint8_t>(AccelRange::G16)) ||
        (gyro_range_value > static_cast<uint8_t>(GyroRange::Dps2000)) ||
        (bandwidth_value < static_cast<uint8_t>(DlpfBandwidth::Hz184)) ||
        (bandwidth_value > static_cast<uint8_t>(DlpfBandwidth::Hz5)))
    {
        status_ = Mpu9250Status::InvalidArgument;
        return false;
    }

    config_ = config;
    updateScaleFactors();

    // 身份值只在初始化时使用，不需要长期保存在对象中。
    uint8_t identity = 0U;
    if (!readMpuRegisters(kMpuWhoAmIRegister, &identity, 1U))
    {
        status_ = Mpu9250Status::MpuReadFailed;
        return false;
    }

    if (identity != kMpuExpectedWhoAmI)
    {
        status_ = Mpu9250Status::MpuNotFound;
        return false;
    }

    // 复位后选择 PLL 时钟源，打开所有轴。
    // 写 0x80 触发设备复位。复位后寄存器会回到默认值，所以后面必须重新配置。
    if (!writeMpuRegister(kMpuPowerManagement1, 0x80U))
    {
        return false;
    }
    HAL_Delay(100U);

    // 0x01 选择 X 轴陀螺 PLL 作为时钟源，比内部 RC 更稳。
    if (!writeMpuRegister(kMpuPowerManagement1, 0x01U) ||
        !writeMpuRegister(kMpuPowerManagement2, 0x00U))
    {
        return false;
    }
    HAL_Delay(10U);

    // 枚举值已校验，直接复用并移动到寄存器的量程位。
    const uint8_t gyro_range_register = static_cast<uint8_t>(gyro_range_value << 3U);
    const uint8_t accel_range_register = static_cast<uint8_t>(accel_range_value << 3U);

    // 允许 I2C bypass 后，AK8963 会直接挂在同一条 I2C 总线上。
    if (!writeMpuRegister(kMpuConfig, bandwidth_value) ||
        !writeMpuRegister(kMpuSampleRateDivider, config_.sample_rate_divider) ||
        !writeMpuRegister(kMpuGyroConfig, gyro_range_register) ||
        !writeMpuRegister(kMpuAccelConfig, accel_range_register) ||
        !writeMpuRegister(kMpuAccelConfig2, bandwidth_value) ||
        // 只打开 I2C bypass，使 STM32 可以直接访问 AK8963；采样由上层定时轮询。
        !writeMpuRegister(kMpuInterruptPinConfig, 0x02U))
    {
        return false;
    }

    // AK8963 失败只表示没有绝对航向，主加速度计和陀螺仪仍可继续六轴运行。
    Mpu9250Status magnetometer_status = Mpu9250Status::Ok;
    if (config_.enable_magnetometer && !initMagnetometer())
    {
        magnetometer_status = status_;
        magnetometer_available_ = false;
        has_magnetic_sample_ = false;
    }

    initialized_ = true;
    // init 返回 true 表示 MPU 主芯片可用；磁力计失败原因仍保留在 status 中。
    status_ = magnetometer_status;
    return true;
}

bool Mpu9250::readRaw(ImuRawData &data)
{
    data = {};
    if (!initialized_)
    {
        status_ = Mpu9250Status::NotInitialized;
        return false;
    }

    // 一次性连续读 14 字节，比单独读每个轴更快，也能保证同一时刻的数据一致。
    uint8_t buffer[14] = {};
    if (!readMpuRegisters(kMpuAccelOutput, buffer, sizeof(buffer)))
    {
        status_ = Mpu9250Status::MpuReadFailed;
        return false;
    }

    // 数据手册定义的顺序：AXH/AXL, AYH/AYL, AZH/AZL, TEMP, GXH/GXL, GYH/GYL, GZH/GZL。
    data.accel_x = readBigEndianInt16(&buffer[0]);
    data.accel_y = readBigEndianInt16(&buffer[2]);
    data.accel_z = readBigEndianInt16(&buffer[4]);
    data.temperature = readBigEndianInt16(&buffer[6]);
    data.gyro_x = readBigEndianInt16(&buffer[8]);
    data.gyro_y = readBigEndianInt16(&buffer[10]);
    data.gyro_z = readBigEndianInt16(&buffer[12]);

    // 磁力计读取失败不让整次 IMU 采样失败，上层融合会根据标志自动退回六轴。
    if (magnetometer_available_ && !updateMagnetometer(data))
    {
        data.magnetic_valid = false;
        data.magnetic_updated = false;
        return true;
    }

    status_ = Mpu9250Status::Ok;
    return true;
}

bool Mpu9250::read(ImuSample &sample)
{
    sample = {};
    if (!readRaw(sample.raw))
    {
        return false;
    }

    convertRawData(sample.raw, sample.physical);
    return true;
}

// 直接替换全部校准参数；建议由 Flash 参数区加载后一次性设置。
void Mpu9250::setCalibration(const ImuCalibration &calibration)
{
    calibration_ = calibration;
}

const ImuCalibration &Mpu9250::calibration() const
{
    return calibration_;
}

// 加速度、陀螺仪和已转换到 MPU 坐标的磁力计统一使用这一个安装方向。
bool Mpu9250::setAxisTransform(const AxisTransform &transform)
{
    if (!validTransform(transform))
    {
        status_ = Mpu9250Status::InvalidArgument;
        return false;
    }

    axis_transform_ = transform;
    status_ = Mpu9250Status::Ok;
    return true;
}

bool Mpu9250::magnetometerAvailable() const
{
    return magnetometer_available_;
}

Mpu9250Status Mpu9250::status() const
{
    return status_;
}

// HAL 使用 8 位设备地址，所以 7 位地址需要左移 1 位。
bool Mpu9250::writeMpuRegister(uint8_t reg, uint8_t value)
{
    const HAL_StatusTypeDef result = HAL_I2C_Mem_Write(
        i2c_,
        static_cast<uint16_t>(address_) << 1U,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        &value,
        1U,
        config_.io_timeout_ms);

    if (result != HAL_OK)
    {
        status_ = Mpu9250Status::MpuWriteFailed;
        return false;
    }
    return true;
}

// 主芯片读失败时这里不直接改 status，由调用者根据场景写更具体的状态。
bool Mpu9250::readMpuRegisters(uint8_t reg, uint8_t *data, uint16_t length)
{
    const HAL_StatusTypeDef result = HAL_I2C_Mem_Read(
        i2c_,
        static_cast<uint16_t>(address_) << 1U,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        length,
        config_.io_timeout_ms);
    return result == HAL_OK;
}

bool Mpu9250::writeMagRegister(uint8_t reg, uint8_t value)
{
    const HAL_StatusTypeDef result = HAL_I2C_Mem_Write(
        i2c_,
        static_cast<uint16_t>(kMagAddress) << 1U,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        &value,
        1U,
        config_.io_timeout_ms);

    if (result != HAL_OK)
    {
        status_ = Mpu9250Status::MagnetometerWriteFailed;
        return false;
    }
    return true;
}

bool Mpu9250::readMagRegisters(uint8_t reg, uint8_t *data, uint16_t length)
{
    const HAL_StatusTypeDef result = HAL_I2C_Mem_Read(
        i2c_,
        static_cast<uint16_t>(kMagAddress) << 1U,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        length,
        config_.io_timeout_ms);

    if (result != HAL_OK)
    {
        status_ = Mpu9250Status::MagnetometerReadFailed;
        return false;
    }
    return true;
}

// 初始化 AK8963：确认身份 -> 读取出厂灵敏度 -> 切到 16 位 100Hz 连续测量。
bool Mpu9250::initMagnetometer()
{
    HAL_Delay(10U);

    uint8_t identity = 0U;
    if (!readMagRegisters(kMagWhoAmIRegister, &identity, 1U))
    {
        return false;
    }
    if (identity != kMagExpectedWhoAmI)
    {
        status_ = Mpu9250Status::MagnetometerNotFound;
        return false;
    }

    // AK8963 的工厂灵敏度修正值必须从 Fuse ROM 模式读取。
    if (!writeMagRegister(kMagControl1, kMagPowerDown))
    {
        return false;
    }
    HAL_Delay(10U);
    if (!writeMagRegister(kMagControl1, kMagFuseRomAccess))
    {
        return false;
    }
    HAL_Delay(10U);

    // ASA 出厂修正每个轴不同，不读它磁场比例会有系统误差。
    uint8_t adjustment[3] = {};
    if (!readMagRegisters(kMagSensitivityAdjustment, adjustment, sizeof(adjustment)))
    {
        return false;
    }
    for (uint8_t axis = 0U; axis < 3U; ++axis)
    {
        mag_factory_adjust_[axis] =
            (static_cast<float>(adjustment[axis]) - 128.0F) / 256.0F + 1.0F;
    }

    if (!writeMagRegister(kMagControl1, kMagPowerDown))
    {
        return false;
    }
    HAL_Delay(10U);
    // 磁力计与默认主采样都使用 100Hz，方便上层按 10ms 周期统一读取。
    if (!writeMagRegister(kMagControl1, kMagContinuous100Hz16Bit))
    {
        return false;
    }
    HAL_Delay(10U);

    magnetometer_available_ = true;
    return true;
}

bool Mpu9250::updateMagnetometer(ImuRawData &data)
{
    // 先填入最近磁场；数值即使保留，也必须通过 valid 判断是否还能使用。
    data.mag_x = last_mag_[0];
    data.mag_y = last_mag_[1];
    data.mag_z = last_mag_[2];
    const uint32_t now_ms = HAL_GetTick();
    data.magnetic_valid =
        has_magnetic_sample_ &&
        (static_cast<uint32_t>(now_ms - last_mag_update_ms_) <= kMagneticStaleTimeoutMs);
    data.magnetic_updated = false;

    // 磁力计 100Hz，主循环可能更快；没有新数据时复用上一帧并标记 magnetic_updated=false。
    uint8_t status1 = 0U;
    if (!readMagRegisters(kMagStatus1, &status1, 1U))
    {
        return false;
    }
    // DRDY=0 表示 AK8963 还没准备好新数据，此时不算错误。
    if ((status1 & kMagDataReady) == 0U)
    {
        return true;
    }

    // 必须读 7 字节而不是只读 6 字节，因为 ST2 会锁存溢出状态并释放下一帧。
    uint8_t buffer[7] = {};
    if (!readMagRegisters(kMagOutput, buffer, sizeof(buffer)))
    {
        return false;
    }
    if ((buffer[6] & kMagOverflow) != 0U)
    {
        // 溢出样本不可信，清掉有效标志，让融合层降级。
        has_magnetic_sample_ = false;
        data.magnetic_valid = false;
        return true;
    }

    // ST2 必须和数据一起读出来，AK8963 才会释放下一帧数据。
    last_mag_[0] = readLittleEndianInt16(&buffer[0]);
    last_mag_[1] = readLittleEndianInt16(&buffer[2]);
    last_mag_[2] = readLittleEndianInt16(&buffer[4]);
    has_magnetic_sample_ = true;
    last_mag_update_ms_ = now_ms;
    data.mag_x = last_mag_[0];
    data.mag_y = last_mag_[1];
    data.mag_z = last_mag_[2];
    data.magnetic_valid = true;
    data.magnetic_updated = true;
    return true;
}

// 轴映射必须是三个不同输入轴的排列、符号为正负 1，并保持右手坐标系。
bool Mpu9250::validTransform(const AxisTransform &transform) const
{
    const bool indices_valid =
        (transform.x_index < 3U) &&
        (transform.y_index < 3U) &&
        (transform.z_index < 3U) &&
        (transform.x_index != transform.y_index) &&
        (transform.x_index != transform.z_index) &&
        (transform.y_index != transform.z_index);
    const bool signs_valid =
        ((transform.x_sign == 1) || (transform.x_sign == -1)) &&
        ((transform.y_sign == 1) || (transform.y_sign == -1)) &&
        ((transform.z_sign == 1) || (transform.z_sign == -1));
    if (!indices_valid || !signs_valid)
    {
        return false;
    }

    // 排列逆序数决定轴交换的奇偶性，再乘三个符号得到变换矩阵行列式。
    uint8_t inversions = 0U;
    inversions += (transform.x_index > transform.y_index) ? 1U : 0U;
    inversions += (transform.x_index > transform.z_index) ? 1U : 0U;
    inversions += (transform.y_index > transform.z_index) ? 1U : 0U;
    const int8_t permutation_sign = ((inversions & 1U) == 0U) ? 1 : -1;
    const int determinant =
        static_cast<int>(permutation_sign) *
        static_cast<int>(transform.x_sign) *
        static_cast<int>(transform.y_sign) *
        static_cast<int>(transform.z_sign);
    return determinant == 1;
}

// 把传感器原始坐标投到用户定义的机体坐标。
Vector3f Mpu9250::applyTransform(
    const Vector3f &value,
    const AxisTransform &transform) const
{
    const float input[3] = {value.x, value.y, value.z};
    Vector3f output;
    // 例如 {1,0,2,-1,1,1} 表示输出 X=-输入Y，输出 Y=输入X，输出 Z=输入Z。
    output.x = input[transform.x_index] * static_cast<float>(transform.x_sign);
    output.y = input[transform.y_index] * static_cast<float>(transform.y_sign);
    output.z = input[transform.z_index] * static_cast<float>(transform.z_sign);
    return output;
}

// 陀螺仪校准函数也会调用这里，所以这个函数只做量程换算和坐标映射，不减零偏。
Vector3f Mpu9250::convertGyroscope(const ImuRawData &raw) const
{
    Vector3f gyro;
    gyro.x = static_cast<float>(raw.gyro_x) * gyro_scale_rads_;
    gyro.y = static_cast<float>(raw.gyro_y) * gyro_scale_rads_;
    gyro.z = static_cast<float>(raw.gyro_z) * gyro_scale_rads_;
    return applyTransform(gyro, axis_transform_);
}

void Mpu9250::convertRawData(const ImuRawData &raw, ImuData &data) const
{
    // 换算顺序：原始计数 -> 物理单位 -> 坐标映射 -> 用户校准。
    Vector3f accel;
    accel.x = static_cast<float>(raw.accel_x) * accel_scale_mps2_;
    accel.y = static_cast<float>(raw.accel_y) * accel_scale_mps2_;
    accel.z = static_cast<float>(raw.accel_z) * accel_scale_mps2_;
    accel = applyTransform(accel, axis_transform_);
    // 加速度先扣零偏再乘比例。水平校准只会更新 bias，严格六面校准才会更新 scale。
    data.acceleration_mps2.x =
        (accel.x - calibration_.accel_bias_mps2.x) * calibration_.accel_scale.x;
    data.acceleration_mps2.y =
        (accel.y - calibration_.accel_bias_mps2.y) * calibration_.accel_scale.y;
    data.acceleration_mps2.z =
        (accel.z - calibration_.accel_bias_mps2.z) * calibration_.accel_scale.z;

    const Vector3f gyro = convertGyroscope(raw);
    data.angular_velocity_rads.x = gyro.x - calibration_.gyro_bias_rads.x;
    data.angular_velocity_rads.y = gyro.y - calibration_.gyro_bias_rads.y;
    data.angular_velocity_rads.z = gyro.z - calibration_.gyro_bias_rads.z;

    // 磁力计多一步工厂 ASA 修正，再做硬铁/软铁补偿。
    Vector3f mag_sensor;
    mag_sensor.x = static_cast<float>(raw.mag_x) * kMagUtPerLsb16Bit * mag_factory_adjust_[0];
    mag_sensor.y = static_cast<float>(raw.mag_y) * kMagUtPerLsb16Bit * mag_factory_adjust_[1];
    mag_sensor.z = static_cast<float>(raw.mag_z) * kMagUtPerLsb16Bit * mag_factory_adjust_[2];
    // MPU9250 封装内 AK8963 的固定方向是：MPU X=MAG Y、MPU Y=MAG X、MPU Z=-MAG Z。
    const Vector3f mag_mpu = {mag_sensor.y, mag_sensor.x, -mag_sensor.z};
    Vector3f mag = applyTransform(mag_mpu, axis_transform_);
    mag.x -= calibration_.mag_bias_ut.x;
    mag.y -= calibration_.mag_bias_ut.y;
    mag.z -= calibration_.mag_bias_ut.z;
    data.magnetic_field_ut = multiplyMatrix(calibration_.mag_soft_iron, mag);

    // 温度公式来自数据手册，主要用于调试温漂，不建议当环境温度传感器用。
    data.temperature_c = static_cast<float>(raw.temperature) / 333.87F + 21.0F;
    data.magnetic_valid = raw.magnetic_valid;
    data.magnetic_updated = raw.magnetic_updated;
}

// 根据初始化量程计算换算比例，避免每次 read 时都 switch。
void Mpu9250::updateScaleFactors()
{
    // 下面的 LSB/g 来自 MPU9250 数据手册，不同量程对应不同灵敏度。
    switch (config_.accel_range)
    {
    case AccelRange::G2:
        accel_scale_mps2_ = kGravityMps2 / 16384.0F;
        break;
    case AccelRange::G4:
        accel_scale_mps2_ = kGravityMps2 / 8192.0F;
        break;
    case AccelRange::G8:
        accel_scale_mps2_ = kGravityMps2 / 4096.0F;
        break;
    case AccelRange::G16:
        accel_scale_mps2_ = kGravityMps2 / 2048.0F;
        break;
    }

    // 陀螺仪数据手册给的是 LSB/(deg/s)，这里顺便乘 deg->rad。
    switch (config_.gyro_range)
    {
    case GyroRange::Dps250:
        gyro_scale_rads_ = kDegreesToRadians / 131.0F;
        break;
    case GyroRange::Dps500:
        gyro_scale_rads_ = kDegreesToRadians / 65.5F;
        break;
    case GyroRange::Dps1000:
        gyro_scale_rads_ = kDegreesToRadians / 32.8F;
        break;
    case GyroRange::Dps2000:
        gyro_scale_rads_ = kDegreesToRadians / 16.4F;
        break;
    }
}

} // imu 命名空间
