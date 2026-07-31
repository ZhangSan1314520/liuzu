#pragma once

#include <cstdint>

namespace hexapod {

// 模块内所有数组都使用固定腿数和关节数，避免各文件出现重复的魔法数字。
constexpr uint8_t kLegCount = 6U;                             // 六足机器人共有 6 条腿
constexpr uint8_t kJointCount = 3U;                           // 每条腿依次包含髋、膝、踝 3 个关节
constexpr float kPi = 3.14159265358979323846F;                // 单精度圆周率，角度计算统一使用弧度

/**
 * @brief 三维位置或位移。
 *
 * 坐标约定沿用参考项目：
 * - X、Y 位于机身水平面；
 * - Z 垂直于机身平面；
 * - 所有长度统一使用毫米，禁止在调用处混入米。
 *
 * 该类型既用于描述髋关节安装点，也用于描述足端相对髋关节的位置。
 */
struct Position3f {
    float x = 0.0F;                                          // X 轴位置或位移(mm)
    float y = 0.0F;                                          // Y 轴位置或位移(mm)
    float z = 0.0F;                                          // Z 轴位置或位移(mm)
};

/**
 * @brief 单条腿的机构关节角。
 *
 * value 下标固定为：
 * - value[0]：髋关节水平旋转角；
 * - value[1]：第二关节俯仰角；
 * - value[2]：第三关节俯仰角。
 *
 * 这里保存的是运动学角度而不是舵机协议角度，单位统一为弧度。
 * 舵机零位、安装方向和角度制转换由 HexapodController 统一处理。
 */
struct JointAngles {
    float value[kJointCount] = {0.0F, 0.0F, 0.0F};
};

/**
 * @brief 用户输入的机身运动命令。
 *
 * 为保持参考项目步幅与周期计算结果，该命令继续使用原项目的经验尺度，
 * 不是严格的 mm/s 或 rad/s。控制器内部会限制到 config.max_command。
 *
 * 调试时建议先使用 10~20，确认方向正确后再逐步增大。
 */
struct MotionCommand {
    float vx = 0.0F;                                         // 机身 X 方向运动命令，正负号决定方向
    float vy = 0.0F;                                         // 机身 Y 方向运动命令，正负号决定方向
    float yaw = 0.0F;                                        // 绕 Z 轴旋转命令，正负号决定转向
};

/**
 * @brief 单条腿的安装、零位和安全限位配置。
 *
 * 运动学只关心机构角度，不应包含具体舵机安装差异。因此所有实机差异
 * 都集中在本结构中。若某条腿方向或零位不同，只修改对应 legs[i]，
 * 不需要修改逆运动学或三角步态公式。
 */
struct LegConfig {
    Position3f mount_position_mm;                             // 髋关节安装点相对机身中心的位置(mm)
    float stand_hip_yaw_rad = 0.0F;                          // 默认站立时髋关节在机身平面内的朝向(rad)
    float servo_zero_rad[kJointCount] = {};                  // 机构角减去此值后得到以舵机零位为中心的角度(rad)
    float servo_direction[kJointCount] = {1.0F, 1.0F, 1.0F}; // 舵机正方向，方向相反时将对应元素改为 -1
    float servo_min_deg[kJointCount] = {-120.0F, -120.0F, -120.0F}; // 三个舵机允许下发的最小角度(°)
    float servo_max_deg[kJointCount] = {120.0F, 120.0F, 120.0F};    // 三个舵机允许下发的最大角度(°)
};

/**
 * @brief 六足机构尺寸、关节范围和步态经验参数。
 *
 * 默认值来自参考项目 Hexapod-master。前三段 link 长度决定运动学模型，
 * center_gain、max_step_radius_mm 等参数决定原步态的转弯和速度表现。
 * 修改机械尺寸后应重新验证默认站立点是否仍处于逆运动学工作空间内。
 */
struct HexapodConfig {
    float link1_mm = 53.0F;                                  // 髋关节水平连杆长度(mm)
    float link2_mm = 80.0F;                                  // 第二段连杆长度(mm)
    float link3_mm = 144.0F;                                 // 第三段连杆长度(mm)
    float stand_joint2_rad = 40.0F / 180.0F * kPi;            // 默认站立时第二关节机构角(rad)
    float stand_joint3_rad = -110.0F / 180.0F * kPi;          // 默认站立时第三关节机构角(rad)
    float joint2_min_rad = -0.1F * kPi;                       // 第二关节逆解输出下限(rad)
    float joint2_max_rad = 0.5F * kPi;                        // 第二关节逆解输出上限(rad)
    float joint3_min_rad = -(7.0F / 9.0F) * kPi;              // 第三关节逆解输出下限(rad)
    float joint3_max_rad = -(1.0F / 6.0F) * kPi;              // 第三关节逆解输出上限(rad)
    float center_gain = 500.0F;                               // 原算法瞬时转动圆心距离的经验增益
    float max_step_radius_mm = 60.0F;                         // 足端轨迹允许的最大步幅半径(mm)
    float max_command = 198.0F;                               // vx、vy、yaw 输入绝对值上限
    float min_lift_radius_mm = 15.0F;                         // 小步幅时提高抬脚倍率的判断阈值(mm)
    float nominal_period_ms = 1000.0F;                        // 低速时一个完整步态周期的默认时间(ms)
    LegConfig legs[kLegCount];                                // 6 条腿各自的安装、零位和限位配置
};

/**
 * @brief 六足控制器单次调用结果。
 *
 * 调用者应至少处理 ServoError 和 KinematicsError；出现错误时先将运动命令
 * 清零，再根据实际机器人安全策略决定保持站立或停止舵机输出。
 */
enum class ControlStatus : uint8_t {
    Ok = 0U,                                                  // 本次计算和六腿命令发送均成功
    NotInitialized,                                          // 尚未调用 HexapodController::init()
    InvalidArgument,                                         // dt 非法、不是有限数或小于等于零
    KinematicsError,                                         // 足端无解或计算产生非法数值
    ServoError,                                               // 至少一条腿的舵机命令发送失败
};

/**
 * @brief 创建参考项目默认配置。
 * @return 包含底盘尺寸、6 条腿安装点、默认零位和方向的完整配置。
 *
 * 若实机零位或方向不同，应先取得返回值、修改 legs 数组，然后在 init()
 * 之前调用 HexapodController::setConfig()。
 */
HexapodConfig makeDefaultConfig();

} // namespace hexapod
