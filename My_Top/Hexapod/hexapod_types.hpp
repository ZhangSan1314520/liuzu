#pragma once

#include <cstdint>

namespace hexapod {

// 六足模块使用的固定数量。
constexpr uint8_t kLegCount = 6U;                             // 腿数
constexpr uint8_t kJointCount = 3U;                           // 每条腿的关节数
constexpr float kPi = 3.14159265358979323846F;                // 圆周率

// 三维坐标，长度单位统一为毫米。
struct Position3f {
    float x = 0.0F;                                          // 水平X坐标
    float y = 0.0F;                                          // 水平Y坐标
    float z = 0.0F;                                          // 高度Z坐标
};

// 单条腿的三个机构角，单位为弧度。
struct JointAngles {
    // 下标0、1、2依次表示髋关节、第二关节、第三关节。
    float value[kJointCount] = {0.0F, 0.0F, 0.0F};
};

// 机器人移动命令，三个分量统一使用 -1.0 到 1.0 的归一化范围。
struct MotionCommand {
    float vx = 0.0F;                                         // X方向，正负号表示相反方向
    float vy = 0.0F;                                         // Y方向，正负号表示相反方向
    float yaw = 0.0F;                                        // 绕Z轴旋转，正负号表示相反方向
};

// 单条腿的安装参数和舵机参数。
struct LegConfig {
    Position3f mount_position_mm;                             // 髋关节相对机身中心的位置
    float stand_hip_yaw_rad = 0.0F;                          // 默认站立时髋关节朝向
    float servo_zero_rad[kJointCount] = {};                  // 三个舵机的机械零位
    float servo_direction[kJointCount] = {1.0F, 1.0F, 1.0F}; // 三个舵机的安装方向，取1或-1
    float servo_min_deg[kJointCount] = {-120.0F, -120.0F, -120.0F}; // 最小允许角度
    float servo_max_deg[kJointCount] = {120.0F, 120.0F, 120.0F};    // 最大允许角度
};

// 整台六足机器人的机械尺寸和步态参数。
struct HexapodConfig {
    float link1_mm = 53.0F;                                  // 第一段腿长
    float link2_mm = 80.0F;                                  // 第二段腿长
    float link3_mm = 144.0F;                                 // 第三段腿长
    float stand_joint2_rad = 40.0F / 180.0F * kPi;            // 第二关节默认站立角
    float stand_joint3_rad = -110.0F / 180.0F * kPi;          // 第三关节默认站立角
    float joint2_min_rad = -0.1F * kPi;                       // 第二关节计算下限
    float joint2_max_rad = 0.5F * kPi;                        // 第二关节计算上限
    float joint3_min_rad = -(7.0F / 9.0F) * kPi;              // 第三关节计算下限
    float joint3_max_rad = -(1.0F / 6.0F) * kPi;              // 第三关节计算上限
    float max_stride_mm = 40.0F;                              // 足端前后落点的最大距离
    float max_yaw_step_rad = 10.0F / 180.0F * kPi;            // 一个周期内的最大转向角
    float step_height_mm = 18.0F;                             // 摆动腿最大抬脚高度
    float gait_period_ms = 1000.0F;                           // 完整步态周期
    float stance_ratio = 0.60F;                               // 每条腿在一个周期中的着地比例
    float command_deadband = 0.02F;                           // 小命令死区，避免原地抖动
    float command_slew_per_second = 2.0F;                     // 命令每秒最大变化量
    float max_update_dt_seconds = 0.06F;                      // 单次允许推进的最大时间
    LegConfig legs[kLegCount];                                // 六条腿的独立配置
};

// 控制器执行一次update()或stand()后的结果。
enum class ControlStatus : uint8_t {
    Ok = 0U,                                                  // 成功
    NotInitialized,                                          // 控制器未初始化
    NotReady,                                                // 已初始化但尚未成功执行 stand()
    InvalidArgument,                                         // 输入参数错误
    KinematicsError,                                         // 足端位置无法转换为关节角
    JointLimitError,                                         // 目标超过舵机安全角度
    ServoError,                                               // 舵机发送失败
    Fault,                                                    // 上次更新失败，需要 stand() 恢复
};

// 创建默认机械参数和六条腿配置。
HexapodConfig makeDefaultConfig();

} // namespace hexapod
