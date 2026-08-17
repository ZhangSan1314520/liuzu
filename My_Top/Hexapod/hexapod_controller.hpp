#pragma once

#include "Servo_Manager.hpp"
#include "tripod_gait.hpp"

namespace hexapod {

// 六足模块的最上层控制器。
// 它负责调用步态计算、转换舵机角度并交给Servo_Manager发送。
class HexapodController {
public:
    // 绑定已经存在的舵机管理器。
    explicit HexapodController(Servo_Manager& servo_manager);

    // 初始化六条腿的默认站立位置。
    bool init();

    // 设置后续update()使用的移动命令。
    void setCommand(const MotionCommand& command);

    // 清空移动命令。下次update()时发送站立目标。
    void stop();

    // 设置机身X、Y、Z位置偏移，单位为毫米。
    void setBodyPosition(const Position3f& body_position_mm);

    // 替换机械和步态配置。调用后必须重新init()。
    void setConfig(const HexapodConfig& config);

    // 完成一次计算和舵机发送，dt单位为秒。
    ControlStatus update(float dt_seconds);

    // 使用指定时间移动到默认站立姿态。
    ControlStatus stand(uint16_t move_time_ms = 1000U);

    // 返回当前配置，只允许读取。
    const HexapodConfig& config() const;

    // 返回最近一次计算出的六组机构角，单位为弧度。
    const JointAngles* jointTargets() const;

    // 返回最近一次发送前的6×3舵机角度，单位为度。
    const float (*servoTargetsDeg() const)[kJointCount];

    // 返回最近一次计算出的六个足端位置。
    const Position3f* footTargets() const;

    // 返回当前完整步态周期，单位为毫秒。
    float gaitPeriodMs() const;

private:
    // 把机构角转换为考虑机械零位、安装方向和限位的舵机角。
    bool convertToServoTargets();

    // 把六条腿的舵机角发送给Servo_Manager。
    bool sendServoTargets(uint16_t move_time_ms);

    Servo_Manager& servo_manager_;                            // 底层舵机管理器
    HexapodConfig config_;                                    // 当前配置
    TripodGait gait_;                                         // 三角步态计算
    MotionCommand command_;                                   // 当前移动命令
    JointAngles joint_targets_[kLegCount] = {};               // 六条腿的机构角
    float servo_targets_deg_[kLegCount][kJointCount] = {};    // 六条腿的舵机角
    bool initialized_ = false;                                // 是否完成初始化
};

// 全局六足控制器，内部绑定全局g_servo_mgr。
extern HexapodController g_hexapod_controller;

} // namespace hexapod
