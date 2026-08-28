#pragma once

#include "Servo_Manager.hpp"
#include "hexapod_kinematics.hpp"
#include "tripod_gait.hpp"

namespace hexapod {

// 六足模块的最上层控制器，负责轨迹、逆解、舵机映射和发送。
class HexapodController {
public:
    // 绑定已经存在的舵机管理器。
    explicit HexapodController(Servo_Manager& servo_manager);

    // 本类内部成员引用自身配置，禁止复制和移动。
    HexapodController(const HexapodController&) = delete;
    HexapodController& operator=(const HexapodController&) = delete;
    HexapodController(HexapodController&&) = delete;
    HexapodController& operator=(HexapodController&&) = delete;

    // 验证配置并初始化默认站立位置。
    bool init();

    // 设置 -1.0 到 1.0 的归一化运动命令。
    bool setCommand(const MotionCommand& command);

    // 请求平滑停止；需要继续周期调用 update()。
    void stop();

    // 设置机身 X、Y、Z 平移，单位为毫米。
    bool setBodyPosition(const Position3f& body_position_mm);

    // 替换机械和步态配置，成功后必须重新调用 init()。
    bool setConfig(const HexapodConfig& config);

    // 完成一次轨迹计算、六腿逆解、整帧检查和舵机发送。
    ControlStatus update(float dt_seconds);

    // 清除运动状态，并使用指定时间移动到默认站立姿态。
    ControlStatus stand(uint16_t move_time_ms = 1000U);

    // 返回当前配置，只允许读取。
    const HexapodConfig& config() const;

    // 返回最近一次通过全部检查的六组机构角，单位为弧度。
    const JointAngles* jointTargets() const;

    // 返回最近一次通过全部检查的 6×3 舵机角，单位为度。
    const float (*servoTargetsDeg() const)[kJointCount];

    // 返回步态层最近一次生成的六个足端位置。
    const Position3f* footTargets() const;

    // 返回固定的完整步态周期，单位为毫秒。
    float gaitPeriodMs() const;

    // 平滑命令尚未归零时返回 true。
    bool moving() const;

private:
    // 检查机械尺寸、步态参数和每个舵机配置。
    static bool configIsValid(const HexapodConfig& config);

    // 将六个足端目标全部转换为机构角，任一腿失败则整帧失败。
    bool solveFootTargets(const Position3f feet[kLegCount],
                          JointAngles output[kLegCount]) const;

    // 将机构角转换为考虑零位、方向和限位的舵机角。
    bool convertToServoTargets(const JointAngles joints[kLegCount],
                               float output[kLegCount][kJointCount]) const;

    // 保存一帧已经通过验证的机构角和舵机角。
    void commitTargets(const JointAngles joints[kLegCount],
                       const float servos[kLegCount][kJointCount]);

    // 把当前完整舵机目标交给 Servo_Manager。
    bool sendServoTargets(uint16_t move_time_ms);

    Servo_Manager& servo_manager_;                            // 底层舵机管理器
    HexapodConfig config_;                                    // 当前机械和步态配置
    HexapodKinematics kinematics_;                            // 单腿正逆运动学
    TripodGait gait_;                                         // 六腿三脚步态轨迹
    JointAngles joint_targets_[kLegCount] = {};               // 最近一次有效机构角
    float servo_targets_deg_[kLegCount][kJointCount] = {};    // 最近一次有效舵机角
    bool initialized_ = false;                                // 是否完成配置和站立目标检查
    bool ready_ = false;                                      // 是否成功发送过默认站立姿态
    bool faulted_ = false;                                    // 更新失败后保持当前姿态
};

// 全局六足控制器，内部绑定全局 g_servo_mgr。
extern HexapodController g_hexapod_controller;

} // namespace hexapod
