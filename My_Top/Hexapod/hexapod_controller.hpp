#pragma once

#include "Servo_Manager.hpp"
#include "tripod_gait.hpp"

namespace hexapod {

/**
 * @brief 六足算法与 LX224 舵机管理器之间的总控制器。
 *
 * 数据流为：
 * MotionCommand → TripodGait → 足端目标 → 逆运动学机构角
 * → 零位/方向/限位转换 → Servo_Manager。
 *
 * 本类不读取遥控器，也不使用 MPU9250。上层任务只需设置命令并按固定周期
 * 调用 update()。Servo_Manager 必须先由系统初始化任务完成初始化。
 */
class HexapodController {
public:
    /**
     * @brief 绑定现有舵机管理器。
     * @param servo_manager 已存在且生命周期覆盖本控制器的舵机管理器。
     */
    explicit HexapodController(Servo_Manager& servo_manager);

    /**
     * @brief 初始化步态默认站立点并允许后续 update()。
     * @return 当前配置初始化成功时返回 true。
     */
    bool init();

    /**
     * @brief 设置后续周期使用的运动命令。
     * @param command 原算法尺度的 vx、vy 和 yaw。
     */
    void setCommand(const MotionCommand& command);

    /**
     * @brief 将运动命令清零。
     *
     * 该函数本身不发送舵机命令；必须继续调用 update() 才会下发站立角。
     */
    void stop();

    /**
     * @brief 设置机身平移偏移。
     * @param body_position_mm X/Y/Z 偏移量，单位为毫米。
     */
    void setBodyPosition(const Position3f& body_position_mm);

    /**
     * @brief 替换完整机构配置。
     * @param config 新的腿长、安装位置、零位、方向和限位配置。
     *
     * 调用后 initialized_ 会清零，必须重新调用 init()。
     */
    void setConfig(const HexapodConfig& config);

    /**
     * @brief 完成一次步态计算并向六条腿发送目标角度。
     * @param dt_seconds 任务真实调用周期，单位为秒；当前建议先使用 0.02F。
     * @return 计算和发送结果，详见 ControlStatus。
     */
    ControlStatus update(float dt_seconds);

    /**
     * @brief 立即计算默认站立角并使用指定时间下发。
     * @param move_time_ms 舵机移动到站立姿态所用时间，单位为毫秒。
     * @return 计算和发送结果，详见 ControlStatus。
     */
    ControlStatus stand(uint16_t move_time_ms = 1000U);

    /**
     * @brief 获取当前配置。
     * @return 控制器内部配置的只读引用。
     */
    const HexapodConfig& config() const;

    /**
     * @brief 获取最近一次逆运动学输出。
     * @return 长度为 6 的内部数组，角度单位为弧度。
     */
    const JointAngles* jointTargets() const;

    /**
     * @brief 获取最近一次舵机角度转换结果。
     * @return 6×3 内部数组，角度单位为度。
     */
    const float (*servoTargetsDeg() const)[kJointCount];

    /**
     * @brief 获取最近一次足端轨迹目标。
     * @return 长度为 6 的内部数组，位置单位为毫米。
     */
    const Position3f* footTargets() const;

    /**
     * @brief 获取当前运动命令对应的完整步态周期。
     * @return 周期时间，单位为毫秒。
     */
    float gaitPeriodMs() const;

private:
    // 把机构弧度转换为考虑每腿零位、方向和限位后的舵机角度制目标。
    bool convertToServoTargets();

    // 按腿号依次调用现有 Servo_Manager::move_leg() 发送目标。
    bool sendServoTargets(uint16_t move_time_ms);

    Servo_Manager& servo_manager_;                            // 外部舵机管理器引用，不由本类初始化或销毁
    HexapodConfig config_;                                    // 当前使用的完整配置副本
    TripodGait gait_;                                         // 足端轨迹和逆运动学生成器
    MotionCommand command_;                                   // 当前用户运动命令的本地副本
    JointAngles joint_targets_[kLegCount] = {};               // 最近一次计算的六腿机构角(rad)
    float servo_targets_deg_[kLegCount][kJointCount] = {};    // 最近一次转换后的舵机目标角(°)
    bool initialized_ = false;                                // init() 成功后置位
};

// 全局控制器绑定全局 g_servo_mgr，便于 FreeRTOS 任务直接使用。
extern HexapodController g_hexapod_controller;

} // namespace hexapod
