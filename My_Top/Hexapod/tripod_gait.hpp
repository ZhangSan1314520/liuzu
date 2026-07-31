#pragma once

#include "hexapod_kinematics.hpp"

namespace hexapod {

/**
 * @brief 两组三角步态轨迹生成器。
 *
 * 腿按编号分为：
 * - A 组：0、2、4；
 * - B 组：1、3、5。
 *
 * 一组处于支撑相贴地向后运动时，另一组处于摆动相抬脚向前返回。
 * 本类输出六条腿的足端目标和机构关节角，不直接访问 Servo_Manager。
 */
class TripodGait {
public:
    /**
     * @brief 创建步态生成器并绑定配置。
     * @param config 机构和步态参数，生命周期必须长于本对象。
     */
    explicit TripodGait(const HexapodConfig& config);

    /**
     * @brief 根据默认站立角计算六个默认足端位置。
     * @return 当前配置能够完成初始化时返回 true。
     *
     * 使用前必须调用一次；setConfig() 重建步态对象后也必须重新调用。
     */
    bool init();

    /**
     * @brief 清零命令、机身偏移和步态相位，恢复默认站立目标。
     */
    void reset();

    /**
     * @brief 设置运动命令，内部会按照 config.max_command 限幅。
     * @param command 原算法尺度的 vx、vy 和 yaw 命令。
     */
    void setCommand(const MotionCommand& command);

    /**
     * @brief 设置机身相对默认站立位置的平移量。
     * @param body_position_mm 机身 X/Y/Z 偏移，单位为毫米。
     *
     * 机身向某方向移动，等价于各足端在机身坐标系中向反方向移动。
     */
    void setBodyPosition(const Position3f& body_position_mm);

    /**
     * @brief 按真实时间推进相位并生成六条腿当前关节角。
     * @param dt_seconds 距离上次调用的真实时间，单位为秒，必须大于 0。
     * @param output 长度为 6 的输出数组，依次写入腿 0~5 的三个机构角。
     * @param move_time_ms 输出建议舵机运动时间，等于 dt 转换后的毫秒值。
     * @return 六条腿的足端目标都能完成逆运动学时返回 true。
     */
    bool update(float dt_seconds, JointAngles output[kLegCount], uint16_t& move_time_ms);

    /**
     * @brief 获取最近一次计算的六个足端目标。
     * @return 内部数组首地址，顺序为腿 0~5；调用者不能释放该指针。
     */
    const Position3f* footTargets() const;

    /**
     * @brief 获取当前命令计算得到的完整步态周期。
     * @return 周期时间，单位为毫秒。
     */
    float gaitPeriodMs() const;

private:
    // 根据平移和旋转命令计算瞬时转动圆心、步幅及完整周期。
    bool calculateCenterAndPace(Position3f& center, float& step_radius_mm, float& period_ms) const;

    // 根据当前相位计算六条腿的支撑相或摆动相足端目标。
    bool calculateFootTargets(const Position3f& center, float step_radius_mm);

    // 三个命令均进入死区时返回 true，用于直接输出稳定站立点。
    bool commandIsZero() const;

    const HexapodConfig& config_;                             // 机构和步态配置引用
    HexapodKinematics kinematics_;                            // 六条腿共用同一套单腿运动学模型
    Position3f default_feet_[kLegCount] = {};                 // 默认机身位置下的六个站立足端坐标
    Position3f standing_feet_[kLegCount] = {};                // 加入机身平移补偿后的站立中心坐标
    Position3f foot_targets_[kLegCount] = {};                 // 当前相位生成的六个足端目标坐标
    Position3f body_position_mm_;                             // 当前机身平移命令(mm)
    MotionCommand command_;                                  // 最近一次设置的运动命令
    float phase_ = 0.0F;                                     // 归一化周期相位，范围为 [0, 1)
    float gait_period_ms_ = 1000.0F;                          // 当前命令对应的完整步态周期(ms)
    bool initialized_ = false;                               // init() 成功后置位，阻止未初始化计算
};

} // namespace hexapod
