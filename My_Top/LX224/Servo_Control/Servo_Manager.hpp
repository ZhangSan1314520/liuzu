#pragma once                                                  // 只包含一次
#include "bsp.hpp"                                            // 引入板级支持
#include "LX224_Bus.hpp"                                      // 引入单总线驱动
#include <cstring>                                            // 提供 memcpy

class Servo_Manager {                                         // 六舵机管理器
public:
    bool init();                                              // 初始化 6 条总线
    bool set_id_map(const uint8_t ids[18]);                    // 设置 18 个舵机 ID 映射

    bool set_all_load(bool on);                               // 18 个舵机全部上/卸力矩

    // 控制一条腿：leg_id=0~5，angles_deg[3] = 髋/膝/踝，单位 -120.0f ~ +120.0f°
    bool move_leg(uint8_t leg_id, const float angles_deg[3], uint16_t time_ms);

    // 读一条腿 3 个舵机的位置，单位 -120.0f ~ +120.0f°
    bool read_leg_pos(uint8_t leg_id, float angles_deg[3]);

    // 读全部 18 个舵机位置到 states
    bool read_all_positions(LX224_ServoState states[18]);

    // 读全部 18 个舵机温度到 states[].temp
    bool read_all_temperatures(LX224_ServoState states[18]);

    // 读全部 18 个舵机角度限制到 limits
    bool read_all_angle_limits(LX224_AngleLimit limits[18]);

    // 直接访问底层总线（调试用）
    LX224_Bus* get_bus(uint8_t leg_id);

    // 单个关节控制：leg_id=0~5, joint_id=0~2（髋/膝/踝）
    bool move_single(uint8_t leg_id, uint8_t joint_id, float angle_deg, uint16_t time_ms);
    bool set_single_load(uint8_t leg_id, uint8_t joint_id, bool on);
    bool read_single_pos(uint8_t leg_id, uint8_t joint_id, float& angle_deg);
    bool read_single_temp(uint8_t leg_id, uint8_t joint_id, int8_t& temp);
    bool read_single_angle_limit(uint8_t leg_id, uint8_t joint_id, LX224_AngleLimit& limit);
    bool set_single_motor_speed(uint8_t leg_id, uint8_t joint_id, int16_t speed);
    bool set_single_led(uint8_t leg_id, uint8_t joint_id, bool on);

private:
    LX224_Bus buses_[6];                                      // 6 条总线
    uint8_t servo_ids_[18];                                   // 18 个舵机 ID 映射表
    static constexpr uint8_t LEGS = 6;                        // 腿数
    static constexpr uint8_t JOINTS = 3;                      // 每腿关节数

    uint8_t get_id(uint8_t leg_id, uint8_t joint_id) const;   // 查表获取舵机 ID
};

extern Servo_Manager g_servo_mgr;                             // 全局舵机管理器


