#include "Servo_Manager.hpp"                                  // 管理器头文件

Servo_Manager g_servo_mgr;                                    // 全局实例

bool Servo_Manager::init() {                                  // 初始化 6 条总线
    uint8_t default_ids[18] = {                               // 默认 ID 表
        1, 2, 3,   // 腿 0
        1, 2, 3,    // 腿 1
        1, 2, 3,    // 腿 2
        1, 2, 3,    // 腿 3
        1, 2, 3,   // 腿 4
        1, 2, 3,    // 腿 5
    };
    set_id_map(default_ids);// 转存18个舵机的 ID

    // 腿 0 总线配置
    LX224_BusCfg cfg0 = {                                     // 构造配置结构体
        .huart = LEG1_huart,                                  // 绑定 UART
        .txe_port = L1_TXEN_GPIO_Port,                        // TX 使能端口
        .txe_pin  = L1_TXEN_Pin,                              // TX 使能引脚
        .rxe_port = L1_RXEN_GPIO_Port,                        // RX 使能端口
        .rxe_pin  = L1_RXEN_Pin,                              // RX 使能引脚
        .tx_timeout_ms = 50,                                  // 发送超时 50ms
        .rx_timeout_ms = 50,                                  // 接收超时 50ms
        .dir_switch_delay_us = 10,                           // 方向切换延时 10us ???待测试实际值
    };
    if (!buses_[0].init(cfg0)) return false;                  // 初始化失败返回

    // 腿 1 总线配置
    LX224_BusCfg cfg1 = {
        .huart = LEG2_huart,
        .txe_port = L2_TXEN_GPIO_Port,
        .txe_pin  = L2_TXEN_Pin,
        .rxe_port = L2_RXEN_GPIO_Port,
        .rxe_pin  = L2_RXEN_Pin,
        .tx_timeout_ms = 50,
        .rx_timeout_ms = 50,
        .dir_switch_delay_us = 10,
    };
    if (!buses_[1].init(cfg1)) return false;

    // 腿 2 总线配置
    LX224_BusCfg cfg2 = {
        .huart = LEG3_huart,
        .txe_port = L3_TXEN_GPIO_Port,
        .txe_pin  = L3_TXEN_Pin,
        .rxe_port = L3_RXEN_GPIO_Port,
        .rxe_pin  = L3_RXEN_Pin,
        .tx_timeout_ms = 50,
        .rx_timeout_ms = 50,
        .dir_switch_delay_us = 10,
    };
    if (!buses_[2].init(cfg2)) return false;

    // 腿 3 总线配置
    LX224_BusCfg cfg3 = {
        .huart = LEG4_huart,
        .txe_port = L4_TXEN_GPIO_Port,
        .txe_pin  = L4_TXEN_Pin,
        .rxe_port = L4_RXEN_GPIO_Port,
        .rxe_pin  = L4_RXEN_Pin,
        .tx_timeout_ms = 50,
        .rx_timeout_ms = 50,
        .dir_switch_delay_us = 10,
    };
    if (!buses_[3].init(cfg3)) return false;

    // 腿 4 总线配置
    LX224_BusCfg cfg4 = {
        .huart = LEG5_huart,
        .txe_port = L5_TXEN_GPIO_Port,
        .txe_pin  = L5_TXEN_Pin,
        .rxe_port = L5_RXEN_GPIO_Port,
        .rxe_pin  = L5_RXEN_Pin,
        .tx_timeout_ms = 50,
        .rx_timeout_ms = 50,
        .dir_switch_delay_us = 10,
    };
    if (!buses_[4].init(cfg4)) return false;

    // 腿 5 总线配置
    LX224_BusCfg cfg5 = {
        .huart = LEG6_huart,
        .txe_port = L6_TXEN_GPIO_Port,
        .txe_pin  = L6_TXEN_Pin,
        .rxe_port = L6_RXEN_GPIO_Port,
        .rxe_pin  = L6_RXEN_Pin,
        .tx_timeout_ms = 50,
        .rx_timeout_ms = 50,
        .dir_switch_delay_us = 10,
    };
    if (!buses_[5].init(cfg5)) return false;

    return true;                                              // 全部初始化成功
}

bool Servo_Manager::set_id_map(const uint8_t ids[18]) {       // 设置 ID 映射表
    memcpy(servo_ids_, ids, 18);                              // 拷贝 18 字节
    return true;                                              // 成功返回
}

uint8_t Servo_Manager::get_id(uint8_t leg_id, uint8_t joint_id) const { // 查表取 ID
    return servo_ids_[leg_id * JOINTS + joint_id];
}

static uint16_t deg_to_protocol(float angle_deg) {            // 角度转协议值
    float v = (angle_deg + 120.0f) / 240.0f * 1000.0f;        // 先除再乘，中间值 0~1000
    if (v < 0.0f)    v = 0.0f;                                // 下限 0
    if (v > 1000.0f) v = 1000.0f;                             // 上限 1000
    return (uint16_t)(v + 0.5f);                              // 四舍五入返回协议值
}

static float protocol_to_deg(uint16_t protocol_val) {         // 协议值转角度
    float v = (float)protocol_val / 1000.0f * 240.0f - 120.0f; // 先除再乘，中间值 0~240
    if (v < -120.0f) v = -120.0f;                             // 下限 -120
    if (v > 120.0f)  v = 120.0f;                              // 上限 120
    return v;                                                 // 返回浮点角度
}

bool Servo_Manager::move_single(uint8_t leg_id, uint8_t joint_id, float angle_deg, uint16_t time_ms) { // 单个舵机运动
    if (leg_id >= LEGS || joint_id >= JOINTS) return false;   // 越界检查
    uint8_t id = get_id(leg_id, joint_id);                    // 查表取 ID
    uint16_t protocol_val = deg_to_protocol(angle_deg);       // 角度转协议值
    return buses_[leg_id].move(id, protocol_val, time_ms);    // 发 move 指令
}

bool Servo_Manager::set_single_load(uint8_t leg_id, uint8_t joint_id, bool on) { // 设置单个舵机力矩
    if (leg_id >= LEGS || joint_id >= JOINTS) return false;   // 越界检查
    uint8_t id = get_id(leg_id, joint_id);                    // 查表取 ID
    return buses_[leg_id].set_load(id, on);                   // 设置力矩
}

bool Servo_Manager::read_single_pos(uint8_t leg_id, uint8_t joint_id, float& angle_deg) {// 读取单个舵机位置
    if (leg_id >= LEGS || joint_id >= JOINTS) return false;   // 越界检查
    uint8_t id = get_id(leg_id, joint_id);                    // 查表取 ID
    uint16_t protocol_val = 0;                                // 协议值临时变量
    if (!buses_[leg_id].read_pos(id, protocol_val)) return false; // 读协议值
    angle_deg = protocol_to_deg(protocol_val);                // 协议值转角度返回
    return true;
}

bool Servo_Manager::read_single_temp(uint8_t leg_id, uint8_t joint_id, int8_t& temp) { // 读取单个舵机温度
    if (leg_id >= LEGS || joint_id >= JOINTS) return false;   // 越界检查
    uint8_t id = get_id(leg_id, joint_id);                    // 查表取 ID
    return buses_[leg_id].read_temp(id, temp);                // 读取温度并返回
}

bool Servo_Manager::read_single_angle_limit(uint8_t leg_id, uint8_t joint_id, LX224_AngleLimit& limit) { // 读取单个舵机角度限制
    if (leg_id >= LEGS || joint_id >= JOINTS) return false;   // 越界检查
    limit.id = get_id(leg_id, joint_id);                      // 记录舵机 ID
    if (!buses_[leg_id].read_angle_limit(limit.id, limit.min_pos, limit.max_pos)) return false; // 读协议值
    limit.min_angle_deg = protocol_to_deg(limit.min_pos);     // 最小协议值转应用层角度
    limit.max_angle_deg = protocol_to_deg(limit.max_pos);     // 最大协议值转应用层角度
    return true;                                              // 成功返回
}

bool Servo_Manager::set_single_motor_speed(uint8_t leg_id, uint8_t joint_id, int16_t speed) {// 设置单个舵机电机速度
    if (leg_id >= LEGS || joint_id >= JOINTS) return false;   // 越界检查
    uint8_t id = get_id(leg_id, joint_id);                    // 查表取 ID
    return buses_[leg_id].set_motor_speed(id, speed);         // 设置电机速度 范围-1000~1000
}

bool Servo_Manager::set_single_led(uint8_t leg_id, uint8_t joint_id, bool on) {// 设置单个舵机 LED
    if (leg_id >= LEGS || joint_id >= JOINTS) return false;   // 越界检查
    uint8_t id = get_id(leg_id, joint_id);                    // 查表取 ID
    return buses_[leg_id].set_led(id, on);                    // 设置 LED
}

bool Servo_Manager::set_all_load(bool on) {                   // 设置所有舵机力矩
    bool ok = true;                                           // 成功标志
    for (uint8_t leg = 0; leg < LEGS; leg++) {                // 遍历 6 条腿
        for (uint8_t j = 0; j < JOINTS; j++) {                // 遍历 3 个关节
            if (!set_single_load(leg, j, on)) ok = false;     // 复用单个接口
        }
    }
    return ok;                                                // 返回结果
}

bool Servo_Manager::move_leg(uint8_t leg_id, const float angles_deg[3], uint16_t time_ms) {// 控制一条腿运动
    if (leg_id >= LEGS) return false;                         // 腿号越界检查
    bool ok = true;                                           // 成功标志
    for (uint8_t j = 0; j < JOINTS; j++) {                    // 遍历 3 个关节
        if (!move_single(leg_id, j, angles_deg[j], time_ms)) ok = false; // 复用单个接口
    }
    return ok;                                                // 返回结果
}

bool Servo_Manager::read_leg_pos(uint8_t leg_id, float angles_deg[3]) { // 读取一条腿的位置
    if (leg_id >= LEGS) return false;                         // 腿号越界检查
    bool ok = true;                                           // 成功标志
    for (uint8_t j = 0; j < JOINTS; j++) {                    // 遍历 3 个关节
        if (!read_single_pos(leg_id, j, angles_deg[j])) ok = false; // 复用单个接口
    }
    return ok;                                                // 返回结果
}

bool Servo_Manager::read_all_positions(LX224_ServoState states[18]) { // 读取所有舵机位置
    bool ok = true;                                           // 成功标志
    uint16_t idx = 0;                                         // 状态数组索引
    for (uint8_t leg = 0; leg < LEGS; leg++) {                // 遍历 6 条腿
        for (uint8_t j = 0; j < JOINTS; j++) {                // 遍历 3 个关节
            states[idx].id = get_id(leg, j);                  // 记录 ID
            uint16_t protocol_val = 0;                        // 协议值临时变量
            if (!buses_[leg].read_pos(states[idx].id, protocol_val)) ok = false; // 读协议值
            states[idx].current_pos = protocol_val;           // 保存协议值 0~1000
            states[idx].angle_deg   = protocol_to_deg(protocol_val); // 保存角度 -120~120
            idx++;                                            // 索引递增
        }
    }
    return ok;                                                // 返回结果
}

bool Servo_Manager::read_all_temperatures(LX224_ServoState states[18]) { // 读取所有舵机温度
    bool ok = true;                                           // 成功标志
    uint16_t idx = 0;                                         // 状态数组索引
    for (uint8_t leg = 0; leg < LEGS; leg++) {                // 遍历 6 条腿
        for (uint8_t j = 0; j < JOINTS; j++) {                // 遍历 3 个关节
            states[idx].id = get_id(leg, j);                  // 记录 ID
            if (!buses_[leg].read_temp(states[idx].id, states[idx].temp)) ok = false; // 读取温度
            idx++;                                            // 索引递增
        }
    }
    return ok;                                                // 返回结果
}

bool Servo_Manager::read_all_angle_limits(LX224_AngleLimit limits[18]) { // 读取所有舵机角度限制
    bool ok = true;                                           // 成功标志
    uint16_t idx = 0;                                         // 限制数组索引
    for (uint8_t leg = 0; leg < LEGS; leg++) {                // 遍历 6 条腿
        for (uint8_t j = 0; j < JOINTS; j++) {                // 遍历 3 个关节
            if (!read_single_angle_limit(leg, j, limits[idx])) ok = false; // 复用单个读取接口
            idx++;                                            // 索引递增
        }
    }
    return ok;                                                // 返回结果
}

LX224_Bus* Servo_Manager::get_bus(uint8_t leg_id) {           // 获取底层总线指针(未使用)
    if (leg_id >= LEGS) return nullptr;                       // 越界返回空
    return &buses_[leg_id];                                   // 返回对应总线地址
}
