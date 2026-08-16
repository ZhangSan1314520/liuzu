#pragma once                                                  // 防止重复包含头文件

#include "usart.h"                                            // HAL UART 头文件
#include "gpio.h"                                             // HAL GPIO 头文件
#include "FreeRTOS.h"                                         // FreeRTOS 核心头文件
#include "semphr.h"                                           // FreeRTOS 信号量头文件
#include "LX224_Types.hpp"                                    // 类型定义头文件
#include "LX224_Protocol.hpp"                                 // 协议常量头文件

class LX224_Bus {                                             // 单条半双工总线类
public:                                                       // 公共接口
    LX224_Bus()
        : cfg_{}, dir_(Dir::IDLE), tx_done_(false), rx_done_(false), rx_size_(0), // 构造函数初始化列表
          tx_sem_(nullptr), rx_sem_(nullptr) {}                                     // 信号量句柄初始为空

    bool init(const LX224_BusCfg& cfg);                     // 初始化总线

    // 常用写指令                                          // 常用写指令声明区
    bool move(uint8_t id, uint16_t angle, uint16_t time_ms); // 位置控制
    bool move_wait(uint8_t id, uint16_t angle, uint16_t time_ms); // 预置位置
    bool move_start(uint8_t id);                              // 启动预置运动
    bool move_stop(uint8_t id);                               // 立即停止
    bool set_id(uint8_t old_id, uint8_t new_id);              // 修改 ID
    bool set_angle_offset(uint8_t id, int8_t offset);        // 调整角度偏差
    bool save_angle_offset(uint8_t id);                       // 保存角度偏差
    bool set_angle_limit(uint8_t id, uint16_t min_angle, uint16_t max_angle); // 角度限制
    bool set_vin_limit(uint8_t id, uint16_t min_mv, uint16_t max_mv); // 电压限制
    bool set_temp_limit(uint8_t id, uint8_t temp);            // 温度上限
    bool set_motor_mode(uint8_t id, bool motor_mode, bool rpm_mode, int16_t speed); // 电机模式
    bool set_motor_speed(uint8_t id, int16_t speed);          // 电机速度默认占空比模式
    bool set_load(uint8_t id, bool on);                       // 力矩开关
    bool set_led(uint8_t id, bool on);                        // LED 开关
    bool set_led_error(uint8_t id, uint8_t mask);             // LED 故障掩码

    // 常用读指令                                          // 常用读指令声明区
    bool read_pos(uint8_t id, uint16_t& out);                 // 读位置
    bool read_angle_limit(uint8_t id, uint16_t& min_angle, uint16_t& max_angle); // 读角度限制
    bool read_vin(uint8_t id, uint16_t& out);                 // 读电压
    bool read_temp(uint8_t id, int8_t& out);                  // 读温度
    bool read_mode(uint8_t id, uint8_t& mode, int16_t& speed); // 读电机模式
    bool read_load(uint8_t id, uint8_t& out);                 // 读力矩状态
    bool read_led(uint8_t id, uint8_t& out);                  // 读 LED 状态
    bool read_led_error(uint8_t id, uint8_t& out);            // 读 LED 故障状态
    bool read_distance(uint8_t id, int32_t& out);             // 读转动距离

    // 批量读 n 个舵机的位置到状态结构体                      // 批量读接口
    bool read_pos_multi(const uint8_t ids[], uint8_t n, LX224_ServoState states[]);

    // 统一扩展接口：任意指令 写/读                         // 万能指令接口
    bool send_cmd(uint8_t id, uint8_t cmd,                      // 设备 ID 和指令码
                  const uint8_t* params, uint8_t param_len,     // 发送参数
                  uint8_t* rx_buf = nullptr, uint8_t rx_len = 0, // 接收参数
                  uint32_t timeout_ms = 0);                    // 超时时间

    // HAL 回调入口                                        // 中断回调入口
    void on_tx_complete();                                    // 发送完成中断
    void on_rx_event(uint16_t size);                          // 接收事件中断

    static void register_instance(UART_HandleTypeDef* huart, LX224_Bus* instance); // 注册实例
    static LX224_Bus* find_instance(UART_HandleTypeDef* huart); // 查找实例

private:                                                      // 私有成员
    enum class Dir : uint8_t { IDLE, TX, RX };                // 总线方向状态

    bool send_frame(uint8_t id, uint8_t cmd, const uint8_t* params, uint8_t param_len); // 组帧发送
    bool transceive(uint8_t id, uint8_t cmd,                  // 一次完整收发
                    const uint8_t* tx_params, uint8_t tx_len,   // 发送参数
                    uint8_t* rx_buf, uint8_t rx_len,            // 接收参数
                    uint32_t timeout_ms = 0);                   // 接收超时
    bool wait_tx_done(uint32_t timeout_ms);                     // 等待发送完成
    bool wait_rx_done(uint32_t timeout_ms);                     // 等待接收完成
    bool parse_response(const uint8_t* frame, uint16_t size,    // 解析回包
                        uint8_t id, uint8_t cmd,                // 期望 ID 和指令
                        uint8_t* out, uint8_t out_len);         // 输出参数

    void set_dir(Dir d);                                      // 设置总线方向
    void delay_us(uint32_t us);                               // 延时 us

    static void tx_cplt_trampoline(UART_HandleTypeDef* huart);  // 发送完成跳板
    static void rx_event_trampoline(UART_HandleTypeDef* huart, uint16_t size); // 接收事件跳板

    LX224_BusCfg      cfg_;                                   // 总线配置
    Dir               dir_;                                   // 当前方向
    uint8_t           tx_buf_[16];                            // 发送缓冲区
    uint8_t           rx_buf_[16];                            // 接收缓冲区
    volatile bool     tx_done_;                               // 发送完成标志
    volatile bool     rx_done_;                               // 接收完成标志
    volatile uint16_t rx_size_;                               // 接收字节数
    SemaphoreHandle_t tx_sem_;                                // 发送信号量句柄
    SemaphoreHandle_t rx_sem_;                                // 接收信号量句柄
    StaticSemaphore_t tx_sem_buf_;                            // 发送信号量静态存储
    StaticSemaphore_t rx_sem_buf_;                            // 接收信号量静态存储

    static constexpr uint8_t MAX_INSTANCES = 8;               // 最大实例数
    static UART_HandleTypeDef* s_huarts_[MAX_INSTANCES];       // UART 句柄表
    static LX224_Bus*          s_buses_[MAX_INSTANCES];        // 实例指针表
    static uint8_t             s_count_;                       // 已注册实例数
};
