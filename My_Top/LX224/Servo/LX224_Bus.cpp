#include "LX224_Bus.hpp"                                      // 类声明头文件
#include "HAL_System.hpp"                                     // 系统时间接口
#include "string.h"                                           // memcpy 头文件
#include "task.h"                                             // vTaskDelay 头文件

// 静态成员定义                                           // 静态成员初始化区
UART_HandleTypeDef* LX224_Bus::s_huarts_[LX224_Bus::MAX_INSTANCES] = {nullptr}; // UART 句柄表
LX224_Bus*          LX224_Bus::s_buses_[LX224_Bus::MAX_INSTANCES] = {nullptr}; // 实例指针表
uint8_t             LX224_Bus::s_count_ = 0;                 // 已注册实例数清 0

void LX224_Bus::register_instance(UART_HandleTypeDef* huart, LX224_Bus* instance) { // 注册回调映射
    if (s_count_ < MAX_INSTANCES) {                          // 未超最大实例数
        s_huarts_[s_count_] = huart;                         // 记录 UART 句柄
        s_buses_[s_count_] = instance;                       // 记录类实例指针
        s_count_++;                                          // 计数加 1
    }
}

LX224_Bus* LX224_Bus::find_instance(UART_HandleTypeDef* huart) { // 按 UART 查找实例
    for (uint8_t i = 0; i < s_count_; i++) {                 // 遍历注册表
        if (s_huarts_[i] == huart) return s_buses_[i];       // 匹配则返回实例
    }
    return nullptr;                                           // 未找到返回空
}

void LX224_Bus::tx_cplt_trampoline(UART_HandleTypeDef* huart) { // 发送完成回调
    //auto关键字自动判断类型
    LX224_Bus* bus = find_instance(huart);                         // 查找对应实例
    if (bus) bus->on_tx_complete();                          // 转发到成员函数
}

void LX224_Bus::rx_event_trampoline(UART_HandleTypeDef* huart, uint16_t size) { // 接收事件跳板
    LX224_Bus* bus = find_instance(huart);                         // 查找对应实例
    if (bus) bus->on_rx_event(size);                          // 转发到成员函数
}

bool LX224_Bus::init(const LX224_BusCfg& cfg) {                // 总线初始化
    cfg_ = cfg;                                               // 保存配置
    if (cfg_.huart == nullptr) return false;                  // 句柄无效返回失败
    if (cfg_.tx_timeout_ms == 0) cfg_.tx_timeout_ms = 50;   // 发送超时默认 50ms
    if (cfg_.rx_timeout_ms == 0) cfg_.rx_timeout_ms = 50;     // 接收超时默认 50ms

    tx_sem_ = xSemaphoreCreateBinaryStatic(&tx_sem_buf_);    // 创建发送二值信号量
    rx_sem_ = xSemaphoreCreateBinaryStatic(&rx_sem_buf_);    // 创建接收二值信号量
    xSemaphoreTake(tx_sem_, 0);// 等1 给0 初始清空发送信号量
    xSemaphoreTake(rx_sem_, 0);// 等1 给0 初始清空接收信号量

    set_dir(Dir::IDLE);                                       // 初始方向空闲

    // 启动函数	完成时调用的回调	                      触发条件
    // HAL_UART_Receive_IT()	        RxCpltCallback	收满指定字节数
    // HAL_UARTEx_ReceiveToIdle_IT()	RxEventCallback	检测到空闲或缓冲区收满
    // HAL_UART_Transmit_IT()	        TxCpltCallback	全部数据发送完成
    // HAL_UART_Receive_DMA()	        RxCpltCallback	收满指定字节数
    // HAL_UARTEx_ReceiveToIdle_DMA()	RxEventCallback	检测到空闲或缓冲区收满
    register_instance(cfg_.huart, this);                       // 注册 UART 到实例映射
    cfg_.huart->TxCpltCallback = tx_cplt_trampoline;            // 绑定发送完成回调
    cfg_.huart->RxEventCallback = rx_event_trampoline;          // 绑定接收事件回调
    return true;                                              // 初始化成功
}


void LX224_Bus::set_dir(Dir d) {                               // 设置总线方向
    if (d == Dir::TX) {                                        // 发送方向
        HAL_GPIO_WritePin(cfg_.rxe_port, cfg_.rxe_pin, GPIO_PIN_RESET); // 关闭 RX 使能
        delay_us(cfg_.dir_switch_delay_us);                   // 方向切换延时
        HAL_GPIO_WritePin(cfg_.txe_port, cfg_.txe_pin, GPIO_PIN_SET);   // 打开 TX 使能
    } else if (d == Dir::RX) {                                // 接收方向
        HAL_GPIO_WritePin(cfg_.txe_port, cfg_.txe_pin, GPIO_PIN_RESET); // 关闭 TX 使能
        delay_us(cfg_.dir_switch_delay_us);                   // 方向切换延时
        HAL_GPIO_WritePin(cfg_.rxe_port, cfg_.rxe_pin, GPIO_PIN_SET);   // 打开 RX 使能
    } else {                                                  // 空闲方向
        HAL_GPIO_WritePin(cfg_.txe_port, cfg_.txe_pin, GPIO_PIN_RESET); // 关闭 TX 使能
        HAL_GPIO_WritePin(cfg_.rxe_port, cfg_.rxe_pin, GPIO_PIN_RESET); // 关闭 RX 使能
    }
    dir_ = d;                                                 // 保存当前方向
}

void LX224_Bus::delay_us(uint32_t us) {                       // 微秒延时
    if (us == 0) return;                                      // 0 不延时
    if (us >= 1000) {                                         // 大于等于 1ms 用任务延时
        vTaskDelay(pdMS_TO_TICKS((us + 999) / 1000));       // 向上取整转 ms
    } else {                                                  // 小于 1ms 忙等
        uint64_t start = HAL_System::get_tick_us();            // 记录起始时间
        while ((HAL_System::get_tick_us() - start) < us) {}  // 忙等 us
    }
}

/*帧头 | ID号 | 数据长度 | 指令 | 参数1| 参数n  | 校验和
-----|------|----------|------|------|------
0x55 0x55 | ID | Length | Cmd | Prm1 ... PrmN | Checksum
*/                                                            // 帧格式注释
bool LX224_Bus::send_frame(uint8_t id, uint8_t cmd, const uint8_t* params, uint8_t param_len) { // 组帧并发送
    if (param_len > 8) return false;                          // 参数太长返回失败
    uint8_t len = param_len + 3;                              // len = Checksum+(ID+Cmd+Params)
    tx_buf_[0] = 0x55;                                        // 帧头字节 1
    tx_buf_[1] = 0x55;                                        // 帧头字节 2
    tx_buf_[2] = id;                                          // 设备 ID
    tx_buf_[3] = len;                                         // 数据长度
    tx_buf_[4] = cmd;                                         // 指令码
    if (param_len > 0) memcpy(&tx_buf_[5], params, param_len); // 拷贝参数
    tx_buf_[5 + param_len] = lx224::checksum(&tx_buf_[2], len); // 填充校验和
    uint16_t frame_len = len + 3;                             // 总帧长 = len + (55 55 Checksum)

    tx_done_ = false;                                         // 清除发送完成标志
    xSemaphoreTake(tx_sem_, 0);// 等1 给0 清空发送信号量
    set_dir(Dir::TX);                                         // 切到发送方向
    HAL_StatusTypeDef st = HAL_UART_Transmit_IT(cfg_.huart, tx_buf_, frame_len); // UART 中断发送
    return st == HAL_OK;                                      // 返回启动是否成功
}

bool LX224_Bus::wait_tx_done(uint32_t timeout_ms) {            // 等待发送完成
    return xSemaphoreTake(tx_sem_, pdMS_TO_TICKS(timeout_ms)) == pdTRUE; // 等1 给0 等待信号量被释放
}

bool LX224_Bus::wait_rx_done(uint32_t timeout_ms) {            // 等待接收完成
    return xSemaphoreTake(rx_sem_, pdMS_TO_TICKS(timeout_ms)) == pdTRUE; // 等1 给0 等待信号量被释放
}

void LX224_Bus::on_tx_complete() {                            // 发送完成中断回调
    tx_done_ = true;                                          // 置发送完成标志
    BaseType_t woken = pdFALSE;                               // 唤醒标志
    xSemaphoreGiveFromISR(tx_sem_, &woken);//将0变1 中断中释放发送信号量
    portYIELD_FROM_ISR(woken);                                // 请求上下文切换
}

void LX224_Bus::on_rx_event(uint16_t size) {                  // 接收事件中断回调
    rx_size_ = size;                                          // 保存接收字节数
    rx_done_ = true;                                          // 置接收完成标志
    BaseType_t woken = pdFALSE;                               // 唤醒标志
    xSemaphoreGiveFromISR(rx_sem_, &woken);// 将0变1 中断中释放接收信号量
    portYIELD_FROM_ISR(woken);                                // 请求上下文切换
}


/*parse_response 函数说明：
* frame 中断实际收到的原数据 
* size 中断实际收到的字节数 
* id cmd 发送时候的 ID 和指令码 
* out 解析输出参数缓冲区
* out_len 解析输出参数长度
*/
bool LX224_Bus::parse_response(const uint8_t* frame, uint16_t size, // 解析回包
                               uint8_t id, uint8_t cmd,             // 期望 ID 和指令
                               uint8_t* out, uint8_t out_len) {    // 输出参数
    if (size < 6) return false;                               // 最小帧长度检查
    if (frame[0] != 0x55 || frame[1] != 0x55) return false;     // 帧头校验
    if (frame[2] != id) return false;                         // ID 校验
    uint8_t len = frame[3];                                    // 读取长度字段
    if (len < 3 || len > 7) return false;                     // 长度范围检查
    uint16_t frame_len = len + 3;                              // 计算总帧长
    if (size < frame_len) return false;                        // 接收不完整
    if (frame[4] != cmd) return false;                         // 指令码校验
    if (lx224::checksum(&frame[2], len) != frame[frame_len - 1]) return false; // 校验和校验
    uint8_t param_len = len - 3;                               // 计算输出参数长度
    if (out_len > 0) {                                         // 需要输出参数
        if (param_len < out_len) return false;                 // 参数不够 没必要 ????
        memcpy(out, &frame[5], out_len);                       // 复制输出参数
    }
    return true;                                              // 解析成功
}

bool LX224_Bus::transceive(uint8_t id, uint8_t cmd,           // 一次完整收发
                           const uint8_t* tx_params, uint8_t tx_len, // 发送参数
                           uint8_t* rx_buf, uint8_t rx_len,         // 接收参数
                           uint32_t timeout_ms) {                    // 接收超时
    if (timeout_ms == 0) timeout_ms = cfg_.rx_timeout_ms;    // 未指定则用默认超时

    // 发送帧
    if (!send_frame(id, cmd, tx_params, tx_len)) return false; // 组帧失败返回
    if (!wait_tx_done(cfg_.tx_timeout_ms)) {                   // 等待发送完成
        HAL_UART_AbortTransmit(cfg_.huart);                    // 发送超时中止中断传输
        set_dir(Dir::IDLE);                                    // 切回空闲
        return false;                                         // 返回失败
    }

    // 写指令无需回应
    if (rx_len == 0) {                                         // 不需要接收
        set_dir(Dir::IDLE);                                    // 切回空闲
        return true;                                          // 写成功
    }

    // 切接收并启动 UART 空闲中断
    rx_done_ = false;                                          // 清接收完成标志
    rx_size_ = 0;                                              // 清接收字节数
    xSemaphoreTake(rx_sem_, 0); // 等1 给0 清空接收信号量
    set_dir(Dir::RX);                                          // 切到接收方向
    if (HAL_UARTEx_ReceiveToIdle_IT(cfg_.huart, rx_buf_, sizeof(rx_buf_)) != HAL_OK) { // 启动接收
        set_dir(Dir::IDLE);                                    // 启动失败切回空闲
        return false;                                         // 返回失败
    }
    if (!wait_rx_done(timeout_ms)) {                           // 等待回包
        HAL_UART_AbortReceive(cfg_.huart);                     // 接收超时中止中断传输
        set_dir(Dir::IDLE);                                    // 切回空闲
        return false;                                         // 返回失败
    }
    /*parse_response 函数说明：
    * rx_buf_ 中断实际收到的原数据 
    * rx_size_ 中断实际收到的字节数 
    * id cmd 发送时候的 ID 和指令码 
    * rx_buf 解析输出参数缓冲区
    * rx_len 解析输出参数长度
    */
    bool ok = parse_response(rx_buf_, rx_size_, id, cmd, rx_buf, rx_len); // 解析回包
    set_dir(Dir::IDLE);                                        // 切回空闲
    return ok;                                                // 返回解析结果
}

bool LX224_Bus::send_cmd(uint8_t id, uint8_t cmd,              // 万能指令接口
                         const uint8_t* params, uint8_t param_len, // 发送参数
                         uint8_t* rx_buf, uint8_t rx_len,         // 接收参数
                         uint32_t timeout_ms) {                    // 超时
    return transceive(id, cmd, params, param_len, rx_buf, rx_len, timeout_ms); // 发送并接收
}

// 常用写指令实现 ------------------------------------------------- // 写指令实现区
bool LX224_Bus::move(uint8_t id, uint16_t angle, uint16_t time_ms) { // 位置控制
    uint8_t p[4];                                             // 参数数组
    p[0] = angle & 0xFF; p[1] = (angle >> 8) & 0xFF;         // 角度小端(先发低8位，再发高8位)
    p[2] = time_ms & 0xFF; p[3] = (time_ms >> 8) & 0xFF;     // 时间小端(先发低8位，再发高8位)
    return transceive(id, lx224::MOVE_TIME_WRITE, p, 4, nullptr, 0); // 发送位置写指令
}

bool LX224_Bus::move_wait(uint8_t id, uint16_t angle, uint16_t time_ms) { // 预置位置
    uint8_t p[4];                                             // 参数数组
    p[0] = angle & 0xFF; p[1] = (angle >> 8) & 0xFF;         // 角度小端(先发低8位，再发高8位)
    p[2] = time_ms & 0xFF; p[3] = (time_ms >> 8) & 0xFF;     // 时间小端(先发低8位，再发高8位)
    return transceive(id, lx224::MOVE_TIME_WAIT_WRITE, p, 4, nullptr, 0); // 发送预置写指令
}

bool LX224_Bus::move_start(uint8_t id) {                       // 启动预置运动
    return transceive(id, lx224::MOVE_START, nullptr, 0, nullptr, 0); // 发送启动指令
}

bool LX224_Bus::move_stop(uint8_t id) {                        // 立即停止
    return transceive(id, lx224::MOVE_STOP, nullptr, 0, nullptr, 0); // 发送停止指令
}

bool LX224_Bus::set_id(uint8_t old_id, uint8_t new_id) {      // 修改 ID
    return transceive(old_id, lx224::ID_WRITE, &new_id, 1, nullptr, 0); // 发送写 ID 指令
}

bool LX224_Bus::set_angle_offset(uint8_t id, int8_t offset) { // 调整角度偏差
    uint8_t u = static_cast<uint8_t>(offset);                 // 有符号转无符号
    return transceive(id, lx224::ANGLE_OFFSET_ADJUST, &u, 1, nullptr, 0); // 发送调整指令
}

bool LX224_Bus::save_angle_offset(uint8_t id) {                // 保存角度偏差
    return transceive(id, lx224::ANGLE_OFFSET_WRITE, nullptr, 0, nullptr, 0); // 发送保存指令
}

bool LX224_Bus::set_angle_limit(uint8_t id, uint16_t min_angle, uint16_t max_angle) { // 角度限制
    uint8_t p[4];                                             // 参数数组
    p[0] = min_angle & 0xFF; p[1] = (min_angle >> 8) & 0xFF; // 最小角度小端
    p[2] = max_angle & 0xFF; p[3] = (max_angle >> 8) & 0xFF; // 最大角度小端
    return transceive(id, lx224::ANGLE_LIMIT_WRITE, p, 4, nullptr, 0); // 发送角度限制写
}

bool LX224_Bus::set_vin_limit(uint8_t id, uint16_t min_mv, uint16_t max_mv) { // 电压限制
    uint8_t p[4];                                             // 参数数组
    p[0] = min_mv & 0xFF; p[1] = (min_mv >> 8) & 0xFF;       // 最小电压小端
    p[2] = max_mv & 0xFF; p[3] = (max_mv >> 8) & 0xFF;       // 最大电压小端
    return transceive(id, lx224::VIN_LIMIT_WRITE, p, 4, nullptr, 0); // 发送电压限制写
}

bool LX224_Bus::set_temp_limit(uint8_t id, uint8_t temp) {     // 温度上限
    return transceive(id, lx224::TEMP_MAX_LIMIT_WRITE, &temp, 1, nullptr, 0); // 发送温度上限写
}

bool LX224_Bus::set_motor_mode(uint8_t id, bool motor_mode, bool rpm_mode, int16_t speed) { // 电机模式
    uint8_t p[4];                                             // 参数数组
    p[0] = motor_mode ? 1 : 0;                               // 0=位置 1=电机
    p[1] = rpm_mode ? 1 : 0;                                  // 0=占空比 1=转速
    uint16_t s = static_cast<uint16_t>(speed);                // 速度转无符号小端
    p[2] = s & 0xFF; p[3] = (s >> 8) & 0xFF;                  // 速度小端
    return transceive(id, lx224::MOTOR_MODE_WRITE, p, 4, nullptr, 0); // 发送电机模式写
}

bool LX224_Bus::set_motor_speed(uint8_t id, int16_t speed) {   // 电机速度默认占空比模式
    return set_motor_mode(id, true, false, speed);             // 调用电机模式设置
}

bool LX224_Bus::set_load(uint8_t id, bool on) {                // 力矩开关
    uint8_t p = on ? 1 : 0;                                   // 1=加载 0=卸载
    return transceive(id, lx224::LOAD_UNLOAD_WRITE, &p, 1, nullptr, 0); // 发送力矩写
}

bool LX224_Bus::set_led(uint8_t id, bool on) {                  // LED 控制
    uint8_t p = on ? 0 : 1;                                   // 0=亮 1=灭
    return transceive(id, lx224::LED_CTRL_WRITE, &p, 1, nullptr, 0); // 发送 LED 写
}

bool LX224_Bus::set_led_error(uint8_t id, uint8_t mask) {      // LED 故障掩码
    return transceive(id, lx224::LED_ERROR_WRITE, &mask, 1, nullptr, 0); // 发送 LED 故障写
}

// 常用读指令实现 ------------------------------------------------- // 读指令实现区
bool LX224_Bus::read_pos(uint8_t id, uint16_t& out) {          // 读位置
    uint8_t p[2];                                             // 接收缓冲区
    if (!transceive(id, lx224::POS_READ, nullptr, 0, p, 2)) return false; // 发送读位置指令
    out = p[0] | (p[1] << 8);                                 // 小端拼 16 位
    return true;                                              // 成功
}

bool LX224_Bus::read_angle_limit(uint8_t id, uint16_t& min_angle, uint16_t& max_angle) { // 读角度限制
    uint8_t p[4];                                             // 接收缓冲区
    if (!transceive(id, lx224::ANGLE_LIMIT_READ, nullptr, 0, p, 4)) return false; // 发送读角度限制指令
    min_angle = p[0] | (p[1] << 8);                           // 小端拼最小角度协议值
    max_angle = p[2] | (p[3] << 8);                           // 小端拼最大角度协议值
    return true;                                              // 成功
}

bool LX224_Bus::read_vin(uint8_t id, uint16_t& out) {          // 读电压
    uint8_t p[2];                                             // 接收缓冲区
    if (!transceive(id, lx224::VIN_READ, nullptr, 0, p, 2)) return false; // 发送读电压指令
    out = p[0] | (p[1] << 8);                                 // 小端拼 16 位 mV
    return true;                                              // 成功
}

bool LX224_Bus::read_temp(uint8_t id, int8_t& out) {           // 读温度
    uint8_t p[1];                                             // 接收缓冲区
    if (!transceive(id, lx224::TEMP_READ, nullptr, 0, p, 1)) return false; // 发送读温度指令
    out = static_cast<int8_t>(p[0]);                          // 转有符号温度
    return true;                                              // 成功
}

bool LX224_Bus::read_mode(uint8_t id, uint8_t& mode, int16_t& speed) { // 读电机模式
    uint8_t p[4];                                             // 接收缓冲区
    if (!transceive(id, lx224::MOTOR_MODE_READ, nullptr, 0, p, 4)) return false; // 发送读模式指令
    mode = p[0];                                              // 模式字节
    speed = static_cast<int16_t>(p[2] | (p[3] << 8));        // 小端拼 16 位速度
    return true;                                              // 成功
}

bool LX224_Bus::read_load(uint8_t id, uint8_t& out) {          // 读力矩状态
    return transceive(id, lx224::LOAD_UNLOAD_READ, nullptr, 0, &out, 1); // 发送读力矩
}

bool LX224_Bus::read_led(uint8_t id, uint8_t& out) {           // 读 LED 状态
    return transceive(id, lx224::LED_CTRL_READ, nullptr, 0, &out, 1); // 发送读 LED
}

bool LX224_Bus::read_led_error(uint8_t id, uint8_t& out) {     // 读 LED 故障状态
    return transceive(id, lx224::LED_ERROR_READ, nullptr, 0, &out, 1); // 发送读 LED 故障
}

bool LX224_Bus::read_distance(uint8_t id, int32_t& out) {     // 读转动距离
    uint8_t p[4];                                             // 接收缓冲区
    if (!transceive(id, lx224::DIS_READ, nullptr, 0, p, 4)) return false; // 发送读距离指令
    out = static_cast<int32_t>(p[0] | (p[1] << 8) | (p[2] << 16) | (p[3] << 24)); // 小端拼 32 位
    return true;                                              // 成功
}

bool LX224_Bus::read_pos_multi(const uint8_t ids[], uint8_t n, LX224_ServoState states[]) { // 批量读位置
    bool ok = true;                                           // 全部成功标志
    for (uint8_t i = 0; i < n; i++) {                         // 遍历 ID 列表
        states[i].id = ids[i];                                // 保存 ID 到状态结构
        if (!read_pos(ids[i], states[i].current_pos)) ok = false; // 顺序读位置
    }
    return ok;                                              // 返回整体结果
}
