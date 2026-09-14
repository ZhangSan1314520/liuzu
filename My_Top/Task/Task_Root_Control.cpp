#include "FreeRTOS.h"
#include "task.h"
#include "hexapod_controller.hpp"
#include "../DebugRTT/rtt_log.hpp"

extern volatile int g_servo_init_state; // 由系统初始化任务设置

// 单次架空测试：站立 -> 前进 5 秒 -> 平滑停止。
// 测试期间不要启动 Task_Test，避免同时操作舵机总线。
void Task_Root_Control(void *argument)
{

    while (g_servo_init_state == 0) {
        vTaskDelay(pdMS_TO_TICKS(10)); // 等待舵机管理器初始化
    }
    if (g_servo_init_state != 1) {
        rtt_printf("舵机初始化失败，取消测试\r\n");
        vTaskDelete(NULL);
        return;
    }

    if (!hexapod::g_hexapod_controller.init()) { //计算默认站立机构角
        rtt_printf("六足配置无效，取消测试\r\n");
        vTaskDelete(NULL);
        return;
    }

    rtt_printf("开始站立，请保持机器人架空\r\n");
    if (hexapod::g_hexapod_controller.stand(2000) != hexapod::ControlStatus::Ok) {
        rtt_printf("站立指令失败，取消测试\r\n");
        vTaskDelete(NULL);
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(2100)); // 指令发送完成后，再等待舵机运动到位

    // 参数依次为横移、前进、转向，范围 -1 到 1。
    if (!hexapod::g_hexapod_controller.setCommand({0.0f, 0.10f, 0.0f})) {
        rtt_printf("运动命令无效，取消测试\r\n");
        vTaskDelete(NULL);
        return;
    }

    rtt_printf("开始前进,5 秒后停止\r\n");
    TickType_t start_tick = xTaskGetTickCount();//记录开始时间
    TickType_t last_tick = start_tick;
    bool stopping = false;
    uint16_t dt_ms = 20;
    while (true) 
    {
        TickType_t now = xTaskGetTickCount();
        last_tick = now;

        if (!stopping && now - start_tick >= pdMS_TO_TICKS(5000)) {
            hexapod::g_hexapod_controller.stop();
            stopping = true;
            rtt_printf("正在平滑停止\r\n");
        }

        if (hexapod::g_hexapod_controller.update(dt_ms) != hexapod::ControlStatus::Ok) {
            hexapod::g_hexapod_controller.stop();
            rtt_printf("步态更新失败，退出测试，保留最后指令\r\n");
            break;
        }

        // stop 只是提出停止请求，必须继续 update，直到减速完成。
        if (stopping && !hexapod::g_hexapod_controller.moving()) {
            rtt_printf("测试完成，保持最后姿态\r\n");
            break;
        }
        vTaskDelayUntil(&start_tick,pdMS_TO_TICKS(dt_ms));
    }

    vTaskDelete(NULL); // 只测试一次，重启后重新执行
}
