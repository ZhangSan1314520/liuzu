// #include "MotorController.hpp"
#include "MC_Serial.hpp"
Serial sr_console;

static void handle_console_msg(DataPack_t *pack, Serial *serial, void *args);

void MC_Serial::init(void)
{

    /* 控制台打印串口初始化 */
    sr_console.init_with_default("console", CLI_huart);
    sr_console.register_rx_msg_handler(handle_console_msg, NULL);
 
}

extern "C" int printf_(const char *format, ...) // 替代标准printf，将格式化输出重定向到控制台串口
{
    // extern Serial sr_console;
    uint8_t *print_buf = (uint8_t *)pvPortMalloc(SERIAL_PRINT_SIZE);

    if (print_buf == NULL)
        return -1;

    va_list args;
    va_start(args, format);
    int len = vsnprintf((char *)print_buf, SERIAL_PRINT_SIZE, format, args);
    va_end(args);

    bool status;
    for (uint8_t i = 0; i < 100; i++)
    {
        status = sr_console.send_data(print_buf, len);
        if (status)
            break;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (!status)
        len = -1;

    vPortFree(print_buf);

    return len;
}

extern "C" int println(const char *format, ...) // 替代标准printf，将格式化输出重定向到控制台串口
{
    // extern Serial sr_console;
    uint8_t *print_buf = (uint8_t *)pvPortMalloc(SERIAL_PRINT_SIZE);

    if (print_buf == NULL)
        return -1;

    va_list args;
    va_start(args, format);
    int len = vsnprintf((char *)print_buf, SERIAL_PRINT_SIZE, format, args);
    va_end(args);

    bool status;
    for (uint8_t i = 0; i < 100; i++)
    {
        status = sr_console.send_data(print_buf, len);
        if (status)
            break;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    status &= sr_console.send_data((uint8_t *)"\r\n", 2);
    len += 2;
    if (!status)
        len = -1;

    vPortFree(print_buf);

    return len;
}

static void handle_console_msg(DataPack_t *pack, Serial *serial, void *args) // 用于实现交互式命令行界面 打印等操作
{
    CLI_Module *mcli = CLI_Module::get_cli_module(&sr_console);

    if (mcli == NULL)
        return;

    mcli->receive_data(pack->pData, pack->size);
}