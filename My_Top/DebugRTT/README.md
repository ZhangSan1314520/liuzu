1.不进入 VS Code 调试模式，单独看 RTT 打印

在 WSL 终端一执行：


cd /home/zhangsan_linux/My_Project/liuzu

openocd -f My_Top/DebugRTT/openocd_rtt.cfg \
  -c "init" \
  -c 'rtt setup 0x20000000 0x20000 "SEGGER RTT"' \
  -c "rtt polling_interval 20" \
  -c "rtt start" \
  -c "rtt server start 19021 0"



成功时 OpenOCD 会持续运行，并显示监听 19021 端口。保持它运行，在 另一个 WSL 终端执行：


nc -v 127.0.0.1 19021