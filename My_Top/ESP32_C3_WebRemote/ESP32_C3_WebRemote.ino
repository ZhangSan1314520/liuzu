#include <WiFi.h>
#include <WebServer.h>
#include <esp_system.h>

#include <cstdlib>
#include <cstring>

// 该固件单独烧录到 ESP32-C3，不参与 STM32 工程编译。
namespace {

// 与STM32端 remote_protocol.hpp 保持一致的线传协议常量。
constexpr uint8_t kProtocolVersion = 1U;
constexpr uint8_t kFrameStart1 = 0xA5U;
constexpr uint8_t kFrameStart2 = 0x5AU;
constexpr uint8_t kTypeControl = 0x01U;
constexpr uint8_t kTypeAction = 0x02U;
constexpr uint8_t kActionArm = 1U;
constexpr uint8_t kActionDisarm = 2U;
constexpr uint8_t kActionStop = 3U;
constexpr uint8_t kActionStandRecover = 4U;
constexpr uint8_t kDeadmanFlag = 0x01U;
constexpr uint16_t kMaxPayloadBytes = 64U;
constexpr uint32_t kUartBaud = 115200U;
constexpr uint32_t kControlPeriodMs = 50U;                    // 20 Hz 发送到 STM32
constexpr uint32_t kWebTimeoutMs = 250U;                      // 网页失联后先在 ESP32 侧停机

// 常见 ESP32-C3 SuperMini 可使用 GPIO4/5；若你的开发板占用了这两个脚，只改这里。
constexpr int kRobotUartRxPin = 4;                            // ESP RX，接 STM32 PE8(TX)
constexpr int kRobotUartTxPin = 5;                            // ESP TX，接 STM32 PE7(RX)

const char* kAccessPointName = "Hexapod-Control";
const char* kAccessPointPassword = "hexapod123";              // 至少 8 位，正式使用前请修改

HardwareSerial robot_serial(1);                              // 与STM32通信的UART1
WebServer web_server(80);                                    // 手机网页HTTP服务

// ESP32周期发送给STM32的最新控制状态。
struct ControlState {
    int16_t vx = 0;                                          // X方向，-1000～1000
    int16_t vy = 0;                                          // Y方向，-1000～1000
    int16_t yaw = 0;                                         // 原地转向，-1000～1000
    bool enabled = false;                                    // deadman是否开启
};

ControlState control;                                        // 网页与UART共用的命令快照
uint16_t next_sequence = 1U;                                 // 每发送一帧递增
uint32_t last_web_control_ms = 0U;                           // 最近网页控制时间
uint32_t last_uart_control_ms = 0U;                          // 最近UART发送时间
bool web_control_seen = false;                               // 是否建立过网页控制
bool web_server_started = false;                             // 热点和HTTP是否启动成功
uint32_t active_client_id = 0U;                               // 当前取得控制权的网页会话

// 网页资源直接存放在程序Flash中，不占用文件系统。
const char kControlPage[] PROGMEM = R"HTML(
<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
  <title>六足机器人遥控</title>
  <style>
    :root { color-scheme: dark; font-family: system-ui, sans-serif; }
    body { margin: 0; background: #111827; color: #f9fafb; touch-action: none; }
    main { max-width: 760px; margin: auto; padding: 18px; }
    h1 { font-size: 24px; margin: 4px 0 14px; }
    .hint { color: #9ca3af; line-height: 1.5; margin-bottom: 16px; }
    .panel { background: #1f2937; border-radius: 16px; padding: 16px; margin-bottom: 14px; }
    .controls { display: grid; grid-template-columns: 1fr 1fr; gap: 20px; align-items: center; }
    #pad { width: 220px; height: 220px; max-width: 72vw; max-height: 72vw;
           margin: auto; position: relative; border-radius: 50%; background: #374151;
           border: 2px solid #4b5563; }
    #knob { width: 72px; height: 72px; position: absolute; left: 50%; top: 50%;
            margin: -36px; border-radius: 50%; background: #38bdf8;
            box-shadow: 0 4px 18px #0008; pointer-events: none; }
    input[type=range] { width: 100%; accent-color: #38bdf8; }
    .buttons { display: grid; grid-template-columns: repeat(3, 1fr); gap: 10px; }
    button { border: 0; border-radius: 12px; padding: 14px 8px; font-size: 16px;
             color: white; background: #2563eb; }
    button.stop { background: #dc2626; }
    button.stand { background: #059669; }
    #state { min-height: 24px; color: #93c5fd; margin-top: 12px; }
    .values { font-family: ui-monospace, monospace; color: #d1d5db; }
    @media (max-width: 620px) { .controls { grid-template-columns: 1fr; } }
  </style>
</head>
<body>
<main>
  <h1>六足机器人网页遥控</h1>
  <div class="hint">先架空机器人，点击“站立复位”，确认方向正确后再点击“解锁”。页面只显示请求是否送到 ESP32，当前没有 STM32 状态回传。</div>

  <section class="panel controls">
    <div>
      <div id="pad"><div id="knob"></div></div>
    </div>
    <div>
      <label for="yaw">原地转向</label>
      <input id="yaw" type="range" min="-1000" max="1000" value="0">
      <p class="values">VX: <span id="vxv">0</span>　VY: <span id="vyv">0</span>　YAW: <span id="yawv">0</span></p>
    </div>
  </section>

  <section class="panel">
    <div class="buttons">
      <button class="stand" onclick="sendAction('stand')">站立复位</button>
      <button onclick="sendAction('arm')">解锁</button>
      <button class="stop" onclick="stopNow()">停止</button>
    </div>
    <div id="state">未解锁</div>
  </section>
</main>

<script>
  const pad = document.getElementById("pad");
  const knob = document.getElementById("knob");
  const yaw = document.getElementById("yaw");
  const stateText = document.getElementById("state");
  let vx = 0, vy = 0, yawValue = 0;
  let enabled = false;
  let requestBusy = false;

  // 每个页面生成独立编号，避免多个标签页同时控制。
  function makeClientId() {
    if (globalThis.crypto && crypto.getRandomValues) {
      const value = new Uint32Array(1);
      crypto.getRandomValues(value);
      return value[0] || 1;
    }
    return ((Date.now() ^ Math.floor(Math.random() * 0xffffffff)) >>> 0) || 1;
  }

  const clientId = makeClientId();

  // 给每个请求附加当前页面编号。
  function withClient(url) {
    return url + (url.includes("?") ? "&" : "?") + "client=" + clientId;
  }

  // 刷新页面显示的三个控制量。
  function showValues() {
    document.getElementById("vxv").textContent = vx;
    document.getElementById("vyv").textContent = vy;
    document.getElementById("yawv").textContent = yawValue;
  }

  // 松开摇杆后立即回到零位。
  function resetStick() {
    vx = 0; vy = 0;
    knob.style.transform = "translate(0px,0px)";
    showValues();
  }

  // 将触摸位置换算成-1000～1000的圆形摇杆值。
  function updateStick(event) {
    const rect = pad.getBoundingClientRect();
    const radius = rect.width / 2;
    let dx = event.clientX - (rect.left + radius);
    let dy = event.clientY - (rect.top + radius);
    const length = Math.hypot(dx, dy);
    const limit = radius - 38;
    if (length > limit) { dx *= limit / length; dy *= limit / length; }
    knob.style.transform = "translate(" + dx + "px," + dy + "px)";
    vx = Math.round(dx / limit * 1000);
    vy = Math.round(-dy / limit * 1000);
    showValues();
  }

  // Pointer事件同时兼容鼠标和手机触摸。
  pad.addEventListener("pointerdown", function(event) {
    pad.setPointerCapture(event.pointerId);
    updateStick(event);
  });
  pad.addEventListener("pointermove", function(event) {
    if (pad.hasPointerCapture(event.pointerId)) updateStick(event);
  });
  pad.addEventListener("pointerup", resetStick);
  pad.addEventListener("pointercancel", stopNow);

  yaw.addEventListener("input", function() {
    yawValue = Number(yaw.value);
    showValues();
  });
  // 转向滑条采用松手自动归零。
  function resetYaw() {
    yaw.value = "0";
    yawValue = 0;
    showValues();
  }
  yaw.addEventListener("pointerdown", function(event) {
    yaw.setPointerCapture(event.pointerId);
  });
  yaw.addEventListener("pointerup", resetYaw);
  yaw.addEventListener("pointercancel", stopNow);

  // 每50ms把页面当前状态更新到ESP32。
  async function pushControl() {
    if (requestBusy) return;
    requestBusy = true;
    try {
      const url = "/api/control?vx=" + vx + "&vy=" + vy + "&yaw=" + yawValue +
                  "&enable=" + (enabled ? "1" : "0");
      const response = await fetch(withClient(url), {cache: "no-store"});
      if (!response.ok) {
        enabled = false;
        resetStick();
        resetYaw();
        stateText.textContent = await response.text();
      }
    } catch (error) {
      stateText.textContent = "与 ESP32 网页服务通信失败";
    }
    requestBusy = false;
  }

  // 离散动作发送前先让三个运动轴回零。
  async function sendAction(name) {
    resetStick();
    resetYaw();
    enabled = name === "arm";
    try {
      const response = await fetch(withClient("/api/action?name=" + name), {cache: "no-store"});
      if (!response.ok) enabled = false;
      stateText.textContent = await response.text();
    } catch (error) {
      stateText.textContent = "动作发送失败";
    }
  }

  // 停止后保持enabled=false，防止后续周期帧重新允许运动。
  function stopNow() {
    resetStick();
    resetYaw();
    enabled = false;
    fetch(withClient("/api/action?name=stop"), {cache: "no-store", keepalive: true});
    stateText.textContent = "停止请求已发送，STM32 未回传确认";
  }

  // 页面失焦、进入后台或关闭时主动请求停止。
  window.addEventListener("blur", stopNow);
  document.addEventListener("visibilitychange", function() {
    if (document.hidden) stopNow();
  });
  window.addEventListener("beforeunload", function() {
    navigator.sendBeacon(withClient("/api/stop"), "");
  });

  setInterval(pushControl, 50);
  showValues();
</script>
</body>
</html>
)HTML";

// 计算与STM32端一致的CRC16-CCITT-FALSE。
uint16_t crc16(const uint8_t* data, uint16_t size)
{
    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 0U; i < size; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8U;
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) ? static_cast<uint16_t>((crc << 1U) ^ 0x1021U)
                                  : static_cast<uint16_t>(crc << 1U);
        }
    }
    return crc;
}

// 按协议小端字节序写入16位整数。
void writeU16Le(uint8_t* output, uint16_t value)
{
    output[0] = static_cast<uint8_t>(value & 0xFFU);
    output[1] = static_cast<uint8_t>((value >> 8U) & 0xFFU);
}

// 组装完整协议帧并写入机器人串口。
void sendFrame(uint8_t type, uint16_t sequence, const uint8_t* payload, uint16_t payload_size)
{
    if (payload_size > kMaxPayloadBytes || (payload == nullptr && payload_size != 0U)) return;

    uint8_t frame[2U + 6U + kMaxPayloadBytes + 2U] = {};
    frame[0] = kFrameStart1;
    frame[1] = kFrameStart2;
    frame[2] = kProtocolVersion;
    frame[3] = type;
    writeU16Le(&frame[4], sequence);
    writeU16Le(&frame[6], payload_size);
    if (payload_size > 0U) memcpy(&frame[8], payload, payload_size);

    const uint16_t crc = crc16(&frame[2], static_cast<uint16_t>(6U + payload_size));
    writeU16Le(&frame[8U + payload_size], crc);
    robot_serial.write(frame, static_cast<size_t>(10U + payload_size));
}

// 把最新三轴值和deadman状态发送给STM32。
void sendControl()
{
    uint8_t payload[8] = {};
    writeU16Le(&payload[0], static_cast<uint16_t>(control.vx));
    writeU16Le(&payload[2], static_cast<uint16_t>(control.vy));
    writeU16Le(&payload[4], static_cast<uint16_t>(control.yaw));
    payload[6] = control.enabled ? kDeadmanFlag : 0U;
    payload[7] = 0U;
    sendFrame(kTypeControl, next_sequence++, payload, sizeof(payload));
}

// 离散动作重复三次发送，三帧共用同一序号。
void sendActionFrame(uint8_t action)
{
    const uint16_t sequence = next_sequence++;
    const uint8_t payload[1] = {action};

    // 三次发送使用同一序号，STM32 会去重；可降低一次 UART 噪声导致动作丢失的概率。
    for (uint8_t i = 0U; i < 3U; ++i) {
        sendFrame(kTypeAction, sequence, payload, sizeof(payload));
        delay(2);
    }
}

// 将所有运动轴归零，并按参数设置deadman。
void setNeutral(bool enabled)
{
    control.vx = 0;
    control.vy = 0;
    control.yaw = 0;
    control.enabled = enabled;
}

// 读取并限制网页传入的单个摇杆参数。
int16_t readAxisArgument(const char* name)
{
    const long value = web_server.hasArg(name) ? web_server.arg(name).toInt() : 0L;
    return static_cast<int16_t>(constrain(value, -1000L, 1000L));
}

// 读取网页会话编号；0表示缺失或格式错误。
uint32_t readClientArgument()
{
    if (!web_server.hasArg("client")) return 0U;

    const String value = web_server.arg("client");
    char* end = nullptr;
    const unsigned long parsed = strtoul(value.c_str(), &end, 10);
    if (value.length() == 0U || end == value.c_str() || *end != '\0' || parsed == 0UL) return 0U;
    return static_cast<uint32_t>(parsed);
}

// 获取或续期控制权，拒绝其他页面同时写命令。
bool claimClient()
{
    const uint32_t client_id = readClientArgument();
    if (client_id == 0U) {
        web_server.send(400, "text/plain; charset=utf-8", "缺少有效的网页会话编号");
        return false;
    }

    const uint32_t now = millis();
    const bool lease_alive =
        web_control_seen && static_cast<uint32_t>(now - last_web_control_ms) <= kWebTimeoutMs;
    if (active_client_id != 0U && active_client_id != client_id && lease_alive) {
        web_server.send(409, "text/plain; charset=utf-8", "另一个网页正在控制，请关闭其他页面");
        return false;
    }

    active_client_id = client_id;
    last_web_control_ms = now;
    web_control_seen = true;
    return true;
}

// 处理网页周期控制请求。
void handleControlRequest()
{
    if (!claimClient()) return;

    control.enabled = web_server.hasArg("enable") && web_server.arg("enable") == "1";
    if (control.enabled) {
        control.vx = readAxisArgument("vx");
        control.vy = readAxisArgument("vy");
        control.yaw = readAxisArgument("yaw");
    } else {
        setNeutral(false);
    }
    web_server.send(200, "text/plain; charset=utf-8", "OK");
}

// 处理站立、解锁、停止等按钮请求。
void handleActionRequest()
{
    if (!claimClient()) return;

    const String name = web_server.arg("name");

    // 先发送对应的零位Control，再发送一次性动作。
    if (name == "stand") {
        setNeutral(false);
        sendControl();
        sendActionFrame(kActionStandRecover);
        web_server.send(200, "text/plain; charset=utf-8", "站立请求已发送，STM32 未回传确认");
    } else if (name == "arm") {
        setNeutral(true);
        sendControl();                                       // 先建立在线且零位的 Control 快照
        sendActionFrame(kActionArm);
        web_server.send(200, "text/plain; charset=utf-8", "解锁请求已发送，STM32 未回传确认");
    } else if (name == "stop") {
        setNeutral(false);
        sendControl();
        sendActionFrame(kActionStop);
        web_server.send(200, "text/plain; charset=utf-8", "停止请求已发送，STM32 未回传确认");
    } else if (name == "disarm") {
        setNeutral(false);
        sendControl();
        sendActionFrame(kActionDisarm);
        web_server.send(200, "text/plain; charset=utf-8", "解除使能请求已发送，STM32 未回传确认");
    } else {
        web_server.send(400, "text/plain; charset=utf-8", "未知动作");
    }
}

// 处理页面关闭时sendBeacon发出的停止请求。
void handleStopRequest()
{
    if (!claimClient()) return;
    setNeutral(false);
    sendControl();
    sendActionFrame(kActionStop);
    web_server.send(200, "text/plain; charset=utf-8", "停止请求已发送，STM32 未回传确认");
}

} // namespace

// 初始化调试串口、机器人串口、热点和HTTP路由。
void setup()
{
    Serial.begin(115200);
    robot_serial.begin(kUartBaud, SERIAL_8N1, kRobotUartRxPin, kRobotUartTxPin);
    next_sequence = static_cast<uint16_t>(esp_random());       // 降低ESP重启后的动作序号碰撞
    if (next_sequence == 0U) next_sequence = 1U;

    WiFi.mode(WIFI_AP);
    WiFi.setSleep(false);                                    // 降低网页控制的突发延迟
    if (!WiFi.softAP(kAccessPointName, kAccessPointPassword, 1, 0, 1)) {
        Serial.println("Wi-Fi热点启动失败，UART将保持未使能零命令");
        return;
    }

    web_server.on("/", HTTP_GET, []() {
        web_server.send_P(200, "text/html; charset=utf-8", kControlPage);
    });
    web_server.on("/api/control", HTTP_GET, handleControlRequest);
    web_server.on("/api/action", HTTP_GET, handleActionRequest);
    web_server.on("/api/stop", HTTP_ANY, handleStopRequest);
    web_server.onNotFound([]() {
        web_server.send(404, "text/plain; charset=utf-8", "页面不存在");
    });
    web_server.begin();
    web_server_started = true;

    Serial.print("Wi-Fi AP: ");
    Serial.println(kAccessPointName);
    Serial.print("Open: http://");
    Serial.println(WiFi.softAPIP());
}

// 处理网页请求、双重超时保护和固定周期UART发送。
void loop()
{
    if (web_server_started) web_server.handleClient();
    const uint32_t now = millis();

    // 手机页面 250 ms 没有继续更新时，ESP32 先归零并主动解除 STM32 运动使能。
    if (web_control_seen && static_cast<uint32_t>(now - last_web_control_ms) > kWebTimeoutMs) {
        web_control_seen = false;
        if (control.enabled || control.vx != 0 || control.vy != 0 || control.yaw != 0) {
            setNeutral(false);
            sendControl();
            sendActionFrame(kActionDisarm);
        }
        active_client_id = 0U;
    }

    // 无论摇杆是否变化，都周期发送Control供STM32监测链路。
    if (static_cast<uint32_t>(now - last_uart_control_ms) >= kControlPeriodMs) {
        last_uart_control_ms = now;
        sendControl();
    }

    // 当前版本不处理 STM32 返回文本，及时清空接收缓冲可避免长期堆积。
    while (robot_serial.available() > 0) robot_serial.read();
    delay(2);
}
