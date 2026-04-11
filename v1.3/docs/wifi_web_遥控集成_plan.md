---
name: WiFi Web 遥控集成
overview: 在 v1.3 工程中增加 WiFi STA 接入与局域网 Web 遥控能力。首次上电开热点配网（SSID/密码存 Flash），之后自动 STA 连接；Xbox BLE 优先，断开后 Web 指令接管；全程不阻塞平衡控制环。
todos:
  - id: webcontrol-header
    content: 新建 src/WebControl.h：WebControlState 结构体、WiFi 初始化（STA + AP 配网回退）、WebServer 路由注册、applyWebControl() 与 webControlProcess()
    status: completed
  - id: html-page
    content: 在 WebControl.h 的 PROGMEM 字符串中实现控制页 HTML：虚拟摇杆 + 起立/坐下 + 动作按钮 + 状态栏，100ms 心跳发指令
    status: completed
  - id: config-page
    content: 在 WebControl.h 中实现 AP 配网页（/config GET/POST），用 Preferences 存取 SSID/密码，成功后重启
    status: completed
  - id: main-setup
    content: 在 src/main.cpp 的 setup() 末尾调用 webControlInit()
    status: completed
  - id: main-loop
    content: 在 src/main.cpp 的 loop() 中（process_xbox_notif 之后）调用 webControlProcess() 与条件 applyWebControl()，实现 Xbox 优先互斥逻辑
    status: completed
  - id: status-api
    content: 在 /api/status 中返回 LQR_angle、电量、robot_enabled、Xbox 连接状态，供前端状态栏轮询
    status: completed
isProject: true
---

# WiFi + 局域网 Web 遥控集成计划

## 整体数据流

```mermaid
flowchart TD
    Browser["浏览器\n(手机/PC)"]
    WebServer["WebServer\n端口 80"]
    WebState["WebControlState\n(joyx/joyy/btn/lastCmdMs)"]
    XboxBLE["Xbox BLE\nprocess_xbox_notif()"]
    MergeLogic["loop() 合并逻辑\n(Xbox连接 → 手柄优先;\n断开 → Web接管)"]
    Wrobot["wrobot / robot_enabled\nisExecutingAction ..."]
    BalanceLoop["LQR/FOC\n平衡控制"]

    Browser -->|"GET/POST HTTP"| WebServer
    WebServer -->|"写入(无阻塞)"| WebState
    XboxBLE --> MergeLogic
    WebState --> MergeLogic
    MergeLogic --> Wrobot
    Wrobot --> BalanceLoop
```

## 关键设计原则

- `WebServer` 回调只做**写 `WebControlState`**，不碰 `wrobot` / 平衡变量
- `loop()` 每圈**读一次** `WebControlState`，与 Xbox 互斥合并（Xbox 在线则忽略 Web joyx/joyy）
- **超时保护**：`>500ms` 无 Web 指令自动清零 `joyx/joyy`（防失联飞车）
- **零新增外部库**：使用 espressif32 框架自带的 `WebServer`、`Preferences`、`WiFi`、`ESPmDNS`

---

## 新增文件

### `src/WebControl.h`

核心头文件，包含：

**1. `WebControlState` 结构体**（全局唯一实例 `webState`）
```cpp
struct WebControlState {
  int joyx = 0;         // -100~100
  int joyy = 0;         // -100~100
  bool btnStand = false;   // 边沿触发：起立请求
  bool btnSit   = false;   // 边沿触发：坐下请求
  bool btnUp    = false;   // 触发 action_step_up
  bool btnDown  = false;   // 触发 action_step_down
  bool btnLeft  = false;   // 触发 action_step_left
  bool btnRight = false;   // 触发 action_step_right
  bool btnHello = false;   // 触发 action_say_hello
  bool btnJump  = false;   // 原地跳跃
  unsigned long lastCmdMs = 0;
};
extern WebControlState webState;
```

**2. WiFi 初始化函数 `webControlInit()`**
- 用 `Preferences`（命名空间 `"wifi"`）读 ssid/password
- 若有存储：`WiFi.begin(ssid, pass)`，等待最多 10s
  - 成功：启动 `MDNS.begin("wrobot")`，打印 IP
  - 失败：转 AP 模式（`WiFi.softAP("WRobot-Config", "12345678")`）并提供配网页面
- 若无存储：直接进 AP 配网模式

**3. REST 路由注册**（注册到 `WebServer server(80)`）

| 路由 | 方法 | 说明 |
|------|------|------|
| `/` | GET | 返回 PROGMEM 内嵌 HTML 控制页面 |
| `/api/cmd` | GET | `?joyx=0&joyy=30&btnStand=1` 等，写 webState，返回 JSON `{"ok":1}` |
| `/api/status` | GET | 返回 `{"angle":x.x,"bat":x.x,"enabled":1,"xbox":0}` 供页面显示 |
| `/config` | GET | AP 配网页面（仅 AP 模式可访问） |
| `/config` | POST | 保存 ssid/password 到 `Preferences`，重启 |

**4. `webControlProcess()`**（在 `loop()` 调用 `server.handleClient()` + 超时清零）

---

### 内嵌 HTML 控制页（存于 `WebControl.h` 的 `PROGMEM` 字符串）

页面元素：
- 虚拟摇杆（触摸/鼠标拖拽，映射为 joyx/joyy -100~100）
- **起立 / 坐下** 大按钮
- **抬高 / 降低 / 左横移 / 右横移** 按钮（对应十字键动作）
- **点头（你好）/ 原地跳** 按钮
- 状态栏（显示俯仰角、电量、手柄连接状态）

前端逻辑：每 **100ms** 定时 `fetch('/api/cmd?joyx=...&joyy=...')` 发送摇杆值（持续心跳），按钮点击额外带对应 `btn=1` 参数；同时每 **500ms** 轮询 `/api/status` 更新状态栏。

---

## 修改文件

### [`platformio.ini`](../platformio.ini)

无需新增外部库。若要启用 `mDNS`（`wrobot.local`）需确认 `platform` 版本已包含（`espressif32@6.10.0` 自带）。

### [`src/main.cpp`](../src/main.cpp)

**`setup()` 末尾增加：**
```cpp
#include "WebControl.h"
// ...
webControlInit();  // WiFi 连接 + Web 服务启动
```

**`loop()` 中，紧接 `process_xbox_notif()` 之后增加合并逻辑：**
```cpp
webControlProcess();  // server.handleClient() + 超时清零

// Xbox 离线时，用 Web 指令接管 wrobot
if (!xboxController.isConnected()) {
    applyWebControl();  // 在 WebControl.h 中实现
}
```

`applyWebControl()` 内部逻辑（在 `WebControl.h` 实现）：
```cpp
void applyWebControl() {
    // 超时保护
    if (millis() - webState.lastCmdMs > 500) {
        wrobot.joyx = wrobot.joyy = 0;
        return;
    }
    wrobot.joyx = webState.joyx;
    wrobot.joyy = webState.joyy;
    // 边沿触发：起立/坐下
    if (webState.btnStand) { robot_enabled=true; sitting_down=0; stand_up_count++; webState.btnStand=false; }
    if (webState.btnSit)   { robot_enabled=false; sitting_down=1; webState.btnSit=false; }
    // 动作组触发（与 processControllerData 中 btnDirUp 等完全等价）
    if (webState.btnUp && !isExecutingAction)    { /* 同 btnDirUp 逻辑 */ webState.btnUp=false; }
    // ... 其余动作类似
}
```

---

## 关键细节说明

**AP 配网流程：**
```
上电 → 读 Preferences → 无凭据/连接失败
→ softAP "WRobot-Config" (密码 12345678)
→ 手机连热点 → 浏览器访问 192.168.4.1/config
→ 填入家庭 WiFi SSID + 密码 → POST /config
→ 保存 Preferences → ESP32 重启 → STA 连接成功
```

**与现有 Xbox 代码的关系：**
- `XboxBluetooth.h` 中 `xboxController.isConnected()` 用于判断是否走 Web 分支，**不改 `processControllerData`**
- `wasConnected` 变量保持原样，Xbox 逻辑零改动

**`/api/status` 所需外部变量（`extern` 声明即可）：**
- `LQR_angle`、`robot_enabled`、`wasConnected`（extern，来自 main.cpp/XboxBluetooth.h）
- 电量读取复用现有 `VoltageMonitor` 模块
