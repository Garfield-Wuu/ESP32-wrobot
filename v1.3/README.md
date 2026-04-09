# WRobot 轮腿机器人（ESP32 / PlatformIO）

此项目是世博同学轮足机器人 Arduino 工程迁移并持续维护的 PlatformIO 版本。

原项目地址：
- https://github.com/MuShibo/Micro-Wheeled_leg-Robot
- https://gitee.com/myperworld/wrobot

## 1. 开发环境

- 板卡：`esp32dev`
- 框架：Arduino（PlatformIO）
- 串口波特率：`115200`

常用命令：

```bash
platformio run
platformio run -t upload --upload-port COMx
platformio device monitor -b 115200
```

## 2. 控制模式（当前实现）

系统在上电时只做一次输入源判定，并锁定模式：

1. 若手柄在开机窗口内连接成功：锁定手柄模式
2. 若手柄未连接：锁定 Web 模式

模式锁定后：
- 手柄模式：不启动 WiFi/Web
- Web 模式：不再处理手柄逻辑

说明：该策略用于缩短主循环路径，减少实时控制环抖动。

## 3. WiFi / Web 功能

### 3.1 连接策略

- 支持 `STA`（连路由器）与 `AP`（热点配网）
- 支持编译时默认 STA 参数（`platformio.ini`）
- NVS 读写逻辑已修复，避免首次启动 `NOT_FOUND` 误导日志

### 3.2 Web 控制

- 控制页与配网页均内嵌于固件
- HTML 已显式声明 `UTF-8`
- HTTP 响应已带 `charset=utf-8`
- 页面轮询频率已降低，摇杆仅在变化时发送控制命令

### 3.3 访问地址

- STA 模式：`http://<串口打印IP>/`
- mDNS：`http://wrobot.local/`（局域网与终端需支持 mDNS）
- AP 模式：`http://192.168.4.1/`

## 4. 串口调试协议

格式：

```text
param=value
```

示例：

```text
kp=0.12
high_servo_up_height=380
```

说明：
- 每条指令以回车结束
- 参数名区分大小写（当前以小写为主）
- 串口输出日志已统一为英文 ASCII，减少乱码

## 5. 关键实现说明（实时性）

- 当前主循环为单线程高频控制环（FOC + LQR + 姿态 + 动作）
- Web 请求处理已节流（`WEB_HANDLE_INTERVAL_US`）
- 输入模式互斥运行，避免手柄与网页逻辑并行占用

## 6. 开发日志

### 2026-04-10

- 新增 WiFi/Web 控制模块并完成集成（STA/AP + 配网页）
- 修复 Preferences/NVS 首次读写报错路径
- 增加 AP 启动结果与参数日志，便于现场排障
- 增加默认 STA 参数配置（`DEFAULT_STA_SSID` / `DEFAULT_STA_PASS`）
- 修复网页中文乱码（`UTF-8` + `charset=utf-8`）
- 串口日志统一英文，避免部分串口工具中文乱码
- 增加开机手柄连接超时策略（失败后停扫并 BLE deinit）
- 实现上电一次性模式锁定：手柄模式与 Web 模式互斥
- 将越障状态机由 `String` 改为 `enum`，减少热路径开销

### 历史记录

- 2025-08-11 增加开机自平衡站立，通过 ESP32 遥控器直接控制（无需配网）
- 2025-08-16 优化平衡逻辑并补充注释；优化倒地极限状态与起身恢复
- 2025-09-14 增加坐下与起立功能
- 2025-09-16 修复舵机发热问题
- 2025-09-19 实现前跳、运动中跳跃与落地平衡
- 2025-09-29 统一舵机 2048 标定基准（大腿/小腿贴合位）
- 2025-10-01 增加 RGB 彩灯测试
- 2025-10-09 适配更丰富遥控器并优化运动控制、动作与代码结构
