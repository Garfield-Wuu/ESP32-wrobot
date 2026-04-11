/* ---------------------------------
 * WiFi + 局域网 Web 遥控模块
 * 包含：WiFi STA/AP 配网、REST WebServer、控制页面 HTML、applyWebControl()
 * 使用方式：在 main.cpp 所有全局变量定义之后、setup() 之前 #include 本文件
 * 依赖：espressif32 框架自带 WiFi / WebServer / Preferences / ESPmDNS
------------------------------------- */
#ifndef WEBCONTROL_H
#define WEBCONTROL_H

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include "VoltageMonitor.h"   // BAT_PIN / adc_chars extern

#ifndef WEB_AP_SSID
#define WEB_AP_SSID "WRobot-Config"
#endif

#ifndef WEB_AP_PASS
#define WEB_AP_PASS "12345678"
#endif

#ifndef WEB_AP_CHANNEL
#define WEB_AP_CHANNEL 1
#endif

#ifndef WEB_AP_MAX_CONN
#define WEB_AP_MAX_CONN 4
#endif

#ifndef DEFAULT_STA_SSID
#define DEFAULT_STA_SSID ""
#endif

#ifndef DEFAULT_STA_PASS
#define DEFAULT_STA_PASS ""
#endif

#ifndef WEB_HANDLE_INTERVAL_US
#define WEB_HANDLE_INTERVAL_US 3000
#endif

// ─── Web 端指令状态（由 HTTP 回调写入，由 loop() 读出）───────────────────────
struct WebControlState {
  int  joyx      = 0;      // 左右转向 -100~100
  int  joyy      = 0;      // 前后移动 -100~100
  int  height    = 40;     // 机身高度 30~50
  bool btnStand  = false;  // 边沿触发：起立
  bool btnSit    = false;  // 边沿触发：坐下
  bool btnUp     = false;  // 触发 action_step_up
  bool btnDown   = false;  // 触发 action_step_down
  bool btnLeft   = false;  // 触发 action_step_left
  bool btnRight  = false;  // 触发 action_step_right
  bool btnHello  = false;  // 触发 action_say_hello
  bool btnJump   = false;  // 原地跳跃
  bool btnJumpF  = false;  // 前跳
  bool btnJumpB  = false;  // 后跳
  bool btnJumpL  = false;  // 左跳
  bool btnJumpR  = false;  // 右跳
  bool btnSuper  = false;  // 超平衡开关
  bool btnReset  = false;  // 姿态参数还原
  unsigned long lastCmdMs = 0;
};
WebControlState webState;

// ─── WebServer 实例 & AP 模式标志 ─────────────────────────────────────────────
WebServer webServer(80);
static bool web_is_ap_mode = false;

// ─── 控制页面 HTML（PROGMEM，约 2.8 KB Flash）────────────────────────────────
static const char HTML_CONTROL[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="zh"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>WRobot 控制</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}body{background:#1a1a2e;color:#eee;font-family:sans-serif;text-align:center;margin:0;padding:8px;user-select:none}
h2{color:#00d4ff;margin:4px 0 8px}#status{background:#16213e;border-radius:10px;padding:8px 10px;margin:0 auto 8px;max-width:420px;font-size:13px;line-height:1.6}
.row{display:flex;justify-content:center;gap:8px;margin:6px 0;flex-wrap:wrap}.small{font-size:12px;color:#bbb}
button{background:#0f3460;color:#fff;border:none;border-radius:10px;padding:10px 12px;font-size:14px;cursor:pointer;touch-action:manipulation;min-width:72px;font-weight:600}
button:active{background:#e94560}.g{background:#27ae60}.r{background:#c0392b}.o{background:#d35400}.p{background:#8e44ad}
#joy{position:relative;width:190px;height:190px;background:#16213e;border-radius:50%;margin:8px auto;border:2px solid #0f3460;touch-action:none}
#knob{position:absolute;width:72px;height:72px;background:#00d4ff;border-radius:50%;top:59px;left:59px;opacity:.85;pointer-events:none}
input[type=range]{width:100%;max-width:360px}hr{border:none;border-top:1px solid #0f3460;margin:8px auto;max-width:420px}
</style></head><body>
<h2>WRobot 控制台</h2>
<div id="status">连接中...</div>
<div class="row"><button class="g" onpointerdown="btn('btnStand')">起立</button><button class="r" onpointerdown="btn('btnSit')">坐下</button><button onpointerdown="btn('btnReset')">重置</button><button class="o" onpointerdown="btn('btnSuper')">超平衡</button></div>
<div id="joy"><div id="knob"></div></div>
<div class="small">高度: <span id="hv">40</span></div>
<div><input id="h" type="range" min="30" max="50" step="1" value="40"></div>
<hr>
<div class="row"><button onpointerdown="btn('btnUp')">升高动作</button><button onpointerdown="btn('btnDown')">降低动作</button><button onpointerdown="btn('btnLeft')">左摆动作</button><button onpointerdown="btn('btnRight')">右摆动作</button></div>
<div class="row"><button class="o" onpointerdown="btn('btnHello')">招手</button><button class="p" onpointerdown="btn('btnJump')">原地跳</button><button class="p" onpointerdown="btn('btnJumpF')">前跳</button><button class="p" onpointerdown="btn('btnJumpB')">后跳</button><button class="p" onpointerdown="btn('btnJumpL')">左跳</button><button class="p" onpointerdown="btn('btnJumpR')">右跳</button></div>
<script>
var jx=0,jy=0,drag=0,h=40,lx=999,ly=999,lh=999,ls=0,area=document.getElementById('joy'),kn=document.getElementById('knob'),st=document.getElementById('status'),hv=document.getElementById('hv'),hs=document.getElementById('h');
var cx=95,cy=95,R=78,r=36; function clip(dx,dy){var d=Math.sqrt(dx*dx+dy*dy);if(d>R){dx=dx/d*R;dy=dy/d*R;}return{x:dx,y:dy};}
function move(px,py){var rc=area.getBoundingClientRect(),c=clip(px-rc.left-cx,py-rc.top-cy);jx=Math.round(c.x/R*100);jy=Math.round(-c.y/R*100);kn.style.left=(cx+c.x-r)+'px';kn.style.top=(cy+c.y-r)+'px';}
function reset(){jx=0;jy=0;kn.style.left=(cx-r)+'px';kn.style.top=(cy-r)+'px';}
function send(extra){fetch('/api/cmd?joyx='+jx+'&joyy='+jy+'&height='+h+(extra?('&'+extra):'')).catch(function(){});}
function btn(k){send(k+'=1');}
hs.addEventListener('input',function(){h=parseInt(hs.value,10)||40;hv.textContent=h;});
area.addEventListener('pointerdown',function(e){drag=1;area.setPointerCapture(e.pointerId);move(e.clientX,e.clientY);});
area.addEventListener('pointermove',function(e){if(drag)move(e.clientX,e.clientY);});
area.addEventListener('pointerup',function(){drag=0;reset();});
area.addEventListener('pointercancel',function(){drag=0;reset();});
setInterval(function(){if(jx!==lx||jy!==ly||h!==lh){lx=jx;ly=jy;lh=h;send('');}var n=Date.now();if(n-ls>1000){ls=n;fetch('/api/status').then(function(r){return r.json();}).then(function(d){st.textContent='角度 '+d.angle.toFixed(1)+'°  电量 '+d.bat.toFixed(2)+'V  状态 '+(d.enabled?'站立':'坐下')+'  高度 '+d.height+'  超平衡 '+(d.super?'开':'关');}).catch(function(){});}},160);
</script></body></html>
)rawliteral";

// ─── AP 配网页面 HTML ─────────────────────────────────────────────────────────
static const char HTML_CONFIG[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>WRobot 配网</title>
<style>
body{background:#1a1a2e;color:#eee;font-family:sans-serif;text-align:center;padding:30px 20px}
h2{color:#00d4ff}p{color:#aaa;font-size:14px}
input{display:block;margin:10px auto;padding:12px;width:100%;max-width:300px;background:#16213e;color:#eee;border:1px solid #0f3460;border-radius:8px;font-size:15px}
button{background:#27ae60;color:#fff;border:none;border-radius:10px;padding:14px 40px;font-size:16px;cursor:pointer;margin-top:16px;width:100%;max-width:300px}
button:active{background:#1e8449}
.note{color:#f39c12;font-size:13px;margin-top:20px;line-height:1.6}
</style>
</head>
<body>
<h2>WRobot WiFi 配网</h2>
<p>设备当前处于热点模式，请填写您的家庭 WiFi 信息</p>
<form method="POST" action="/config">
  <input name="ssid" placeholder="WiFi 名称 (SSID)" required autocomplete="off">
  <input name="pass" type="password" placeholder="WiFi 密码（无密码留空）" autocomplete="off">
  <button type="submit">保存并重启连接</button>
</form>
<p class="note">保存后设备将自动重启并连接 WiFi<br>连接成功后请加入家庭 WiFi 访问 <b>wrobot.local</b> 或设备 IP</p>
</body>
</html>
)rawliteral";

// ─── 保存成功提示页面 ─────────────────────────────────────────────────────────
static const char HTML_SAVED[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>已保存</title>
<style>body{background:#1a1a2e;color:#eee;font-family:sans-serif;text-align:center;padding:40px 20px}h2{color:#27ae60}p{color:#aaa;line-height:1.8}</style>
</head>
<body>
<h2>&#10003; 配置已保存</h2>
<p>设备正在重启并连接 WiFi...<br>请重新加入家庭 WiFi，<br>然后访问 <b>wrobot.local</b> 或串口打印的 IP 地址</p>
</body>
</html>
)rawliteral";

// ─── HTTP 路由回调（仅写 webState，不触碰平衡变量）────────────────────────────

static void handleRoot() {
  webServer.sendHeader("Cache-Control", "no-cache");
  webServer.send_P(200, "text/html; charset=utf-8", HTML_CONTROL);
}

static void handleCmd() {
  if (webServer.hasArg("joyx"))  webState.joyx = constrain(webServer.arg("joyx").toInt(),  -100, 100);
  if (webServer.hasArg("joyy"))  webState.joyy = constrain(webServer.arg("joyy").toInt(),  -100, 100);
  if (webServer.hasArg("height")) webState.height = constrain(webServer.arg("height").toInt(), 30, 50);
  if (webServer.hasArg("btnStand")  && webServer.arg("btnStand")  == "1") webState.btnStand  = true;
  if (webServer.hasArg("btnSit")    && webServer.arg("btnSit")    == "1") webState.btnSit    = true;
  if (webServer.hasArg("btnUp")     && webServer.arg("btnUp")     == "1") webState.btnUp     = true;
  if (webServer.hasArg("btnDown")   && webServer.arg("btnDown")   == "1") webState.btnDown   = true;
  if (webServer.hasArg("btnLeft")   && webServer.arg("btnLeft")   == "1") webState.btnLeft   = true;
  if (webServer.hasArg("btnRight")  && webServer.arg("btnRight")  == "1") webState.btnRight  = true;
  if (webServer.hasArg("btnHello")  && webServer.arg("btnHello")  == "1") webState.btnHello  = true;
  if (webServer.hasArg("btnJump")   && webServer.arg("btnJump")   == "1") webState.btnJump   = true;
  if (webServer.hasArg("btnJumpF")  && webServer.arg("btnJumpF")  == "1") webState.btnJumpF  = true;
  if (webServer.hasArg("btnJumpB")  && webServer.arg("btnJumpB")  == "1") webState.btnJumpB  = true;
  if (webServer.hasArg("btnJumpL")  && webServer.arg("btnJumpL")  == "1") webState.btnJumpL  = true;
  if (webServer.hasArg("btnJumpR")  && webServer.arg("btnJumpR")  == "1") webState.btnJumpR  = true;
  if (webServer.hasArg("btnSuper")  && webServer.arg("btnSuper")  == "1") webState.btnSuper  = true;
  if (webServer.hasArg("btnReset")  && webServer.arg("btnReset")  == "1") webState.btnReset  = true;
  webState.lastCmdMs = millis();
  webServer.send(200, "application/json", "{\"ok\":1}");
}

static void handleStatus() {
  // 电量读取（复用 VoltageMonitor 的 ADC 校准参数）
  uint32_t raw = analogRead(BAT_PIN);
  uint32_t mv  = esp_adc_cal_raw_to_voltage(raw, &adc_chars);
  float    bat = (mv * 3.97f) / 1000.0f;
  char buf[160];
  snprintf(buf, sizeof(buf),
    "{\"angle\":%.2f,\"bat\":%.2f,\"enabled\":%d,\"xbox\":%d,\"height\":%d,\"super\":%d}",
    LQR_angle,
    bat,
    robot_enabled ? 1 : 0,
    xboxController.isConnected() ? 1 : 0,
    wrobot.height,
    super_balance_mode ? 1 : 0
  );
  webServer.send(200, "application/json", buf);
}

static void handleConfigGet() {
  webServer.send_P(200, "text/html; charset=utf-8", HTML_CONFIG);
}

static void handleConfigPost() {
  String ssid = webServer.arg("ssid");
  String pass = webServer.arg("pass");
  if (ssid.length() == 0) {
    webServer.send(400, "text/plain", "SSID cannot be empty");
    return;
  }
  Preferences prefs;
  prefs.begin("wifi", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
  webServer.send_P(200, "text/html; charset=utf-8", HTML_SAVED);
  delay(1500);
  ESP.restart();
}

// ─── applyWebControl()：loop() 在 Xbox 离线时调用，将 webState 写入运动变量 ──
void applyWebControl() {
  // 超时保护：500ms 无指令则归零摇杆
  if (millis() - webState.lastCmdMs > 500) {
    wrobot.joyx = 0;
    wrobot.joyy = 0;
    wrobot.jump = 0;
    return;
  }

  wrobot.joyx = webState.joyx;
  wrobot.joyy = webState.joyy;
  wrobot.height = webState.height;

  // 起立（与 btnRB 逻辑等价）
  if (webState.btnStand) {
    webState.btnStand = false;
    if (!robot_enabled) {
      robot_enabled = true;
      sitting_down  = 0;
      stand_up_count++;
    }
  }

  // 坐下（与 btnLB 逻辑等价）
  if (webState.btnSit) {
    webState.btnSit = false;
    if (robot_enabled) {
      robot_enabled = false;
      sitting_down  = 1;
    }
  }

  // 动作组触发（与 processControllerData 中 btnDirUp/Down/Left/Right/btnShare 完全等价）
  if (!isExecutingAction) {
    if (webState.btnUp) {
      webState.btnUp    = false;
      isExecutingAction = true;
      currentAction     = &action_step_up;
      stepStartTime     = millis();
      currentStepIndex  = 0;
    } else if (webState.btnDown) {
      webState.btnDown  = false;
      isExecutingAction = true;
      currentAction     = &action_step_down;
      stepStartTime     = millis();
      currentStepIndex  = 0;
    } else if (webState.btnLeft) {
      webState.btnLeft  = false;
      isExecutingAction = true;
      currentAction     = &action_step_left;
      stepStartTime     = millis();
      currentStepIndex  = 0;
    } else if (webState.btnRight) {
      webState.btnRight = false;
      isExecutingAction = true;
      currentAction     = &action_step_right;
      stepStartTime     = millis();
      currentStepIndex  = 0;
    } else if (webState.btnHello) {
      webState.btnHello = false;
      isExecutingAction = true;
      currentAction     = &action_say_hello;
      stepStartTime     = millis();
      currentStepIndex  = 0;
    }
  } else {
    // 正在执行动作组时清除积压的按钮事件，避免动作连续重复触发
    webState.btnUp = webState.btnDown = webState.btnLeft =
    webState.btnRight = webState.btnHello = false;
  }

  if (webState.btnSuper) {
    webState.btnSuper = false;
    pid_super_balance.error_prev = 0.0f;
    super_balance_mode = !super_balance_mode;
    if (super_balance_mode) {
      setLEDColor(CRGB::Blue);
      zaccel_threshold = super_zaccel_threshold;
      resetZeroPoint();
    } else {
      cancel_super_mode();
    }
  }

  if (webState.btnReset) {
    webState.btnReset = false;
    roll_adjust = original_roll_adjust;
    leg_height_base = original_leg_height_base;
    pitch_zeropoint = original_pitch_zeropoint;
    pitch_adjust = 0.0f;
  }

  // 跳跃触发（与手柄逻辑对应）
  bool jumpReq = webState.btnJump || webState.btnJumpF || webState.btnJumpB || webState.btnJumpL || webState.btnJumpR;
  if (jumpReq) {
    bool doPlace = webState.btnJump;
    bool doF = webState.btnJumpF;
    bool doB = webState.btnJumpB;
    bool doL = webState.btnJumpL;
    bool doR = webState.btnJumpR;
    webState.btnJump = false;
    webState.btnJumpF = false;
    webState.btnJumpB = false;
    webState.btnJumpL = false;
    webState.btnJumpR = false;
    if (robot_enabled && jump_flag == 0) {
      wrobot.jump     = 1;
      if (doL) left_jump_flag = 1;
      else if (doR) right_jump_flag = 1;
      else if (doF) forward_jump_flag = 1;
      else if (doB) back_jump_flag = 1;
      else if (doPlace) place_jump_flag = 1;
    }
  } else {
    wrobot.jump = 0;
  }
}

// ─── webControlProcess()：每圈 loop() 调用，处理 HTTP 客户端 ─────────────────
void webControlProcess() {
  static unsigned long lastHandleUs = 0;
  unsigned long nowUs = micros();
  if ((unsigned long)(nowUs - lastHandleUs) >= WEB_HANDLE_INTERVAL_US) {
    lastHandleUs = nowUs;
    webServer.handleClient();
  }
}

// ─── webControlInit()：在 setup() 末尾调用一次 ──────────────────────────────
void webControlInit() {
  Preferences prefs;
  String ssid = "";
  String pass = "";
  // 使用读写模式打开，确保首次启动时能自动创建命名空间，避免 nvs_open NOT_FOUND。
  if (prefs.begin("wifi", false)) {
    // 仅在 key 存在时读取，避免 getString NOT_FOUND 报错刷屏。
    if (prefs.isKey("ssid")) ssid = prefs.getString("ssid", "");
    if (prefs.isKey("pass")) pass = prefs.getString("pass", "");
    prefs.end();
  } else {
    Serial.println("[WiFi] Warning: cannot open NVS namespace 'wifi', entering AP config mode");
  }

  if (ssid.length() == 0 && strlen(DEFAULT_STA_SSID) > 0) {
    ssid = String(DEFAULT_STA_SSID);
    pass = String(DEFAULT_STA_PASS);
    Serial.println("[WiFi] Using compile-time default STA config");
  }

  bool sta_ok = false;

  if (ssid.length() > 0) {
    Serial.print("[WiFi] Connecting to: ");
    Serial.println(ssid);
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid.c_str(), pass.c_str());
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
      delay(200);
      Serial.print(".");
    }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) {
      sta_ok = true;
      Serial.print("[WiFi] Connected, IP: ");
      Serial.println(WiFi.localIP());
      if (MDNS.begin("wrobot")) {
        Serial.println("[mDNS] wrobot.local ready");
      }
    } else {
      Serial.println("[WiFi] Connect timeout, switch to AP config mode");
    }
  } else {
    Serial.println("[WiFi] WiFi config not found, starting AP config mode");
  }

  if (!sta_ok) {
    web_is_ap_mode = true;
    // 先清理前一模式状态，减少“能扫到但连不上”的异常场景。
    WiFi.persistent(false);
    WiFi.disconnect(true, true);
    delay(80);
    bool mode_ok = WiFi.mode(WIFI_AP);
    bool cfg_ok  = WiFi.softAPConfig(IPAddress(192,168,4,1), IPAddress(192,168,4,1), IPAddress(255,255,255,0));
    bool ap_ok   = WiFi.softAP(WEB_AP_SSID, WEB_AP_PASS, WEB_AP_CHANNEL, 0, WEB_AP_MAX_CONN);
    if (mode_ok && ap_ok) {
      Serial.print("[WiFi] 热点已开启: ");
      Serial.print(WEB_AP_SSID);
      Serial.print("  IP: ");
      Serial.println(WiFi.softAPIP());
      Serial.print("[WiFi] AP auth: WPA2-PSK  password: ");
      Serial.println(WEB_AP_PASS);
      Serial.print("[WiFi] AP params: channel=");
      Serial.print(WEB_AP_CHANNEL);
      Serial.print(" max_conn=");
      Serial.println(WEB_AP_MAX_CONN);
    } else {
      Serial.print("[WiFi] AP start failed: mode_ok=");
      Serial.print(mode_ok ? "1" : "0");
      Serial.print(" cfg_ok=");
      Serial.print(cfg_ok ? "1" : "0");
      Serial.print(" ap_ok=");
      Serial.println(ap_ok ? "1" : "0");
    }
  }

  // 路由注册
  webServer.on("/",           HTTP_GET,  handleRoot);
  webServer.on("/api/cmd",    HTTP_GET,  handleCmd);
  webServer.on("/api/status", HTTP_GET,  handleStatus);
  webServer.on("/config",     HTTP_GET,  handleConfigGet);
  webServer.on("/config",     HTTP_POST, handleConfigPost);
  webServer.begin();
  Serial.println("[Web] HTTP server started, port 80");
}

#endif // WEBCONTROL_H
