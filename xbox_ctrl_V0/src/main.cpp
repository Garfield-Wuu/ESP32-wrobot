#include <Arduino.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>

// 替换为自己的手柄蓝牙MAC地址
XboxSeriesXControllerESP32_asukiaaa::Core xboxController("0a:27:12:5c:71:79");

XboxSeriesXHIDReportBuilder_asukiaaa::ReportBase repo;

// 摇杆默认中间值范围（32767-32768）
const int JOY_DEFAULT_MIN = 32767;
const int JOY_DEFAULT_MAX = 32768;

void XboxKeyVibration()
{
  repo.setAllOff();
  repo.v.select.center = true;
  repo.v.select.left = true;
  repo.v.select.right = true;
  repo.v.select.shake = true;
  repo.v.power.center = 60;
  repo.v.power.shake = 60;
  repo.v.timeActive = 10;
  xboxController.writeHIDReport(repo);

  delay(500);
  repo.v.power.center = 0;
  repo.v.power.shake = 0;
  xboxController.writeHIDReport(repo);
}

void XboxtrigRTVibration()
{
  static uint16_t TrigMax = XboxControllerNotificationParser::maxTrig;

  repo.setAllOff();
  repo.v.select.center = true;
  repo.v.select.left = true;
  repo.v.select.right = true;
  repo.v.select.shake = true;

  uint8_t power =  (uint8_t)((float)xboxController.xboxNotif.trigRT / (float)TrigMax * 100);
  Serial.print("trigRT:" + String(xboxController.xboxNotif.trigRT));
  Serial.print(",TrigMax:" + String(TrigMax));
  Serial.println(",power:" + String(power));

  repo.v.power.center = power;
  repo.v.power.shake = power;
  repo.v.power.center = power;
  repo.v.power.shake = power;

  repo.v.timeActive = 10;
  xboxController.writeHIDReport(repo);

  delay(500);
  repo.v.power.center = 0;
  repo.v.power.shake = 0;
  xboxController.writeHIDReport(repo);

}

// 优化的输出函数：只显示触发的按键和非默认值的摇杆
void process_xbox_status() {
  String output = "";

  // 处理按键（默认0，值为1时显示）
  if (xboxController.xboxNotif.btnY) output += "btnY:1, ";
  if (xboxController.xboxNotif.btnX) output += "btnX:1, ";
  if (xboxController.xboxNotif.btnB) output += "btnB:1, ";
  if (xboxController.xboxNotif.btnA) output += "btnA:1, ";
  if (xboxController.xboxNotif.btnLB) output += "btnLB:1, ";
  if (xboxController.xboxNotif.btnRB) output += "btnRB:1, ";
  if (xboxController.xboxNotif.btnSelect) output += "btnSelect:1, ";
  if (xboxController.xboxNotif.btnStart) output += "btnStart:1, ";
  if (xboxController.xboxNotif.btnXbox) output += "btnXbox:1, ";
  if (xboxController.xboxNotif.btnShare) output += "btnShare:1, ";
  if (xboxController.xboxNotif.btnLS) output += "btnLS:1, ";
  if (xboxController.xboxNotif.btnRS) output += "btnRS:1, ";
  if (xboxController.xboxNotif.btnDirUp) output += "btnDirUp:1, ";
  if (xboxController.xboxNotif.btnDirRight) output += "btnDirRight:1, ";
  if (xboxController.xboxNotif.btnDirDown) output += "btnDirDown:1, ";
  if (xboxController.xboxNotif.btnDirLeft) output += "btnDirLeft:1, ";

  // 处理摇杆（不在默认范围时显示）
  if (xboxController.xboxNotif.joyLHori < JOY_DEFAULT_MIN || xboxController.xboxNotif.joyLHori > JOY_DEFAULT_MAX)
    output += "joyLHori:" + String(xboxController.xboxNotif.joyLHori) + ", ";
  if (xboxController.xboxNotif.joyLVert < JOY_DEFAULT_MIN || xboxController.xboxNotif.joyLVert > JOY_DEFAULT_MAX)
    output += "joyLVert:" + String(xboxController.xboxNotif.joyLVert) + ", ";
  if (xboxController.xboxNotif.joyRHori < JOY_DEFAULT_MIN || xboxController.xboxNotif.joyRHori > JOY_DEFAULT_MAX)
    output += "joyRHori:" + String(xboxController.xboxNotif.joyRHori) + ", ";
  if (xboxController.xboxNotif.joyRVert < JOY_DEFAULT_MIN || xboxController.xboxNotif.joyRVert > JOY_DEFAULT_MAX)
    output += "joyRVert:" + String(xboxController.xboxNotif.joyRVert) + ", ";

  // 处理扳机键（扳机键默认0，有值时显示）
  if (xboxController.xboxNotif.trigLT > 0)
    output += "trigLT:" + String(xboxController.xboxNotif.trigLT) + ", ";
  if (xboxController.xboxNotif.trigRT > 0)
    output += "trigRT:" + String(xboxController.xboxNotif.trigRT) + ", ";

  // 移除末尾多余的逗号和空格，有内容才输出
  if (output.length() > 0) {
    output.remove(output.length() - 2);
    Serial.println(output);
  }
}

void process_xbox_notif(){
  xboxController.onLoop();
  if (xboxController.isConnected()){
    if (xboxController.isWaitingForFirstNotification()){
      Serial.println("waiting for first xbox notification");
    }else{
      process_xbox_status(); // 使用优化后的输出函数

      // btnA的振动功能
      static int lastBtnA = 0;
      if (xboxController.xboxNotif.btnA && lastBtnA == 0) {
          XboxKeyVibration();
      }
      lastBtnA = xboxController.xboxNotif.btnA;

      // trigRT 根据扳机键按压力度调整振动力度
      if (xboxController.xboxNotif.trigRT > 0) {
          XboxtrigRTVibration();
      }
    }
  }
  else{
    Serial.println("xbox not connected");
  }
}

void setup(){
  Serial.begin(115200);
  Serial.println("Starting NimBLE Client");
  xboxController.begin();
}

void loop(){
  process_xbox_notif();
  delay(50); // 适当增加延迟，减少输出频率
}
