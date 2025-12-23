/* ---------------------------------*
 * 蓝牙手柄（Xbox）模块（保留.语法+修复MAC读取）
 * 包含：蓝牙实体、状态变量、连接处理函数（合并版）
------------------------------------- */
#ifndef XBOX_BLUETOOTH_H
#define XBOX_BLUETOOTH_H

#include <Arduino.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>
#include "PreferencesManager.h"
#include "RGBController.h"  // 依赖RGB控制模块

/************ 全局实体与状态变量 *************/
// 震动状态机
enum VibrateState {
  VIBRATE_OFF,       // 未震动
  VIBRATE_STARTED,   // 已发送开启指令，等待关闭
  VIBRATE_TRIGGER    // 扳机键震动状态（单独管理）
};

// 核心：通过函数返回延迟初始化的全局对象引用（保留.语法）
inline XboxSeriesXControllerESP32_asukiaaa::Core& getXboxController() {
  // 静态局部对象：第一次调用时才初始化（此时已执行initPreferencesManager，能读最新MAC）
  static XboxSeriesXControllerESP32_asukiaaa::Core instance(getPrefBluetoothMacAddress().c_str());
  return instance;
}

// 全局别名（让main中仍可直接用xboxController.xxx，无需改代码）
#define xboxController getXboxController()

// 其他全局变量
static XboxSeriesXHIDReportBuilder_asukiaaa::ReportBase repo;
static bool wasConnected = false;          
static VibrateState vibrateState = VIBRATE_OFF;
static unsigned long vibrateStartMs = 0;   
static unsigned long long xbox_vibrate_duration = 0;

/************ 外部函数声明 *************/
extern void processControllerData(const XboxControllerNotificationParser& data);

/************ 核心函数实现 *************/
/**
 * 初始化Xbox手柄控制器（关键：触发对象初始化，读取最新MAC）
 */
inline void xboxControllerInit() {
  // 调用getXboxController()触发对象初始化（此时已执行initPreferencesManager）
  getXboxController().begin();  
  vibrateState = VIBRATE_OFF;
}

/**
 * 非阻塞震动状态更新
 */
inline void updateXboxVibration() {
  unsigned long currentMs = millis();
  if (vibrateState == VIBRATE_STARTED || vibrateState == VIBRATE_TRIGGER) {
    if (currentMs - vibrateStartMs >= xbox_vibrate_duration) {
      repo.v.power.center = 0;
      repo.v.power.shake = 0;
      xboxController.writeHIDReport(repo); // 仍用.语法
      vibrateState = VIBRATE_OFF;
    }
  }
}

/**
 * 按键震动（非阻塞版本）
 */
inline void XboxKeyVibration(uint8_t power = 20, unsigned long duration = 200) {
  power = constrain(power, 0, 100);
  duration = constrain(duration, 50, 2000);
  
  xbox_vibrate_duration = duration;

  if (vibrateState != VIBRATE_OFF) {
    repo.v.power.center = 0;
    repo.v.power.shake = 0;
    xboxController.writeHIDReport(repo); // 仍用.语法
  }
  
  repo.setAllOff();
  repo.v.select.center = true;
  repo.v.select.left = true;
  repo.v.select.right = true;
  repo.v.select.shake = true;
  repo.v.power.center = power;
  repo.v.power.shake = power;
  repo.v.timeActive = 10;
  xboxController.writeHIDReport(repo); // 仍用.语法
  
  vibrateState = VIBRATE_STARTED;
  vibrateStartMs = millis();
}

/**
 * 扳机键震动
 */
inline void XboxtrigRTVibration(unsigned long duration = 300) {
  static uint16_t TrigMax = XboxControllerNotificationParser::maxTrig;
  // 核心：仍用.语法访问xboxNotif.trigRT，无需改main中代码
  uint8_t power = (uint8_t)((float)xboxController.xboxNotif.trigRT / TrigMax * 100) * 0.5;
  
  xbox_vibrate_duration = duration;

  if (power == 0) {
    repo.v.power.center = 0;
    repo.v.power.shake = 0;
    xboxController.writeHIDReport(repo); // 仍用.语法
    vibrateState = VIBRATE_OFF;
    return;
  }
  
  repo.setAllOff();
  repo.v.select.center = true;
  repo.v.select.left = true;
  repo.v.select.right = true;
  repo.v.select.shake = true;
  repo.v.power.center = power;
  repo.v.power.shake = power;
  repo.v.timeActive = 10;
  xboxController.writeHIDReport(repo); // 仍用.语法
  
  vibrateState = VIBRATE_TRIGGER;
  vibrateStartMs = millis();
}

/**
 * 处理Xbox手柄通知
 */
inline void process_xbox_notif() {
  xboxController.onLoop(); // 仍用.语法
  if (xboxController.isConnected() && !xboxController.isWaitingForFirstNotification()) { // 仍用.语法
    if (!wasConnected) {
      XboxKeyVibration(100,1000);
      startLEDBlink(CRGB::Green, 50, 3);
      wasConnected = true;
    }
    processControllerData(xboxController.xboxNotif); // 仍用.语法访问xboxNotif
  } else {
    if (wasConnected) {
      XboxKeyVibration(80);
      wasConnected = false;
    }
  }
}

#endif  // XBOX_BLUETOOTH_H