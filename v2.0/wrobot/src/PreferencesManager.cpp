// 引入头文件
#include "PreferencesManager.h"

// 1. 关键：定义全局唯一的 prefManager 对象（对应头文件的 extern 声明）
Preferences prefManager;

// 2. 实现初始化函数（初始化全局对象）
void initPreferencesManager() {
  // 打开命名空间（读写模式），初始化全局 prefManager
  bool initSuccess = prefManager.begin(PREFERENCES_NAMESPACE, false);
  if (initSuccess) {
    // Serial.println("Preferences 初始化成功（命名空间：" + String(PREFERENCES_NAMESPACE) + "）");
  } else {
    Serial.println("Preferences 初始化失败！");
  }
}

// 3. 实现读取函数（使用全局 prefManager）
String getPrefBluetoothMacAddress() {
  // 必须确保 prefManager 已 begin（通过 initPreferencesManager()）
  String macAddr = prefManager.getString(PREF_MAC_ADDRESS_KEY, DEFAULT_BLUETOOTH_MAC);
  return macAddr;
}

// 4. 实现写入函数（使用全局 prefManager）
void setPrefBluetoothMacAddress(String macAddr) {
  // 写入前检查是否已 begin（可选，增加鲁棒性）
  prefManager.putString(PREF_MAC_ADDRESS_KEY, macAddr);
}

// 5. 实现重启函数
void restartDevice() {
  Serial.println("设备将在 100ms 后重启...");
  delay(100);
  ESP.restart();
}