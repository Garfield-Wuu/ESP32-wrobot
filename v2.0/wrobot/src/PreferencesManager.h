#ifndef PREFERENCES_MANAGER_H
#define PREFERENCES_MANAGER_H

#include <Arduino.h>
#include <Preferences.h>

// 1. 宏定义保持不变
#define PREF_MAC_ADDRESS_KEY "mac_address"
#define PREFERENCES_NAMESPACE "wrobot_esp32"
#define DEFAULT_BLUETOOTH_MAC "0a:27:12:5c:71:79"

// 2. 关键修改：extern 声明全局对象（不定义，只声明）
// 作用：告诉所有包含该头文件的文件，"prefManager" 在其他地方定义，全局唯一
extern Preferences prefManager;

// 3. 函数声明（去掉 inline，后续移到 .cpp 中实现，避免头文件冲突）
void initPreferencesManager();
String getPrefBluetoothMacAddress();
void setPrefBluetoothMacAddress(String macAddr);
void restartDevice();

#endif  // PREFERENCES_MANAGER_H