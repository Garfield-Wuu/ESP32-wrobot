#include "SerialParser.h"  // 仅包含自己的头文件，无需 main.h
#include "PreferencesManager.h"  // 包含设备配置相关功能

// -------------------------- 全局变量定义--------------------------
char serial_buf[32];  // 存储串口接收数据
uint8_t buf_idx = 0;  // 缓冲区索引

// -------------------------- 串口接收处理函数--------------------------
// 修改 serialReceiveProcess 函数以支持两种结束符
void serialReceiveProcess() {
  while (Serial.available()) {
    char c = Serial.read();
    // 支持两种结束符：回车/换行 或 分号
    if (c == '\n' || c == '\r' || c == ';') {
      serial_buf[buf_idx] = '\0';  // 字符串终止
      // 判断是哪种指令格式
      if (strchr(serial_buf, '=') != NULL) {
        parseSingleParam(serial_buf); // 处理原格式指令
      } else if (strstr(serial_buf, "S1:") != NULL && strstr(serial_buf, "S2:") != NULL) {
        parseServoCommand(serial_buf); // 处理舵机指令
      } else if (buf_idx > 0) {
        Serial.println("指令格式错误！请使用正确格式");
      }
      buf_idx = 0;                 // 重置缓冲区索引
    } else if (buf_idx < 31) {     // 防止缓冲区溢出
      serial_buf[buf_idx++] = c;   // 存入缓冲区
    }
  }
}

// 添加舵机指令解析函数
void parseServoCommand(char* cmd) {
  char* s1Ptr = strstr(cmd, "S1:");
  char* s2Ptr = strstr(cmd, "S2:");

  // 检查指令格式是否正确
  if (s1Ptr == NULL || s2Ptr == NULL) {
    Serial.println("舵机指令格式错误！请使用\"S1:角度,S2:角度;\"格式（例如\"S1:90,S2:45;\"）");
    return;
  }

  // 转换为角度数值（跳过"S1:"和"S2:"字符）
  int angle1 = atoi(s1Ptr + 3);  // "S1:"占3个字符，跳过它们取数值
  int angle2 = atoi(s2Ptr + 3);  // "S2:"占3个字符，跳过它们取数值

  // 调用main.cpp中的舵机控制函数
  // Serial.println("angle1:" + String(angle1) + ", angle2:" + String(angle2));
  setServoAngles(angle1, angle2);
}


// -------------------------- 参数解析函数（原逻辑不变）--------------------------
void parseSingleParam(char* cmd) {
  char* eq_pos = strchr(cmd, '=');  // 找到等号位置
  if (eq_pos == NULL) {             // 无等号则忽略
    Serial.println("格式错误！需含\"=\"");
    return;
  }
  *eq_pos = '\0';  // 分割参数名与数值（cmd=参数名，eq_pos+1=数值）
  char* param_name = cmd;
  float param_val = atof(eq_pos + 1);  // 转为浮点值

  // 匹配参数名并赋值（访问全局对象，已在 SerialParser.h 中声明）
  if (strcmp(param_name, "kp") == 0) {
    pid_speed.P = param_val;
  } else if (strcmp(param_name, "ki") == 0) {
    pid_speed.I = param_val;
  } else if (strcmp(param_name, "kd") == 0) {
    pid_speed.D = param_val;

  } else if (strcmp(param_name, "zaccel_threshold") == 0) {
    zaccel_threshold = param_val;

  } else if (strcmp(param_name, "dragon_joyx_factor") == 0) {
    dragon_joyx_factor = param_val;

  // } else if (strcmp(param_name, "go_shrink_v") == 0) {
  //   go_shrink_v = param_val;
  // } else if (strcmp(param_name, "servo_up_height") == 0) {
  //   servo_up_height = param_val;
  // } else if (strcmp(param_name, "servo_down_height") == 0) {
  //   servo_down_height = param_val;
  // } else if (strcmp(param_name, "servo_down_count_max") == 0) {
  //   servo_down_count_max = param_val;


  } else if (strcmp(param_name, "mid_obstacle_pitch") == 0) {
    mid_obstacle_pitch = param_val;
  } else if (strcmp(param_name, "mid_servo_up_height") == 0) {
    mid_servo_up_height = param_val;
  } else if (strcmp(param_name, "mid_servo_down_height") == 0) {
    mid_servo_down_height = param_val;
  } else if (strcmp(param_name, "mid_motor_target") == 0) {
    mid_motor_target = param_val;

  } else if (strcmp(param_name, "high_obstacle_pitch") == 0) {
    high_obstacle_pitch = param_val;
  } else if (strcmp(param_name, "high_servo_up_height") == 0) {
    high_servo_up_height = param_val;
  } else if (strcmp(param_name, "high_servo_down_height") == 0) {
    high_servo_down_height = param_val;
  } else if (strcmp(param_name, "high_motor_target") == 0) {
    high_motor_target = param_val;

  } else if (strcmp(param_name, "servo1_joyx_factor") == 0) {
    servo1_joyx_factor = param_val;

  } else if (strcmp(param_name, "servo2_joyy_factor") == 0) {
    servo2_joyy_factor = param_val;

  } else if (strcmp(param_name, "mac") == 0) {
    // 1. 获取传入的 MAC 字符串（注意：eq_pos+1 是字符串，不能用 atof 转浮点）
    String newMac = String(eq_pos + 1);
    
    // 2. 调用全局函数写入（而非直接操作 prefManager）
    setPrefBluetoothMacAddress(newMac);
    
    // 3. 立即读取验证（调用全局函数）
    String readMac = getPrefBluetoothMacAddress();
    
    // 4. 串口输出结果（判断是否真的写入成功）
    Serial.println("尝试写入 MAC：" + newMac);
    if (readMac.equals(newMac)) {
      Serial.println("MAC 写入成功！当前配置：" + readMac);
    } else {
      Serial.println(" MAC 写入失败！当前配置：" + readMac);
    }
    
    restartDevice();
    return;  // 跳过后面的浮点参数反馈
  } 
  // -------------------------- 处理 show_mac 指令 --------------------------
  else if (strcmp(param_name, "show_mac") == 0) {
    String macAddr = getPrefBluetoothMacAddress();
    Serial.println("🔍 读取到蓝牙 MAC：" + macAddr);

  } else {
    Serial.println("参数名错误！");
    return;
  }

  // 反馈更新结果
  Serial.printf("更新成功：%s=%.2f\n", param_name, param_val);
}