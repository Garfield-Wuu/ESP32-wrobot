#include "SerialParser.h"  // 仅包含自己的头文件，无需 main.h
#include "PreferencesManager.h"  // 包含设备配置相关功能

// -------------------------- 全局变量定义--------------------------
char serial_buf[32];  // 存储串口接收数据
uint8_t buf_idx = 0;  // 缓冲区索引

// -------------------------- 串口接收处理函数--------------------------
void serialReceiveProcess() {
  while (Serial.available()) {
    char c = Serial.read();
    // 支持两种结束符：回车/换行 或 分号
    if (c == '\n' || c == '\r' || c == ';') {
      serial_buf[buf_idx] = '\0';  // 字符串终止
      // 判断是哪种指令格式
      if (strchr(serial_buf, '=') != NULL) {
        parseSingleParam(serial_buf); // 处理原格式指令
      } else if (strstr(serial_buf, "MODE:") != NULL) {
        parseSetRobotMode(serial_buf); // 通过串口设置小车模式
      } else if (strstr(serial_buf, "S1:") != NULL && strstr(serial_buf, "S2:") != NULL) {
        parseServoAngleCommand(serial_buf); // 处理舵机角度控制指令 S1:90,S2:90;
      } else if (strstr(serial_buf, "DX:") != NULL && strstr(serial_buf, "DY:") != NULL) {
        parseCameraDeviationCommand(serial_buf); // 处理摄像头偏差控制指令 DX:90,DY:45;
      } else if (buf_idx > 0) {
        // Serial.println("指令格式错误！请使用正确格式");
      }
      buf_idx = 0;                 // 重置缓冲区索引
    } else if (buf_idx < 31) {     // 防止缓冲区溢出
      serial_buf[buf_idx++] = c;   // 存入缓冲区
    }
  }
}

// 添加舵机指令解析函数
void parseServoAngleCommand(char* cmd) {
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

  // 舵机控制函数
  setServoAngles(angle1, angle2);
 
}
void parseCameraDeviationCommand(char* cmd) {
  char* dxPtr = strstr(cmd, "DX:");
  char* dyPtr = strstr(cmd, "DY:");
  
  // 检查指令格式是否正确
  if (dxPtr == NULL || dyPtr == NULL) {
    Serial.println("摄像头指令格式错误！请使用\"DX:角度,DY:角度;\"格式（例如\"DX:90,DY:45;\"）");
    return;
  }

  // 转换为角度数值（跳过"S1:"和"S2:"字符）
  int dx = atoi(dxPtr + 3);  // "DX:"占3个字符，跳过它们取数值
  int dy = atoi(dyPtr + 3);  // "DY:"占3个字符，跳过它们取数值

  // 控制摄像头上下左右
  kick_ball_main(dx, dy);

}

// 添加踢球模式设置函数
void parseSetRobotMode(char* cmd) {
  char* modestr = strstr(cmd, "MODE:");
  if (modestr == NULL) {
    Serial.println("小车模式指令格式错误！请使用\"MODE:模式;\"格式（例如\"MODE:1\"）");
    return;
  }
  int mode_id = atoi(modestr + 5);  // "MODE:"占5个字符，跳过它们取数值
  setRobotMode(mode_id);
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

  } else if (strcmp(param_name, "pid_trace_joyx_p") == 0) {
    pid_trace_joyx.P = param_val;
  } else if (strcmp(param_name, "pid_trace_joyx_d") == 0) {
    pid_trace_joyx.D = param_val;

  } else if (strcmp(param_name, "pid_trace_joyy_p") == 0) {
    pid_trace_joyy.P = param_val;
  } else if (strcmp(param_name, "pid_trace_joyy_d") == 0) {
    pid_trace_joyy.D = param_val;

  } else if (strcmp(param_name, "pid_yaw_align_p") == 0) {
    pid_yaw_align.P = param_val;
  } else if (strcmp(param_name, "pid_yaw_align_d") == 0) {
    pid_yaw_align.D = param_val;
  

  } else if (strcmp(param_name, "pid_cam_p") == 0) {
    pid_cam_p = param_val;
  } else if (strcmp(param_name, "pid_cam_d") == 0) {
    pid_cam_d = param_val;

  } else if (strcmp(param_name, "place_ball_s2") == 0) {
    place_ball_s2 = param_val;
  } else if (strcmp(param_name, "place_kick_ball_dy") == 0) {
    place_kick_ball_dy = param_val;

  } else if (strcmp(param_name, "chase_ball_s2") == 0) {
    chase_ball_s2 = param_val;
  } else if (strcmp(param_name, "run_kick_ball_dy") == 0) {
    run_kick_ball_dy = param_val;
  } else if (strcmp(param_name, "ob_ball_dy") == 0) {
    ob_ball_dy = param_val;
  } else if (strcmp(param_name, "ready_kick_angel") == 0) {
    ready_kick_angel = param_val;
  } else if (strcmp(param_name, "ready_leg_height_base") == 0) {
    ready_leg_height_base = param_val;
  } else if (strcmp(param_name, "yaw_align_threshold") == 0) {
    yaw_align_threshold = param_val;

  } else if (strcmp(param_name, "kick_back_s2") == 0) {
    kick_back_s2 = param_val;
  } else if (strcmp(param_name, "yaw_error_coff") == 0) {
    yaw_error_coff = param_val;


  } else if (strcmp(param_name, "kick_over_count_max") == 0) {
    kick_over_count_max = param_val;

  } else if (strcmp(param_name, "leg_height_base") == 0) {
    leg_height_base = param_val;


  } else if (strcmp(param_name, "pitch_adjust") == 0) {
    pitch_adjust = param_val;

  } else if (strcmp(param_name, "wrobot_height") == 0) {
    wrobot_height = param_val;


  // } else if (strcmp(param_name, "step_joyx") == 0) {
  //   step_joyx = param_val;
  // } else if (strcmp(param_name, "step_duration") == 0) {
  //   step_duration = param_val;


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