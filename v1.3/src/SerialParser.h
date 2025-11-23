#ifndef SERIAL_PARSER_H
#define SERIAL_PARSER_H

#include <Arduino.h>
#include <SimpleFOC.h>  // 包含 PIDController 类的定义
#include <FastLED.h>    // 包含 CRGB 类（如果用到 LED 相关）

// -------------------------- 全局对象声明（与 main.cpp 中定义一致）--------------------------
// 这些对象在 main.cpp 中定义，此处用 extern 声明供 SerialParser 访问
extern PIDController pid_super_balance;
extern float zaccel_threshold;

// 串口缓冲区全局变量（定义在 SerialParser.cpp 中）
extern char serial_buf[32];
extern uint8_t buf_idx;

// -------------------------- 函数声明 --------------------------
void serialReceiveProcess();
void parseSingleParam(char* cmd);

#endif // SERIAL_PARSER_H