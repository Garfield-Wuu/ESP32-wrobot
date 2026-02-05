#ifndef SERIAL_PARSER_H
#define SERIAL_PARSER_H

#include <Arduino.h>
#include <SimpleFOC.h>  // 包含 PIDController 类的定义
#include <FastLED.h>    // 包含 CRGB 类（如果用到 LED 相关）

// -------------------------- 全局对象声明（与 main.cpp 中定义一致）--------------------------
// 这些对象在 main.cpp 中定义，此处用 extern 声明供 SerialParser 访问

extern PIDController pid_speed;

extern float zaccel_threshold;
extern float dragon_joyx_factor;


extern PIDController pid_trace_joyx;
extern PIDController pid_trace_joyy;
extern PIDController pid_yaw_align;
extern float pid_cam_p;
extern float pid_cam_d;

extern int wrobot_height; 

extern int chase_ball_s2; 
extern int kick_back_s2; 
extern int ob_ball_dy; 
extern int place_ball_s2; 
extern int place_kick_ball_dy; 
extern int run_kick_ball_dy; 
extern int kick_over_count_max; 
extern int yaw_align_threshold; 

extern int ready_kick_angel; 
extern int ready_leg_height_base; 
extern float yaw_error_coff; 


extern float leg_height_base; 

extern float pitch_adjust;


// extern float obstacle_pitch;
// extern int servo_up_height;
// extern int servo_down_height;
// extern float motor_target;  

extern float mid_obstacle_pitch ;
extern int mid_servo_up_height;
extern int mid_servo_down_height; 
extern float mid_motor_target;

extern float high_obstacle_pitch;
extern int high_servo_up_height;
extern int high_servo_down_height; 
extern float high_motor_target;

// extern int step_joyx;
// extern int step_duration;

extern char serial_buf[32];
extern uint8_t buf_idx;

// -------------------------- 函数声明 --------------------------
void serialReceiveProcess();
void parseSingleParam(char* cmd);

// 舵机控制函数声明
void parseServoAngleCommand(char* cmd);
void parseCameraDeviationCommand(char* cmd);

// 踢球相关函数声明
void setRobotMode(int mode_id);
void parseSetRobotMode(char* cmd);

void kick_ball_loop();
void SetKickMode(String mode);
void kick_ball_main(int dx, int dy);

void kick_ball_core();
void ready_kick_ball();

void chase_ball(int dy);
void align_yaw_zero();

void joyx_aim_ball(int dx);
void cam_aim_ball(int dy);

void setCarmeraFixServoAngles(int servo_angle);
void setFrontierServoAngles(int servo_angle);

void setServoAngles(int s1, int s2);

void cancel_kick_mode();

void SerialToMaixcam(String cat, String str);

#endif // SERIAL_PARSER_H