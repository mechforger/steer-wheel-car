#include "gimbal_task.hpp"
#include "fdcan.h"
#include "motor.hpp"
#include "pid.hpp"

Motor gimbal_yaw_motor(Motor::GM6020);
Motor gimbal_pitch_motor(Motor::GM6020);
extern float INS_angle[3];     // 欧拉角 单位 rad
extern float INS_WorldGyro[3]; // 世界系角速度 单位 rad/s
void update_pitch_feedback(const FDCAN_RxHeaderTypeDef *header,
                           const uint8_t *payload) {
  if (header->Identifier == 0x206) { // 0x206是Pitch电机的ID
    uint16_t raw_ecd = (payload[0] << 8) | payload[1];
    int16_t raw_speed_rpm = (payload[2] << 8) | payload[3];
    gimbal_pitch_motor.updateFeedback(raw_ecd, raw_speed_rpm);
  }
}
  PID_Config pitch_angle_cfg = {PID_POSITION, 1.0f,  0.0f,
                          0.0f,         500.0f, 0.0f}; // 外环输出速度
  PID_Config pitch_speed_cfg = {PID_POSITION, 80.0f,   10.0f, 0.0f,
                          25000.0f,     10000.0f}; // 内环输出电压/电流
  PID_Config yaw_angle_cfg = {PID_POSITION, 1.0f,  0.0f,
                          0.0f,         500.0f, 0.0f}; // 外环输出速度
  PID_Config yaw_speed_cfg = {PID_POSITION, 130.0f,   0.8f, 0.0f,
                          25000.0f,     10000.0f}; // 内环输出电压/电流
float gimbal_task(float pitch_target, float yaw_target) {

  static PID pitch_angle_pid_(pitch_angle_cfg);          // 角度环（外环）
  static PID pitch_speed_pid_(pitch_speed_cfg);          // 速度环（内环）
  static PID yaw_angle_pid_(yaw_angle_cfg);            // 角度环（外环）
  static PID yaw_speed_pid_(yaw_speed_cfg);            // 速度环（内环）
  // 1. 获取当前Pitch电机角度和速度
  float current_pitch_angle = gimbal_pitch_motor.getAngle();
  float current_pitch_speed = gimbal_pitch_motor.getSpeed();
  float current_yaw_angle = INS_angle[0] * 57.2958f;     // 转为度
  float current_yaw_speed = INS_WorldGyro[2] * 9.5493f; // 转为rpm
  // 2. 计算目标Pitch角度（假设pitch变量是目标角度）
  float target_pitch_angle = pitch_target+(current_pitch_angle>0?120.0f:-230.0f);
  float target_yaw_angle = yaw_target;

  // 处理Yaw轴角度过零突变（最短路径处理）
  float yaw_angle_error = target_yaw_angle - current_yaw_angle;
  while (yaw_angle_error > 180.0f) yaw_angle_error -= 360.0f;
  while (yaw_angle_error < -180.0f) yaw_angle_error += 360.0f;

  // 3. 外环：计算目标速度
  float target_pitch_speed =
      pitch_angle_pid_.update(target_pitch_angle, current_pitch_angle);
  // 将处理后的误差传入，Current设为0，使得 PID 内部 error = yaw_angle_error - 0
  float target_yaw_speed =
      yaw_angle_pid_.update(yaw_angle_error, 0.0f);
  // 4. 内环：计算输出电流/电压
  float pitch_output =
      pitch_speed_pid_.update(target_pitch_speed, current_pitch_speed);
  float yaw_output = yaw_speed_pid_.update(target_yaw_speed, current_yaw_speed);
  // 5. 发送控制命令到Pitch电机
  int16_t pitch_current_cmd = static_cast<int16_t>(pitch_output);
  // 构造CAN报文并发送
  uint8_t pitch_payload[8] = {0};
  //由于pitch电机的ID为2，电流命令在第3和第4字节
  pitch_payload[2] = (pitch_current_cmd >> 8) & 0xFF;
  pitch_payload[3] = pitch_current_cmd & 0xFF;
  CAN_Interface_SendStd(&hfdcan1, 0x1FF, pitch_payload, 8); // 0x1FF是6020电机的CAN ID
  return yaw_output; // 返回yaw电机电流
}