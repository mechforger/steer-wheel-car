#include "move_Task.hpp"
#include "can_interface.h"
#include "chasis.hpp"
#include "fdcan.h"
#include "pid.hpp"
#include <sys/types.h>
extern Chassis chassis;
PID_Config follow_pid_cfg = {
    PID_POSITION, 5.0f, 0.1f, 0.0f, // Kp, Ki, Kd
    10.0f,                          // max_out
    5.0f,                           // max_iout
};
PID follow_pid = PID(follow_pid_cfg);
float relative_angle_deg;

void Init_steer_raw_ecd(uint16_t ecd0, uint16_t ecd1, uint16_t ecd2,
                        uint16_t ecd3) {
  chassis.getModule(0).getSteerMotor().setOffset(ecd0);
  chassis.getModule(1).getSteerMotor().setOffset(ecd1);
  chassis.getModule(2).getSteerMotor().setOffset(ecd2);
  chassis.getModule(3).getSteerMotor().setOffset(ecd3);
}

void move_chassis() {
  extern float target_vx, target_vy, target_omega;

  extern Motor yaw_motor;
  // 2. 获取Yaw电机相对角度 (直接从CAN1读取Yaw电机反馈)
  // 假设 yaw_motor_info.angle_deg 是 0~360度
  // 假设 OFFSET_ANGLE 是云台和底盘对齐时的角度
  relative_angle_deg =
      fmodf((yaw_motor.getRawEcd() - OFFSET_ANGLE) / 8192.0f * 360.0f, 90.0f);

  // 转换为弧度
  float relative_angle_rad = relative_angle_deg * (PI / 180.0f);

  // --- 第二步：计算跟随旋转速度 (Vw) ---
  // 我们希望 relative_angle_deg 变为 0
  // 使用一个简单的PID，输入是角度差，输出是底盘自转速度(w)
  // 注意符号：如果云台向左转(角度变大)，底盘也要向左转去追

  float chassis_vw = follow_pid.update(0.0f, relative_angle_deg);

  // --- 第三步：坐标系转换 (运动分解) ---
  // 遥控器输入是基于“云台坐标系”的，我们需要把它转换到“底盘坐标系”
  // 旋转公式：
  // Vx_chassis = Vx_gimbal * cos(theta) + Vy_gimbal * sin(theta)
  // Vy_chassis = -Vx_gimbal * sin(theta) + Vy_gimbal * cos(theta)
  // 注意：这里的theta为云台相对底盘转动的角度(逆时针为正)，通常取
  // relative_angle_rad

  float cos_a = cos(relative_angle_rad);
  float sin_a = sin(relative_angle_rad);

  float chassis_vx = target_vx * cos_a + target_vy * sin_a;
  float chassis_vy = -target_vx * sin_a + target_vy * cos_a;

  // --- 第四步：发送给舵轮解算 ---

  chassis.drive(chassis_vx, chassis_vy,
                target_omega == 0 ? chassis_vw : target_omega);

  static int16_t drive_currents[4];
  static int16_t steer_currents[4];
  chassis.getOutputs(drive_currents, steer_currents);
  // CAN_Interface_SendMotorCurrents(&hfdcan1, 0x200, drive_currents,
  //                                 4); // 行进轮电机
  // CAN_Interface_SendMotorCurrents(&hfdcan2, 0x1FF, steer_currents,
  //                                 4); // 舵向轮电机
}