#pragma once
#include "swerve_module.hpp"
#include <cmath>
#include <vector>

class Chassis {
public:
  // 构造函数，初始化4个模组
  // module_params: PID参数
  // width, length: 轮距和轴距 (米)
  Chassis(float width, float length, PID_Config drive_pid,
          PID_Config steer_angle_pid, PID_Config steer_speed_pid)
      : R_(sqrt(pow(width / 2, 2) + pow(length / 2, 2))) {

    for (int i = 0; i < 4; i++) {
      modules_.emplace_back(drive_pid, steer_angle_pid, steer_speed_pid);
    }

    // 预计算轮子位置相对于中心的角度（假设矩形底盘，LF, RF, LB, RB）
    // 这里简化处理，直接在解算中用向量法
    wheel_pos_x_ = {width / 2, width / 2, -width / 2, -width / 2};
    wheel_pos_y_ = {length / 2, -length / 2, length / 2, -length / 2};
  }

  // 接收CAN反馈
  void updateFeedback(int module_idx, bool is_drive, uint16_t ecd,
                      int16_t rpm) {
    if (module_idx >= 0 && module_idx < 4) {
      modules_[module_idx].updateFeedback(is_drive, ecd, rpm);
    }
  }

  // 运动学解算
  // vx, vy: m/s
  // omega: rad/s (逆时针为正)
  void drive(float vx, float vy, float omega) {
    // float max_wheel_speed = 0.0f;
    float target_speeds[4];
    float target_angles[4];
    float target_rpms[4];
    for (int i = 0; i < 4; i++) {
      // 标准Swerve运动学公式
      // V_wheel = V_trans + Omega x R
      float v_x_wheel = vx - omega * wheel_pos_y_[i];
      float v_y_wheel = vy + omega * wheel_pos_x_[i];

      target_speeds[i] = sqrt(v_x_wheel * v_x_wheel + v_y_wheel * v_y_wheel);
      target_rpms[i] =
          target_speeds[i] * 60.0f / (2.0f * PI * 0.04f); // 假设轮径0.1m
      // 计算目标角度 (atan2返回 -pi 到 pi)
      float angle_rad = atan2(v_y_wheel, v_x_wheel);
      target_angles[i] = angle_rad * 180.0f / PI; // 转为度

      // 保存RPM供调试
      last_target_rpms_[i] = target_rpms[i];

      // 转换到 0-360 或其他坐标系，这里atan2出来的就是标准笛卡尔坐标系
      // 假设电机0度是X轴正方向
    }

    // 执行控制
    for (int i = 0; i < 4; i++) {
      // M3508 需要 RPM，假设轮径转换在外部或此处做
      // 假设 target_speeds[i] 已经是 RPM (需要根据轮径转换: v = rpm * 2pi*r /
      // 60) 这里为了演示，直接传值
      modules_[i].setTarget(pow(-1,i) * target_rpms[i], target_angles[i]);
    }
  }

  // 获取CAN发送数据
  void getOutputs(int16_t *drive_cmds, int16_t *steer_cmds) {
    for (int i = 0; i < 4; i++) {
      drive_cmds[i] = modules_[i].getDriveOutput();
      steer_cmds[i] = -modules_[i].getSteerOutput();
    }
  }

  // 接口：获取模组引用，以便查看内部电机数据
  SwerveModule &getModule(int index) {
    // 防止越界，虽然通常调用者应保证 0-3
    if (index < 0)
      index = 0;
    if (index >= (int)modules_.size())
      index = modules_.size() - 1;
    return modules_[index];
  }

  const SwerveModule &getModule(int index) const {
    // 防止越界，虽然通常调用者应保证 0-3
    if (index < 0)
      index = 0;
    if (index >= (int)modules_.size())
      index = modules_.size() - 1;
    return modules_[index];
  }

  // 获取目标RPM数据用于调试
  void getTargetRpms(float* rpms) {
    if(rpms == nullptr) return;
    for(int i=0; i<4; i++) {
        rpms[i] = last_target_rpms_[i];
    }
  }

private:
  std::vector<SwerveModule> modules_;
  std::vector<float> wheel_pos_x_;
  std::vector<float> wheel_pos_y_;
  float R_; // 对角线半径
  std::vector<float> last_target_rpms_{0, 0, 0, 0};
};