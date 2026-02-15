#pragma once
#include "motor.hpp"
#include <cmath>

#define PI 3.1415926535f

class SwerveModule {
public:
    // 构造函数初始化PID参数
    SwerveModule(PID_Config drive_speed_pid, PID_Config steer_angle_pid, PID_Config steer_speed_pid)
        : drive_motor_(Motor::M3508,1), steer_motor_(Motor::GM6020,-1),
          drive_pid_(drive_speed_pid), 
          steer_angle_pid_(steer_angle_pid), 
          steer_speed_pid_(steer_speed_pid) {}

    // 更新反馈数据
    void updateFeedback(bool is_drive, uint16_t ecd, int16_t rpm) {
        if (is_drive) drive_motor_.updateFeedback(ecd, rpm);
        else          steer_motor_.updateFeedback(ecd, rpm);
    }

    // 设置目标状态（由底盘解算调用）
    // target_speed: 目标线速度
    // target_angle_deg: 目标朝向（度）
    void setTarget(float target_speed, float target_angle_deg) {
        
        // --- 1. 优弧逻辑 (Closest Angle Optimization) ---
        
        float current_angle = steer_motor_.getAngle();
        
        // 将目标角度调整到与当前角度最近的周期内 (例如当前是720，目标是10，则目标变为730)
        float delta_angle = fmod(target_angle_deg - current_angle, 360.0f);
        if (delta_angle > 180.0f) delta_angle -= 360.0f;
        if (delta_angle < -180.0f) delta_angle += 360.0f;
        
        float optimized_target_angle = current_angle + delta_angle;
        float optimized_speed = target_speed;

        // 如果误差超过90度，则无需旋转180度，而是反转行进电机
        if (std::abs(delta_angle) > 90.0f) {
            if (delta_angle > 0) optimized_target_angle -= 180.0f;
            else                 optimized_target_angle += 180.0f;
            
            optimized_speed = -target_speed; // 速度取反
        }

        // --- 2. PID 计算 ---

        // A. 舵向电机双闭环控制
        // 外环：位置环
        float steer_speed_ref = steer_angle_pid_.update(optimized_target_angle, current_angle);
        // 内环：速度环
        steer_output_current_ = steer_speed_pid_.update(steer_speed_ref, steer_motor_.getSpeed());

        // B. 行进电机单环控制
        // 速度环
        drive_output_current_ = drive_pid_.update(optimized_speed, drive_motor_.getSpeed());
    }

    // 获取需要发送给电机的控制量
    int16_t getDriveOutput() const { return (int16_t)drive_output_current_; }
    int16_t getSteerOutput() const { return (int16_t)steer_output_current_; }

    const Motor& getDriveMotor() const { return drive_motor_; }
    const Motor& getSteerMotor() const { return steer_motor_; }
    Motor& getDriveMotor() { return drive_motor_; }
    Motor& getSteerMotor() { return steer_motor_; }

    void setTargetNoOptimize(float target_speed, float target_angle_deg) {
            float current_angle = steer_motor_.getAngle();
            float optimized_target_angle = target_angle_deg;
            float optimized_speed = target_speed;
    
            // no optimization logic
            // B. 舵向电机双闭环控制
            // 外环：位置环
            float steer_speed_ref = steer_angle_pid_.update(optimized_target_angle, current_angle);
            // 内环：速度环
            steer_output_current_ = steer_speed_pid_.update(steer_speed_ref, steer_motor_.getSpeed());
    
            // A. 行进电机单环控制
            // 速度环
            drive_output_current_ = drive_pid_.update(optimized_speed, drive_motor_.getSpeed());
    }

private:
    Motor drive_motor_;
    Motor steer_motor_;

    PID drive_pid_;         // 行进速度环
    PID steer_angle_pid_;   // 舵向角度环（外环）
    PID steer_speed_pid_;   // 舵向速度环（内环）

    float drive_output_current_ = 0;
    float steer_output_current_ = 0;
};
