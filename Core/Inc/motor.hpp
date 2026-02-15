#pragma once
#include "pid.hpp"
#include <cstdint>

// 定义电机类型参数
namespace MotorParam {
    const float M3508_REDUCTION_RATIO = 3591.0f / 187.0f; // ~19.2
    const float GM6020_MAX_VOLTAGE = 30000.0f; // 假设电压控制模式
    const float ECD_RANGE = 8192.0f;
}

class Motor {
public:
    enum Type { M3508, GM6020 };

    Motor(Type type,int8_t inverse) : type_(type) ,inverse(inverse){}

    // 更新电机反馈数据（从CAN回调中调用）
    // raw_ecd: 0-8191
    // raw_speed_rpm: 转速
    void updateFeedback(uint16_t raw_ecd, int16_t raw_speed_rpm) {
        // 1. 处理多圈角度 (Continuous Angle)
        int diff = raw_ecd - last_raw_ecd_;
        if (diff > 4096)        circle_count_--;
        else if (diff < -4096)  circle_count_++;
        
        last_raw_ecd_ = raw_ecd;
        
        // 计算连续的总角度（度）
        float angle_deg = (raw_ecd + circle_count_ * 8192.0f) / 8192.0f * 360.0f;
        
        // 减去零点偏移
        float offset_deg = (float)offset_ecd_ / 8192.0f * 360.0f;
        angle_deg -= offset_deg;
        angle_deg=inverse*angle_deg;
        
        // 对于M3508，如果需要输出轴角度，要除以减速比
        if (type_ == M3508) {
            total_angle_ = angle_deg / MotorParam::M3508_REDUCTION_RATIO;//TODO，核验是否需要除以减速比
            current_speed_ =inverse* raw_speed_rpm / MotorParam::M3508_REDUCTION_RATIO; 
        } else {
            total_angle_ = angle_deg;
            
            current_speed_ =inverse* raw_speed_rpm;
        }
    }

    float getAngle() const { return total_angle_; }
    float getSpeed() const { return current_speed_; }
    uint16_t getRawEcd() const { return last_raw_ecd_; }
    Type getType() const { return type_; }

    // 设置零点偏移值（也就是轮子摆正时读到的 ecd 值）
    void setOffset(uint16_t offset) {
        offset_ecd_ = offset;
    }

private:
    Type type_;
    uint16_t last_raw_ecd_ = 0;
    uint16_t offset_ecd_ = 0; // 零点偏移
    int32_t circle_count_ = 0;
    float total_angle_ = 0.0f;  // 连续角度
    float current_speed_ = 0.0f; // RPM
    int8_t inverse;//电机正反装
};
