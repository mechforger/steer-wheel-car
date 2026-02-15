#include "update_feedback.hpp"
#include "can_interface.h"
#include "chasis.hpp"
#include "fdcan.h"
#include "motor.hpp"
#include <stdint.h>
float target_vx, target_vy, target_omega;
uint16_t steer_raw_ecd[4];
float steer_angles_deg[4];
extern Chassis chassis;
float drive_wheel_speeds[4];
float target_rpm[4];
Motor yaw_motor(Motor::GM6020,1); // yaw电机


void updateDriveWheelSpeeds() {
  for (int i = 0; i < 4; i++) {
    drive_wheel_speeds[i] = chassis.getModule(i).getDriveMotor().getSpeed();
  }
}

void driveYawFeedback(const FDCAN_RxHeaderTypeDef *header,
                      const uint8_t *payload) {
  // FDCAN1共有4个行进轮电调反馈，1个yaw6020电机反馈。电调反馈ID：0x201~0x204，6020电机反馈ID：0x205
  // 解析行进轮电调反馈
  if (header->Identifier >= 0x201 && header->Identifier <= 0x204) {
    uint8_t module_idx = (uint8_t)(header->Identifier - 0x201);
    uint16_t ecd = (uint16_t)(payload[0] << 8 | payload[1]);
    int16_t rpm = (int16_t)(payload[2] << 8 | payload[3]);
    chassis.updateFeedback(module_idx, true, ecd, rpm);
    updateDriveWheelSpeeds();
    chassis.getTargetRpms(target_rpm);
  }
  // 解析yaw6020电机反馈
  else if (header->Identifier == 0x205) {
    uint16_t ecd = (uint16_t)(payload[0] << 8 | payload[1]);
    int16_t rpm = (int16_t)(payload[2] << 8 | payload[3]);
    yaw_motor.updateFeedback(ecd, rpm);
  }
}
void updateSteerRawEcd() {
  for (int i = 0; i < 4; i++) {
    steer_raw_ecd[i] = chassis.getModule(i).getSteerMotor().getRawEcd();
    steer_angles_deg[i] = chassis.getModule(i).getSteerMotor().getAngle();
  }
}

void steerFeedback(const FDCAN_RxHeaderTypeDef *header,
                   const uint8_t *payload) {
  // FDCAN2共有4个舵向轮电机反馈，ID：0x205~0x208
  if (header->Identifier >= 0x205 && header->Identifier <= 0x208) {
    uint8_t module_idx = (uint8_t)(header->Identifier - 0x205);
    uint16_t ecd = (uint16_t)(payload[0] << 8 | payload[1]);
    int16_t rpm = (int16_t)(payload[2] << 8 | payload[3]);
    chassis.updateFeedback(module_idx, false, ecd, rpm);
    updateSteerRawEcd();
  }
}
int16_t yaw_current;
void remoteFeedback(const FDCAN_RxHeaderTypeDef *header,
                    const uint8_t *payload) {
  // FDCAN3接收云台板发来的目标vx,vy,w,yaw_current，ID：0x0000
  extern bool flag;
  if (header->Identifier == 0x0000) {
    flag=1;
    target_vx = *((float *)&payload[0]);
    target_vy = *((float *)&payload[4]);
    target_omega = *((float *)&payload[8]);}
  if (header->Identifier == 0x2FF) {
    flag=1;
    yaw_current = *((int16_t *)&payload[0]);

  }

  }
