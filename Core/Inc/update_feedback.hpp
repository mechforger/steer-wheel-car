#pragma once

#include "fdcan.h"


#ifdef __cplusplus
extern "C" {
#endif
void driveYawFeedback(const FDCAN_RxHeaderTypeDef *header, const uint8_t *payload);
void steerFeedback(const FDCAN_RxHeaderTypeDef *header, const uint8_t *payload);
void remoteFeedback(const FDCAN_RxHeaderTypeDef *header, const uint8_t *payload);//云台板传来的目标vx,vy,w,yaw_current
#ifdef __cplusplus
}
#endif