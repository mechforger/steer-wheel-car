#pragma once

#include "can_interface.h"

#ifdef __cplusplus
extern "C" {
#endif
void update_pitch_feedback(const FDCAN_RxHeaderTypeDef *header, const uint8_t *payload);
void test(const FDCAN_RxHeaderTypeDef *header, const uint8_t *payload);
float gimbal_task(float pitch_target,float yaw_target);

#ifdef __cplusplus
}
#endif