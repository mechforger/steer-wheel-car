#pragma once

#include "fdcan.h"


#ifdef __cplusplus
extern "C" {
#endif

typedef void (*CAN_Interface_RxCallback)(const FDCAN_RxHeaderTypeDef *header, const uint8_t *payload);

void CAN_Interface_Init(void);
HAL_StatusTypeDef CAN_Interface_SendStd(FDCAN_HandleTypeDef *bus,
                                        uint16_t std_id,
                                        const uint8_t *payload,
                                        uint8_t length);
HAL_StatusTypeDef CAN_Interface_SendFrame(FDCAN_HandleTypeDef *bus,
                                          const FDCAN_TxHeaderTypeDef *header,
                                          const uint8_t *payload);
HAL_StatusTypeDef CAN_Interface_SendMotorCurrents(FDCAN_HandleTypeDef *bus,
                                                  uint32_t std_id,
                                                  const int16_t *currents,
                                                  size_t motor_count);
void CAN_Interface_RegisterRxCallback(FDCAN_HandleTypeDef *bus,
                                      CAN_Interface_RxCallback callback);

#ifdef __cplusplus
}
#endif
