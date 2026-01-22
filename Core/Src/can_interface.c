#include "can_interface.h"
#include "fdcan.h"
#include "stm32g4xx_hal_fdcan.h"

#include <string.h>

extern void Error_Handler(void);

typedef struct {
    FDCAN_HandleTypeDef *handle;
    CAN_Interface_RxCallback fifo0_callback;
} CAN_Interface_BusContext;

static CAN_Interface_BusContext can_bus_contexts[] = {
    { &hfdcan1, NULL },
    { &hfdcan3, NULL },
};

static CAN_Interface_BusContext *find_context(FDCAN_HandleTypeDef *handle)
{
    for (size_t i = 0; i < (sizeof(can_bus_contexts) / sizeof(can_bus_contexts[0])); ++i) {
        if (can_bus_contexts[i].handle == handle) {
            return &can_bus_contexts[i];
        }
    }
    return NULL;
}

static uint32_t encode_dlc(uint8_t length)
{
    if (length <= 8U) {
        static const uint32_t dlc_map[9] = {
            FDCAN_DLC_BYTES_0,
            FDCAN_DLC_BYTES_1,
            FDCAN_DLC_BYTES_2,
            FDCAN_DLC_BYTES_3,
            FDCAN_DLC_BYTES_4,
            FDCAN_DLC_BYTES_5,
            FDCAN_DLC_BYTES_6,
            FDCAN_DLC_BYTES_7,
            FDCAN_DLC_BYTES_8
        };
        return dlc_map[length];
    }

    if (length <= 12U) {
        return FDCAN_DLC_BYTES_12;
    }
    if (length <= 16U) {
        return FDCAN_DLC_BYTES_16;
    }
    if (length <= 20U) {
        return FDCAN_DLC_BYTES_20;
    }
    if (length <= 24U) {
        return FDCAN_DLC_BYTES_24;
    }
    if (length <= 32U) {
        return FDCAN_DLC_BYTES_32;
    }
    if (length <= 48U) {
        return FDCAN_DLC_BYTES_48;
    }
    return FDCAN_DLC_BYTES_64;
}

static void can_interface_init_bus(FDCAN_HandleTypeDef *bus)
{
    FDCAN_FilterTypeDef filter = {0};

    /* Accept all standard identifiers into FIFO0 so higher layers can route frames */
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0U;
    filter.FilterType = FDCAN_FILTER_RANGE_NO_EIDM;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = 0x000;
    filter.FilterID2 = 0x7FF;

    if (HAL_FDCAN_ConfigFilter(bus, &filter) != HAL_OK) {
        Error_Handler();
    }

    /* Drop remote frames; keep all unmatched messages in FIFO0 */
    if (HAL_FDCAN_ConfigGlobalFilter(bus,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK) {
        Error_Handler();
    }

    /* Enable FIFO0 RX notifications so HAL raises callbacks for new data */
    if (HAL_FDCAN_ActivateNotification(bus,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                           FDCAN_IT_RX_FIFO0_FULL |
                                           FDCAN_IT_RX_FIFO0_MESSAGE_LOST,
                                       0U) != HAL_OK) {
        Error_Handler();
    }

    if (HAL_FDCAN_Start(bus) != HAL_OK) {
        Error_Handler();
    }
}

void CAN_Interface_Init(void)
{
    for (size_t i = 0; i < (sizeof(can_bus_contexts) / sizeof(can_bus_contexts[0])); ++i) {
        can_interface_init_bus(can_bus_contexts[i].handle);
    }
}

HAL_StatusTypeDef CAN_Interface_SendFrame(FDCAN_HandleTypeDef *bus,
                                          const FDCAN_TxHeaderTypeDef *header,
                                          const uint8_t *payload)
{
    if ((bus == NULL) || (header == NULL)) {
        return HAL_ERROR;
    }

    if ((header->DataLength != FDCAN_DLC_BYTES_0) && (payload == NULL)) {
        return HAL_ERROR;
    }

    // if (HAL_FDCAN_GetState(bus) != HAL_FDCAN_STATE_BUSY&& HAL_FDCAN_STATE_READY) {
    //     return HAL_ERROR;
    // }

    return HAL_FDCAN_AddMessageToTxFifoQ(bus, header, payload);
}

HAL_StatusTypeDef CAN_Interface_SendStd(FDCAN_HandleTypeDef *bus,
                                        uint16_t std_id,
                                        const uint8_t *payload,
                                        uint8_t length)
{
    if ((bus == NULL) || (length > 64U)) {
        return HAL_ERROR;
    }

    if ((length != 0U) && (payload == NULL)) {
        return HAL_ERROR;
    }

    FDCAN_TxHeaderTypeDef header;
    memset(&header, 0, sizeof(header));

    header.Identifier = std_id & 0x7FFU;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = encode_dlc(length);
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
   
     header.BitRateSwitch = FDCAN_BRS_OFF;
    //header.BitRateSwitch = FDCAN_BRS_ON;
    header.FDFormat = (length > 8U) ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
    //header.FDFormat = FDCAN_FD_CAN ;

    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0U;

    return CAN_Interface_SendFrame(bus, &header, payload);
}

HAL_StatusTypeDef CAN_Interface_SendMotorCurrents(FDCAN_HandleTypeDef *bus,
                                                  uint32_t std_id,
                                                  const int16_t *currents,
                                                  size_t motor_count)
{
    if ((bus == NULL) || (currents == NULL)) {
        return HAL_ERROR;
    }

    if ((motor_count == 0U) || (motor_count > 4U)) {
        return HAL_ERROR;
    }

    uint8_t payload[8] = {0};

    for (size_t i = 0; i < motor_count; ++i) {
        payload[2U * i] = (uint8_t)((currents[i] >> 8) & 0xFF);
        payload[(2U * i) + 1U] = (uint8_t)(currents[i] & 0xFF);
    }

    return CAN_Interface_SendStd(bus, (uint16_t)(std_id & 0x7FFU), payload, (uint8_t)(motor_count * 2U));
}

void CAN_Interface_RegisterRxCallback(FDCAN_HandleTypeDef *bus,
                                      CAN_Interface_RxCallback callback)
{
    CAN_Interface_BusContext *context = find_context(bus);
    if (context != NULL) {
        context->fifo0_callback = callback;
    }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) {
        return;
    }

    FDCAN_RxHeaderTypeDef header;
    uint8_t data[64] = {0};

    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &header, data) != HAL_OK) {
        return;
    }

    CAN_Interface_BusContext *context = find_context(hfdcan);
    if ((context != NULL) && (context->fifo0_callback != NULL)) {
        context->fifo0_callback(&header, data);
    }
}
