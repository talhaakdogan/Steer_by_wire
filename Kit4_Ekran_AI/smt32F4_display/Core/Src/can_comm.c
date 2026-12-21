/**
 * @file    can_comm.c
 * @brief   Kit 4 (STM32F446RE) izole CAN test surucusu.
 *          Open filter (ID=0, Mask=0) ile RX FIFO0 kesmesinde 0x030 (4 byte) yakalar.
 */
#include "can_comm.h"

#define CAN_RX_QUEUE_LEN    16U
#define CAN_RX_QUEUE_MASK   (CAN_RX_QUEUE_LEN - 1U)

/* Live Expressions CAN teshis degiskenleri */
volatile uint32_t g_can_rx_cnt                  = 0U;
volatile uint32_t g_can_esr                     = 0U;
volatile uint32_t g_can_error_code              = 0U;
volatile uint8_t  g_can_rx_data[CAN_TEST_DLC]   = {0U, 90U, SYS_STATUS_STOP, 0U};
volatile uint32_t g_can_last_id                 = 0U;
volatile uint8_t  g_can_last_dlc                = 0U;

static CAN_HandleTypeDef *s_hcan = NULL;

static volatile CanRxFrame_t s_rxq[CAN_RX_QUEUE_LEN];
static volatile uint8_t      s_head = 0U;
static volatile uint8_t      s_tail = 0U;
static volatile uint32_t     s_rx_overflow = 0U;

HAL_StatusTypeDef CanComm_Init(CAN_HandleTypeDef *hcan)
{
    CAN_FilterTypeDef filter = {0};

    s_hcan = hcan;

    /* Acik filtre (open filter: ID=0, Mask=0): tum paketleri RX FIFO0'a kabul et */
    filter.FilterBank           = 0U;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh         = 0x0000U;
    filter.FilterIdLow          = 0x0000U;
    filter.FilterMaskIdHigh     = 0x0000U;
    filter.FilterMaskIdLow      = 0x0000U;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation     = ENABLE;
    filter.SlaveStartFilterBank = 14U;

    if (HAL_CAN_ConfigFilter(s_hcan, &filter) != HAL_OK) {
        return HAL_ERROR;
    }
    if (HAL_CAN_Start(s_hcan) != HAL_OK) {
        return HAL_ERROR;
    }
    if (HAL_CAN_ActivateNotification(s_hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        return HAL_ERROR;
    }

    CanComm_UpdateDiag();
    return HAL_OK;
}

uint8_t CanComm_PopFrame(CanRxFrame_t *out_frame)
{
    if (s_tail == s_head || out_frame == NULL) {
        return 0U;
    }

    out_frame->id  = s_rxq[s_tail].id;
    out_frame->dlc = s_rxq[s_tail].dlc;
    for (uint8_t i = 0U; i < 8U; i++) {
        out_frame->data[i] = s_rxq[s_tail].data[i];
    }

    s_tail = (uint8_t)((s_tail + 1U) & CAN_RX_QUEUE_MASK);
    return 1U;
}

void CanComm_UpdateDiag(void)
{
    if (s_hcan == NULL) {
        return;
    }
    g_can_esr        = s_hcan->Instance->ESR;
    g_can_error_code = HAL_CAN_GetError(s_hcan);
}

void CanComm_ProcessRx(Kit2Telemetry_t *out_tlm)
{
    CanRxFrame_t frame;
    uint32_t now = HAL_GetTick();

    CanComm_UpdateDiag();

    if (out_tlm == NULL) {
        return;
    }

    while (CanComm_PopFrame(&frame)) {
        if ((frame.id == CAN_TEST_ID_TELEMETRY) && (frame.dlc == CAN_TEST_DLC)) {
            out_tlm->speed_kmh_x10 = frame.data[0];
            out_tlm->servo_angle   = frame.data[1];
            out_tlm->sys_status    = CAN_UNPACK_STATUS(frame.data[2]);
            out_tlm->direction     = CAN_UNPACK_DIR(frame.data[2]);
            out_tlm->alive_counter = frame.data[3];
            out_tlm->last_rx_ms    = now;
            out_tlm->has_data      = 1U;
        }
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef hdr;
    uint8_t data[8];

    if (hcan != s_hcan) {
        return;
    }

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U) {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, data) != HAL_OK) {
            break;
        }

        uint32_t id = (hdr.IDE == CAN_ID_STD) ? hdr.StdId : hdr.ExtId;
        g_can_rx_cnt++;
        g_can_last_id    = id;
        g_can_last_dlc   = (uint8_t)hdr.DLC;
        g_can_esr        = hcan->Instance->ESR;
        g_can_error_code = HAL_CAN_GetError(hcan);

        if ((hdr.IDE == CAN_ID_STD) && (hdr.StdId == CAN_TEST_ID_TELEMETRY) && (hdr.DLC == CAN_TEST_DLC)) {
            for (uint8_t i = 0U; i < CAN_TEST_DLC; i++) {
                g_can_rx_data[i] = data[i];
            }
        }

        uint8_t next = (uint8_t)((s_head + 1U) & CAN_RX_QUEUE_MASK);
        if (next == s_tail) {
            s_rx_overflow++;
            continue;
        }

        s_rxq[s_head].id  = id;
        s_rxq[s_head].dlc = (uint8_t)hdr.DLC;
        for (uint8_t i = 0U; i < 8U; i++) {
            s_rxq[s_head].data[i] = data[i];
        }
        s_head = next;
    }
}
