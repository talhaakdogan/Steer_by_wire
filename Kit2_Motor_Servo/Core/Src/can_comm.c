#include "can_comm.h"
#include "main.h"
#include "can.h"

/* Live Expressions'tan anlik degistirilebilen kontrol degiskenleri */
volatile uint8_t test_angle = 90U; /* 0..180 (servoya 45..135 derece olarak uygulanir) */
volatile uint8_t test_gas   = 0U;  /* 0..100 (%) */
volatile uint8_t test_dir   = 0U;  /* 0: Dur, 1: Ileri, 2: Geri */
volatile uint8_t test_estop = 0U;  /* 0: Normal, 1: Acil Fren */

/* Live Expressions CAN teshis degiskenleri */
volatile uint32_t g_can_tx_ok      = 0U;
volatile uint32_t g_can_tx_err     = 0U;
volatile uint32_t g_can_esr        = 0U;
volatile uint32_t g_can_error_code = 0U;

static uint8_t s_alive_counter = 0U;

/* Acik filtre ile CAN hattini baslatir ve RX FIFO0 kesmesini aktif eder */
void CAN_Comm_Init(void)
{
  CAN_FilterTypeDef can_filter = {0};
  can_filter.FilterBank           = 0U;
  can_filter.FilterMode           = CAN_FILTERMODE_IDMASK;
  can_filter.FilterScale          = CAN_FILTERSCALE_32BIT;
  can_filter.FilterIdHigh         = 0x0000U;
  can_filter.FilterIdLow          = 0x0000U;
  can_filter.FilterMaskIdHigh     = 0x0000U;
  can_filter.FilterMaskIdLow      = 0x0000U;
  can_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  can_filter.FilterActivation     = ENABLE;

  if (HAL_CAN_ConfigFilter(&hcan, &can_filter) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_CAN_Start(&hcan) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
    Error_Handler();
  }

  g_can_esr        = hcan.Instance->ESR;
  g_can_error_code = HAL_CAN_GetError(&hcan);
}

/*
 * Kit 4'e 0x030 ID ile 4 byte telemetri paketi basar:
 *   Byte 0: Gercek hiz sensoru olcumu (0.1 km/h -> km/h * 10, uint8_t, 0..255 = 0.0..25.5 km/h)
 *   Byte 1: Servoya gercekten uygulanan anlik aci (45..135 derece)
 *   Byte 2: Ust 4 bit yon (0:Dur, 1:Ileri, 2:Geri), Alt 4 bit durum (0:Normal, 1:Acil Fren, 2:Dur/Stop)
 *   Byte 3: alive_counter (0..255)
 */
void CAN_SendTelemetry(uint8_t speed_kmh_x10, uint8_t servo_angle, uint8_t sys_status, uint8_t dir)
{
  g_can_esr        = hcan.Instance->ESR;
  g_can_error_code = HAL_CAN_GetError(&hcan);

  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U) {
    g_can_tx_err++;
    return;
  }

  CAN_TxHeaderTypeDef tx_header = {0};
  uint8_t tx_data[CAN_TEST_DLC];
  uint32_t tx_mailbox = 0U;

  tx_data[0] = speed_kmh_x10;
  tx_data[1] = servo_angle;
  tx_data[2] = CAN_PACK_STATUS_DIR(sys_status, dir);
  tx_data[3] = s_alive_counter++;

  tx_header.StdId              = CAN_TEST_ID_TELEMETRY;
  tx_header.IDE                = CAN_ID_STD;
  tx_header.RTR                = CAN_RTR_DATA;
  tx_header.DLC                = CAN_TEST_DLC;
  tx_header.TransmitGlobalTime = DISABLE;

  if (HAL_CAN_AddTxMessage(&hcan, &tx_header, tx_data, &tx_mailbox) == HAL_OK) {
    g_can_tx_ok++;
  } else {
    g_can_tx_err++;
  }

  g_can_esr        = hcan.Instance->ESR;
  g_can_error_code = HAL_CAN_GetError(&hcan);
}

/* Hattan gelen olasi paketleri FIFO0 tasmasini onlemek icin bosaltir */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan_ptr)
{
  CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8];

  while (HAL_CAN_GetRxFifoFillLevel(hcan_ptr, CAN_RX_FIFO0) > 0U) {
    if (HAL_CAN_GetRxMessage(hcan_ptr, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
      break;
    }
  }
}
