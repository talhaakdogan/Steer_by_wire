/**
 * @file    can_comm.h
 * @brief   Kit 4 (STM32F446RE) izole CAN test surucusu.
 *          Acik filtre (ID=0, Mask=0) ile RX FIFO0 kesmesinde 0x030 (4 byte) yakalar.
 */
#ifndef KIT4_CAN_COMM_H
#define KIT4_CAN_COMM_H

#include "main.h"
#include <stdint.h>

/* Izole Kit 2 <-> Kit 4 CAN test protokolu (500 kbps, CAN_MODE_NORMAL) */
#define CAN_TEST_ID_TELEMETRY   0x030U
#define CAN_TEST_DLC            4U

/* Byte 2 alt 4 bit: Sistem durumu */
#define SYS_STATUS_NORMAL       0U  /* Normal surus */
#define SYS_STATUS_ESTOP        1U  /* Acil Fren */
#define SYS_STATUS_STOP         2U  /* Dur / Stop */

/* Byte 2 ust 4 bit: Yon */
#define MOTOR_DIR_STOP          0U  /* Dur */
#define MOTOR_DIR_FORWARD       1U  /* Ileri */
#define MOTOR_DIR_REVERSE       2U  /* Geri */

#define CAN_UNPACK_STATUS(b)    ((uint8_t)((b) & 0x0FU))
#define CAN_UNPACK_DIR(b)       ((uint8_t)(((b) >> 4U) & 0x0FU))

typedef struct
{
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
} CanRxFrame_t;

typedef struct
{
    uint8_t  speed_kmh_x10; /* Byte 0: 0.1 km/h (orn. 14 = 1.4 km/h) */
    uint8_t  servo_angle;   /* Byte 1: 45..135 derece */
    uint8_t  sys_status;    /* Byte 2 alt 4 bit: 0 Normal, 1 Acil Fren, 2 Dur/Stop */
    uint8_t  direction;     /* Byte 2 ust 4 bit: 0 Dur, 1 Ileri, 2 Geri */
    uint8_t  alive_counter; /* Byte 3: 0..255 */
    uint32_t last_rx_ms;
    uint8_t  has_data;
} Kit2Telemetry_t;

/* Live Expressions CAN teshis degiskenleri */
extern volatile uint32_t g_can_rx_cnt;
extern volatile uint32_t g_can_esr;
extern volatile uint32_t g_can_error_code;
extern volatile uint8_t  g_can_rx_data[CAN_TEST_DLC];
extern volatile uint32_t g_can_last_id;
extern volatile uint8_t  g_can_last_dlc;

HAL_StatusTypeDef CanComm_Init(CAN_HandleTypeDef *hcan);
uint8_t           CanComm_PopFrame(CanRxFrame_t *out_frame);
void              CanComm_ProcessRx(Kit2Telemetry_t *out_tlm);
void              CanComm_UpdateDiag(void);

#endif /* KIT4_CAN_COMM_H */
