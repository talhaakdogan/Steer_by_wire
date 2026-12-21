#ifndef INC_CAN_COMM_H_
#define INC_CAN_COMM_H_

#include <stdint.h>

/* Izole Kit 2 <-> Kit 4 CAN test protokolu (500 kbps, CAN_MODE_NORMAL) */
#define CAN_TEST_ID_TELEMETRY   0x030U  /* 4 byte telemetri paketi */
#define CAN_TEST_DLC            4U
#define Telemetry_Period_ms     50U     /* 50 ms (20 Hz) yayin periyodu */

/* Byte 2 alt 4 bit: Sistem durumu */
#define SYS_STATUS_NORMAL       0U      /* Normal surus */
#define SYS_STATUS_ESTOP        1U      /* Acil Fren (aktif fren) */
#define SYS_STATUS_STOP         2U      /* Dur / Stop */

/* Byte 2 paketleme: ust 4 bit yon (0:Dur, 1:Ileri, 2:Geri), alt 4 bit durum */
#define CAN_PACK_STATUS_DIR(status, dir) \
  ((uint8_t)((((uint8_t)(dir) & 0x0FU) << 4U) | ((uint8_t)(status) & 0x0FU)))

/* Live Expressions uzerinden anlik kontrol degiskenleri */
extern volatile uint8_t test_angle; /* 0..180 (servoya 45..135 derece olarak uygulanir) */
extern volatile uint8_t test_gas;   /* 0..100 (%) */
extern volatile uint8_t test_dir;   /* 0: Dur, 1: Ileri, 2: Geri */
extern volatile uint8_t test_estop; /* 0: Normal, 1: Acil Fren */

/* Live Expressions CAN teshis degiskenleri */
extern volatile uint32_t g_can_tx_ok;
extern volatile uint32_t g_can_tx_err;
extern volatile uint32_t g_can_esr;
extern volatile uint32_t g_can_error_code;

void CAN_Comm_Init(void);
void CAN_SendTelemetry(uint8_t speed_kmh_x10, uint8_t servo_angle, uint8_t sys_status, uint8_t dir);

#endif /* INC_CAN_COMM_H_ */
