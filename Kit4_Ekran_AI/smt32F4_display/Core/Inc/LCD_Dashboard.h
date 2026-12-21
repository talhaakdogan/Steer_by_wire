//
// Created by Muhammed Enes Deger on 4.12.2026.
//

#ifndef SMT32F4_DISPLAY_LCD_DASHBOARD_H
#define SMT32F4_DISPLAY_LCD_DASHBOARD_H

#include <stdint.h>

void dashboard_Init(void);
void dashboard_SetSpeed(uint16_t speed);
void dashboard_SetSpeedX10(uint16_t speed_x10);
void dashboard_SetSteeringAngle(int16_t angle);
void dashboard_SetWheelAngles(int16_t left_angle, int16_t right_angle);
void dashboard_SetCanTelemetry(uint8_t speed_x10, uint8_t servo_angle,
                               uint8_t sys_status, uint8_t direction,
                               uint8_t alive, uint32_t rx_cnt, uint32_t esr);
void dashboard_UpdateDisplay(void);

#endif // SMT32F4_DISPLAY_LCD_DASHBOARD_H
