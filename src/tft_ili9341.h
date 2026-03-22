/*
 * Display Block - ILI9341 TFT Controller
 * Role: Display Block (from system block diagram)
 * 
 * Controls 320x240 ILI9341 SPI display
 * Shows real-time ECU sensor data and system status
 * Receives updates from Gateway (MCU) via function calls
 */

#ifndef TFT_ILI9341_H
#define TFT_ILI9341_H

#include <stdint.h>

void tft_init(void);
void tft_draw_static(void);
void tft_update_values(uint16_t id1,uint16_t val1,
                       uint16_t id2,uint16_t val2,
                       uint16_t id3,uint16_t val3);
void tft_update_status(uint8_t s1, uint8_t s2, uint8_t s3);

#endif
