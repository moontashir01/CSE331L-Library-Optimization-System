/*
 * bh1750.h - BH1750 ambient light sensor (lux), I2C
 * CSE331L Group 9 - Smart Library Study Environment Monitor
 *
 * Wiring: SCL -> PB6, SDA -> PB7 (shared I2C1 bus with the OLED), ADDR -> GND.
 * With ADDR = GND the 7-bit address is 0x23.
 */
#ifndef BH1750_H
#define BH1750_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

#define BH1750_ADDR_L (0x23 << 1)     /* ADDR pin LOW  (to GND)        */
#define BH1750_ADDR_H (0x5C << 1)     /* ADDR pin HIGH (or left open)  */

extern uint8_t bh1750_addr7;        /* address actually found (7-bit), 0 = not found */

/* Power on, reset and start continuous high-resolution mode (1 lux steps, ~120 ms per reading) */
HAL_StatusTypeDef BH1750_Init(I2C_HandleTypeDef *hi2c);

/* Latest measurement in lux */
HAL_StatusTypeDef BH1750_ReadLux(uint32_t *lux);

#endif /* BH1750_H */
