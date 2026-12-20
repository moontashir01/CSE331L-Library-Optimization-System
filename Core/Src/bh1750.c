/*
 * bh1750.c - BH1750 light sensor driver
 */
#include "bh1750.h"

#define BH1750_POWER_ON        0x01
#define BH1750_RESET           0x07
#define BH1750_CONT_H_RES      0x10   /* continuous, 1 lx resolution, ~120 ms */

static I2C_HandleTypeDef *bh_i2c;
static uint16_t bh_addr = BH1750_ADDR_L;
uint8_t bh1750_addr7 = 0;

static HAL_StatusTypeDef bh_cmd(uint8_t cmd)
{
  return HAL_I2C_Master_Transmit(bh_i2c, bh_addr, &cmd, 1, 50);
}

HAL_StatusTypeDef BH1750_Init(I2C_HandleTypeDef *hi2c)
{
  bh_i2c = hi2c;
  /* Find the sensor at either address */
  if (HAL_I2C_IsDeviceReady(bh_i2c, BH1750_ADDR_L, 2, 20) == HAL_OK)      bh_addr = BH1750_ADDR_L;
  else if (HAL_I2C_IsDeviceReady(bh_i2c, BH1750_ADDR_H, 2, 20) == HAL_OK) bh_addr = BH1750_ADDR_H;
  else { bh1750_addr7 = 0; return HAL_ERROR; }
  bh1750_addr7 = (uint8_t)(bh_addr >> 1);
  if (bh_cmd(BH1750_POWER_ON) != HAL_OK) return HAL_ERROR;
  if (bh_cmd(BH1750_RESET)    != HAL_OK) return HAL_ERROR;
  if (bh_cmd(BH1750_CONT_H_RES) != HAL_OK) return HAL_ERROR;
  HAL_Delay(180);                       /* first conversion needs up to 180 ms */
  return HAL_OK;
}

HAL_StatusTypeDef BH1750_ReadLux(uint32_t *lux)
{
  uint8_t buf[2];
  if (HAL_I2C_Master_Receive(bh_i2c, bh_addr, buf, 2, 50) != HAL_OK) return HAL_ERROR;

  uint32_t raw = ((uint32_t)buf[0] << 8) | buf[1];
  *lux = (raw * 10) / 12;               /* datasheet: lux = raw / 1.2 */
  return HAL_OK;
}
