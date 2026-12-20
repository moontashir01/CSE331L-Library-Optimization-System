/*
 * dht22.c - DHT22 single-wire driver (bit-banged with microsecond timing)
 *
 * Protocol (one reading = 40 bits):
 *   MCU : pull line LOW >= 1 ms, then release (pull-up makes it HIGH)
 *   DHT : ~80 us LOW, ~80 us HIGH  (response)
 *   Then 40 bits, each = ~50 us LOW followed by HIGH:
 *         HIGH ~26-28 us -> bit 0,   HIGH ~70 us -> bit 1
 *   Bytes: [Hum hi][Hum lo][Temp hi][Temp lo][Checksum]
 */
#include "dht22.h"

static TIM_HandleTypeDef *us_tim;

static uint16_t us_now(void)
{
  return (uint16_t)__HAL_TIM_GET_COUNTER(us_tim);
}

/* Wait while the data line stays at 'level'.
   Returns how long it stayed there in us, or 0xFFFF if it exceeded timeout_us. */
static uint16_t wait_while(GPIO_PinState level, uint16_t timeout_us)
{
  uint16_t start = us_now();
  while (HAL_GPIO_ReadPin(DHT22_PORT, DHT22_PIN) == level)
  {
    if ((uint16_t)(us_now() - start) > timeout_us) return 0xFFFF;
  }
  return (uint16_t)(us_now() - start);
}

void DHT22_Init(TIM_HandleTypeDef *htim_us)
{
  us_tim = htim_us;
  HAL_TIM_Base_Start(us_tim);
  HAL_GPIO_WritePin(DHT22_PORT, DHT22_PIN, GPIO_PIN_SET);   /* release the line (idle HIGH) */
}

DHT22_Status DHT22_Read(int16_t *temp_x10, uint16_t *hum_x10)
{
  uint8_t data[5] = {0, 0, 0, 0, 0};

  /* 1. Start signal: LOW for 2 ms, then release */
  HAL_GPIO_WritePin(DHT22_PORT, DHT22_PIN, GPIO_PIN_RESET);
  HAL_Delay(2);
  HAL_GPIO_WritePin(DHT22_PORT, DHT22_PIN, GPIO_PIN_SET);

  /* 2. Sensor response: line goes LOW (~80 us) then HIGH (~80 us) */
  if (wait_while(GPIO_PIN_SET,   200) == 0xFFFF) return DHT22_ERR_NO_RESPONSE;
  if (wait_while(GPIO_PIN_RESET, 120) == 0xFFFF) return DHT22_ERR_NO_RESPONSE;
  if (wait_while(GPIO_PIN_SET,   120) == 0xFFFF) return DHT22_ERR_NO_RESPONSE;

  /* 3. Read 40 bits: measure the length of each HIGH pulse */
  for (int i = 0; i < 40; i++)
  {
    if (wait_while(GPIO_PIN_RESET, 100) == 0xFFFF) return DHT22_ERR_TIMEOUT;   /* ~50 us LOW */
    uint16_t high = wait_while(GPIO_PIN_SET, 120);                              /* 26 or 70 us HIGH */
    if (high == 0xFFFF) return DHT22_ERR_TIMEOUT;

    data[i / 8] <<= 1;
    if (high > 45) data[i / 8] |= 1;          /* longer than ~45 us = '1' */
  }

  /* 4. Checksum = low byte of the sum of the first 4 bytes */
  if ((uint8_t)(data[0] + data[1] + data[2] + data[3]) != data[4]) return DHT22_ERR_CHECKSUM;

  /* 5. Convert: values are already x10 */
  *hum_x10 = (uint16_t)((data[0] << 8) | data[1]);
  int16_t t = (int16_t)(((data[2] & 0x7F) << 8) | data[3]);
  if (data[2] & 0x80) t = -t;                 /* top bit = negative temperature */
  *temp_x10 = t;

  return DHT22_OK;
}
