/*
 * dht22.h - DHT22 (AM2302) temperature & humidity sensor, single-wire protocol
 * CSE331L Group 9 - Smart Library Study Environment Monitor
 *
 * Wiring: DATA -> PA1, with a 4.7k-10k pull-up to 3.3V.
 * CubeMX: PA1 = GPIO_Output, Mode "Output Open Drain", initial level High.
 *         (Open-drain lets us drive the line LOW and still read it as an input.)
 * Needs a timer running at 1 MHz (1 tick = 1 us), e.g. TIM2: Prescaler 72-1, Period 65535.
 */
#ifndef DHT22_H
#define DHT22_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

#define DHT22_PORT  GPIOA
#define DHT22_PIN   GPIO_PIN_1

typedef enum
{
  DHT22_OK = 0,
  DHT22_ERR_NO_RESPONSE,   /* sensor did not answer the start signal (wiring / pull-up) */
  DHT22_ERR_TIMEOUT,       /* a bit took too long */
  DHT22_ERR_CHECKSUM       /* data corrupted */
} DHT22_Status;

/* Give the driver a timer that counts at 1 MHz. Call once at start-up. */
void DHT22_Init(TIM_HandleTypeDef *htim_us);

/* Read the sensor. Values are x10: 274 = 27.4 C, 652 = 65.2 %RH.
   Do not call more often than once every 2 seconds. */
DHT22_Status DHT22_Read(int16_t *temp_x10, uint16_t *hum_x10);

#endif /* DHT22_H */
