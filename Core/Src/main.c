/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "ssd1306.h"
#include "fonts.h"
#include "bh1750.h"
#include "dht22.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
/* ---------- Relay ---------- */
#define RELAY_PORT          GPIOB
#define RELAY_PIN           GPIO_PIN_9
#define RELAY_ACTIVE_LOW    1      /* most 1-channel relay modules turn ON when IN = LOW.
                                      If your fan runs when it should be off, set this to 0 */

/* ---------- Noise thresholds (tune these during testing!) ---------- */
#define NOISE_FULL_SCALE    1500   /* mic peak-to-peak (ADC counts) that counts as 100 % */
#define NOISE_QUIET_MAX     15     /* below 15 %  = Quiet                     */
#define NOISE_MODERATE_MAX  40     /* below 40 %  = Moderate, above = Loud     */
#define NOISE_ALERT_MS      3000   /* Loud continuously for 3 s -> buzzer warning */
#define BEEP_REPEAT_MS      8000   /* if still loud, warn again every 8 s     */

/* ---------- Light thresholds (lux) ---------- */
#define LUX_ADEQUATE        300    /* >= 300 lx  = Adequate  (reading light)   */
#define LUX_LOW             100    /* 100-299 lx = Low,  < 100 = Very dim      */

/* ---------- Thermal thresholds (x10: 280 = 28.0 C) ---------- */
#define TEMP_COLD_X10       200    /* below 20.0 C            = Cold           */
#define TEMP_WARM_X10       280    /* above 28.0 C            = Warm           */
#define HUM_HIGH_X10        700    /* above 70.0 %RH          = Humid          */
#define FAN_ON_X10          300    /* fan ON  at >= 30.0 C                     */
#define FAN_OFF_X10         280    /* fan OFF at <= 28.0 C  (2 C hysteresis gap) */

typedef enum { NOISE_QUIET, NOISE_MODERATE, NOISE_LOUD }        NoiseLevel;
typedef enum { LIGHT_ADEQUATE, LIGHT_LOW, LIGHT_VERY_DIM }       LightLevel;
typedef enum { THERMAL_COMFORT, THERMAL_WARM, THERMAL_COLD }     ThermalLevel;
typedef enum { ENV_OPTIMAL, ENV_SUBOPTIMAL, ENV_DISRUPTIVE }     EnvStatus;

/* Sensor values */
uint16_t noiseHist[10];            /* peak-to-peak of the last 10 windows (~0.6 s rolling) */
uint8_t  noiseIdx   = 0;
uint8_t  noisePct   = 0;           /* averaged noise intensity, 0-100 %  */
uint32_t lux        = 0;
uint8_t  luxOk      = 0;
int16_t  tempX10    = 0;           /* 274 = 27.4 C  */
uint16_t humX10     = 0;           /* 652 = 65.2 %  */
uint8_t  dhtValid   = 0;
uint8_t  dhtFails   = 0;
uint8_t  dhtErr     = 0;           /* last DHT22 error: 1 no response, 2 timeout, 3 checksum */
uint32_t lastBhTry  = 0;

/* Classifications */
NoiseLevel   noiseLvl = NOISE_QUIET;
LightLevel   lightLvl = LIGHT_ADEQUATE;
ThermalLevel thermLvl = THERMAL_COMFORT;
EnvStatus    envStat  = ENV_OPTIMAL;

/* Actuator state + timing */
uint8_t  fanOn      = 0;
uint8_t  beeping    = 0;
uint32_t beepStart  = 0;
uint32_t loudSince  = 0;
uint32_t lastBeepAt = 0;
uint32_t lastLight  = 0, lastDHT = 0, lastOLED = 0;

char line[24];                     /* text buffer for one OLED line */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ---- Microphone: peak-to-peak amplitude over one 50 ms window (500 samples @ 10 kHz) ---- */
static uint16_t Mic_PeakToPeak(void)
{
  uint16_t minV = 4095, maxV = 0;
  for (int i = 0; i < 500; i++)
  {
    uint16_t t0 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 1);
    uint16_t v = (uint16_t)HAL_ADC_GetValue(&hadc1);
    if (v < minV) minV = v;
    if (v > maxV) maxV = v;
    while ((uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim2) - t0) < 100);   /* 100 us per sample */
  }
  return (uint16_t)(maxV - minV);
}

/* ---- RGB LED (common cathode): 0 = off ... 999 = full brightness ---- */
static void RGB_Set(uint16_t r, uint16_t g, uint16_t b)
{
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, r);   /* PA6 */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, g);   /* PA7 */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, b);   /* PB1 */
}

/* ---- Buzzer: 2 kHz tone on / off (TIM4 period 500 -> 50 % duty = 250) ---- */
static void Buzzer(uint8_t on)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, on ? 250 : 0);
}

/* ---- Non-blocking warning pattern: 3 short beeps (150 ms on / 100 ms off) ---- */
static void Buzzer_Update(uint32_t now)
{
  if (!beeping) { Buzzer(0); return; }
  uint32_t t = now - beepStart;
  if (t >= 750) { beeping = 0; Buzzer(0); return; }
  Buzzer((t % 250) < 150);
}

/* ---- Fan relay ---- */
static void Fan_Set(uint8_t on)
{
  fanOn = on;
  GPIO_PinState level = on ? GPIO_PIN_SET : GPIO_PIN_RESET;
  if (RELAY_ACTIVE_LOW) level = on ? GPIO_PIN_RESET : GPIO_PIN_SET;
  HAL_GPIO_WritePin(RELAY_PORT, RELAY_PIN, level);
}

/* ---- LED array: light the first n LEDs (0..5) like a bar graph ---- */
static void LedBar(uint8_t n)
{
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, (n >= 1) ? GPIO_PIN_SET : GPIO_PIN_RESET);  /* green  */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, (n >= 2) ? GPIO_PIN_SET : GPIO_PIN_RESET);  /* green  */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, (n >= 3) ? GPIO_PIN_SET : GPIO_PIN_RESET);  /* yellow */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, (n >= 4) ? GPIO_PIN_SET : GPIO_PIN_RESET);  /* red    */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8,  (n >= 5) ? GPIO_PIN_SET : GPIO_PIN_RESET);  /* red    */
}

/* ---- Start-up self test (~5 s): every output runs once so you can check the wiring ----
 *  0.0 s  Fan ON + OLED "SELF TEST"
 *  0.0 s  LED array lights up one by one (5 x 300 ms)
 *  1.5 s  RGB: red -> green -> blue -> white (4 x 500 ms)
 *  3.5 s  Buzzer: 3 beeps (3 x 400 ms)
 *  4.7 s  short hold, then everything OFF and normal operation starts      */
static void SelfTest(void)
{
  SSD1306_Fill(SSD1306_COLOR_BLACK);
  SSD1306_GotoXY(0, 0);
  SSD1306_Puts("SELF TEST", &Font_11x18, SSD1306_COLOR_WHITE);
  SSD1306_GotoXY(0, 25);
  SSD1306_Puts("Fan, LEDs, RGB,", &Font_7x10, SSD1306_COLOR_WHITE);
  SSD1306_GotoXY(0, 37);
  SSD1306_Puts("buzzer: 5 seconds", &Font_7x10, SSD1306_COLOR_WHITE);
  SSD1306_UpdateScreen();

  Fan_Set(1);                                                 /* fan ON for the whole test */

  for (uint8_t n = 1; n <= 5; n++) { LedBar(n); HAL_Delay(300); }   /* LEDs fill one by one */

  RGB_Set(999, 0,   0);   HAL_Delay(500);                    /* red   */
  RGB_Set(0,   999, 0);   HAL_Delay(500);                    /* green */
  RGB_Set(0,   0,   999); HAL_Delay(500);                    /* blue  */
  RGB_Set(999, 999, 999); HAL_Delay(500);                    /* white (all three) */

  for (uint8_t i = 0; i < 3; i++)                            /* 3 beeps */
  {
    Buzzer(1); HAL_Delay(200);
    Buzzer(0); HAL_Delay(200);
  }
  HAL_Delay(300);

  /* Everything OFF - normal control takes over */
  LedBar(0);
  RGB_Set(0, 0, 0);
  Buzzer(0);
  Fan_Set(0);
}

/* ---- Draw the dashboard on the OLED (6 lines x 18 characters, Font_7x10) ---- */
static void OLED_Dashboard(void)
{
  static const char *noiseTxt[] = { "QUIET", "MODERATE", "LOUD" };
  static const char *lightTxt[] = { "OK", "LOW", "V.DIM" };
  static const char *thermTxt[] = { "COMFORT", "WARM/HUMID", "COLD" };
  static const char *envTxt[]   = { "OPTIMAL", "SUBOPTIMAL", "DISRUPTIVE" };

  SSD1306_Fill(SSD1306_COLOR_BLACK);

  /* Line 1: noise */
  snprintf(line, sizeof(line), "Snd %3u%% %s", noisePct, noiseTxt[noiseLvl]);
  SSD1306_GotoXY(0, 0);   SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  /* Line 2: light */
  if (luxOk) snprintf(line, sizeof(line), "Lux %5lu %s", (unsigned long)lux, lightTxt[lightLvl]);
  else if (bh1750_addr7 == 0) snprintf(line, sizeof(line), "Lux:not found I2C");
  else       snprintf(line, sizeof(line), "Lux:read err 0x%02X", bh1750_addr7);
  SSD1306_GotoXY(0, 11);  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  /* Line 3: temperature + humidity */
  if (dhtValid)
  {
    int16_t t = tempX10;
    const char *sign = "";
    if (t < 0) { sign = "-"; t = (int16_t)-t; }
    snprintf(line, sizeof(line), "T %s%d.%dC H %u.%u%%", sign, t / 10, t % 10, humX10 / 10, humX10 % 10);
  }
  else snprintf(line, sizeof(line), "T/H err:%s", dhtErr == 1 ? "no reply" : dhtErr == 2 ? "timeout" : dhtErr == 3 ? "checksum" : "--");
  SSD1306_GotoXY(0, 22);  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  /* Line 4: overall status */
  snprintf(line, sizeof(line), "Status:%s", envTxt[envStat]);
  SSD1306_GotoXY(0, 33);  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  /* Line 5: fan + thermal comfort */
  snprintf(line, sizeof(line), "Fan:%s %s", fanOn ? "ON " : "OFF", thermTxt[thermLvl]);
  SSD1306_GotoXY(0, 43);  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  /* Line 6: active warnings */
  line[0] = '\0';
  if (noiseLvl == NOISE_LOUD)                       strcat(line, "!NOISE ");
  if (lightLvl != LIGHT_ADEQUATE)                   strcat(line, "!DIM ");
  if (dhtValid && thermLvl == THERMAL_WARM)         strcat(line, "!HOT ");
  if (dhtValid && thermLvl == THERMAL_COLD)         strcat(line, "!COLD ");
  if (line[0] == '\0')                              strcpy(line, "No warnings");
  SSD1306_GotoXY(0, 53);  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  SSD1306_UpdateScreen();
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
  HAL_ADCEx_Calibration_Start(&hadc1);              /* calibrate ADC once (improves accuracy) */

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);         /* RGB red   PA6 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);         /* RGB green PA7 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);         /* RGB blue  PB1 */
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);         /* buzzer    PB8 */
  RGB_Set(0, 0, 0);
  Buzzer(0);
  Fan_Set(0);
  LedBar(0);

  DHT22_Init(&htim2);                               /* also starts TIM2 (1 MHz timebase) */

  HAL_Delay(100);                                   /* let the OLED power up */
  SSD1306_Init();
  SSD1306_Fill(SSD1306_COLOR_BLACK);
  SSD1306_GotoXY(0, 0);
  SSD1306_Puts("Smart Library", &Font_11x18, SSD1306_COLOR_WHITE);
  SSD1306_GotoXY(0, 30);
  SSD1306_Puts("Starting...", &Font_7x10, SSD1306_COLOR_WHITE);
  SSD1306_UpdateScreen();

  luxOk = (BH1750_Init(&hi2c1) == HAL_OK);

  /* ---- Diagnostic: scan the I2C bus and show what answers (OLED = 3C, BH1750 = 23 or 5C) ---- */
  SSD1306_Fill(SSD1306_COLOR_BLACK);
  SSD1306_GotoXY(0, 0);
  SSD1306_Puts("I2C scan:", &Font_7x10, SSD1306_COLOR_WHITE);
  {
    uint8_t row = 0, col = 0;
    for (uint8_t a = 1; a < 128; a++)
    {
      if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 1, 5) == HAL_OK)
      {
        snprintf(line, sizeof(line), "0x%02X", a);
        SSD1306_GotoXY((uint16_t)(col * 35), (uint16_t)(12 + row * 11));
        SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);
        if (++col >= 3) { col = 0; row++; }
      }
    }
  }
  SSD1306_GotoXY(0, 53);
  SSD1306_Puts(luxOk ? "BH1750 OK" : "BH1750 missing", &Font_7x10, SSD1306_COLOR_WHITE);
  SSD1306_UpdateScreen();
  HAL_Delay(3000);

  SelfTest();                                       /* ~5 s: fan, LEDs, RGB, buzzer */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* ---------- 1. Noise: one 50 ms window, then average the last 10 windows ---------- */
    noiseHist[noiseIdx] = Mic_PeakToPeak();
    noiseIdx = (uint8_t)((noiseIdx + 1) % 10);
    uint32_t sum = 0;
    for (int i = 0; i < 10; i++) sum += noiseHist[i];
    uint32_t p2p = sum / 10;
    noisePct = (p2p >= NOISE_FULL_SCALE) ? 100 : (uint8_t)((p2p * 100) / NOISE_FULL_SCALE);

    uint32_t now = HAL_GetTick();

    /* ---------- 2. Light: every 200 ms ---------- */
    if (!luxOk && bh1750_addr7 == 0 && now - lastBhTry >= 2000)
    {
      lastBhTry = now;
      BH1750_Init(&hi2c1);                           /* retry finding the light sensor */
    }
    if (now - lastLight >= 200)
    {
      lastLight = now;
      uint32_t l;
      luxOk = (BH1750_ReadLux(&l) == HAL_OK);
      if (luxOk) lux = l;
    }

    /* ---------- 3. Temperature + humidity: every 2 s (DHT22 limit) ---------- */
    if (now - lastDHT >= 2000)
    {
      lastDHT = now;
      int16_t t; uint16_t h;
      DHT22_Status st = DHT22_Read(&t, &h);
      dhtErr = (uint8_t)st;
      if (st == DHT22_OK) { tempX10 = t; humX10 = h; dhtValid = 1; dhtFails = 0; }
      else if (++dhtFails >= 3) dhtValid = 0;        /* show error only after 3 failures in a row */
    }

    /* ---------- 4. Classify each parameter ---------- */
    if (noisePct < NOISE_QUIET_MAX)          noiseLvl = NOISE_QUIET;
    else if (noisePct < NOISE_MODERATE_MAX)  noiseLvl = NOISE_MODERATE;
    else                                     noiseLvl = NOISE_LOUD;

    if (!luxOk || lux >= LUX_ADEQUATE)       lightLvl = LIGHT_ADEQUATE;
    else if (lux >= LUX_LOW)                 lightLvl = LIGHT_LOW;
    else                                     lightLvl = LIGHT_VERY_DIM;

    if (!dhtValid)                                          thermLvl = THERMAL_COMFORT;
    else if (tempX10 < TEMP_COLD_X10)                       thermLvl = THERMAL_COLD;
    else if (tempX10 > TEMP_WARM_X10 || humX10 > HUM_HIGH_X10) thermLvl = THERMAL_WARM;
    else                                                    thermLvl = THERMAL_COMFORT;

    /* ---------- 5. Combined study-environment status ---------- */
    if (noiseLvl == NOISE_LOUD || lightLvl == LIGHT_VERY_DIM)
      envStat = ENV_DISRUPTIVE;
    else if (noiseLvl == NOISE_MODERATE || lightLvl == LIGHT_LOW || thermLvl != THERMAL_COMFORT)
      envStat = ENV_SUBOPTIMAL;
    else
      envStat = ENV_OPTIMAL;

    /* ---------- 6. Actuators ---------- */
    /* RGB: green / yellow / red */
    if (envStat == ENV_OPTIMAL)          RGB_Set(0,   999, 0);
    else if (envStat == ENV_SUBOPTIMAL)  RGB_Set(999, 400, 0);
    else                                 RGB_Set(999, 0,   0);

    /* LED array: noise bar, 0-5 LEDs (each LED = 20 %) */
    LedBar((uint8_t)((noisePct + 19) / 20));

    /* Fan with hysteresis: ON at >= 30.0 C, OFF at <= 28.0 C */
    if (dhtValid)
    {
      if (!fanOn && tempX10 >= FAN_ON_X10)      Fan_Set(1);
      else if (fanOn && tempX10 <= FAN_OFF_X10) Fan_Set(0);
    }

    /* Buzzer: only if it stays LOUD for NOISE_ALERT_MS, then repeat every BEEP_REPEAT_MS */
    if (noiseLvl == NOISE_LOUD)
    {
      if (loudSince == 0) loudSince = now;
      if ((now - loudSince >= NOISE_ALERT_MS) && (lastBeepAt == 0 || now - lastBeepAt >= BEEP_REPEAT_MS))
      {
        beeping = 1; beepStart = now; lastBeepAt = now;
      }
    }
    else
    {
      loudSince = 0;
      lastBeepAt = 0;
    }
    Buzzer_Update(now);

    /* ---------- 7. OLED dashboard: refresh every 500 ms ---------- */
    if (now - lastOLED >= 500)
    {
      lastOLED = now;
      OLED_Dashboard();
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_28CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 72-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 72-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 1000-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 72-1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 500-1;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);

  /*Configure GPIO pin : PA1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB12 PB13 PB14 PB15
                           PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15
                          |GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
