/* =====================================================================================
 *  CSE331L Group 9 - Proposal 3
 *  Active Smart Library Study Environment Monitoring & Management System
 *  STM32F103C8T6 (Blue Pill) - STM32CubeMX + Keil MDK (HAL)
 *
 *  HOW TO USE THIS FILE
 *  CubeMX generates main.c. Copy each section below into main.c, BETWEEN the matching
 *  comment markers. Code there survives when you regenerate from CubeMX.
 *
 *     SECTION A  ->  between  USER CODE BEGIN Includes  /  USER CODE END Includes
 *     SECTION B  ->  between  USER CODE BEGIN PV        /  USER CODE END PV
 *     SECTION C  ->  between  USER CODE BEGIN 0         /  USER CODE END 0
 *     SECTION D  ->  between  USER CODE BEGIN 2         /  USER CODE END 2
 *     SECTION E  ->  inside while(1), between  USER CODE BEGIN WHILE  /  USER CODE END WHILE
 *
 *  Pin map (from our wiring diagram):
 *     PA0  ADC1_IN0      MAX4466 microphone OUT
 *     PA1  open-drain    DHT22 DATA (4.7k-10k pull-up to 3.3V)
 *     PB6/PB7 I2C1       SSD1306 OLED (0x3C) + BH1750 (0x23)
 *     PA6/PA7/PB1        TIM3 CH1/CH2/CH4 PWM -> RGB LED R/G/B
 *     PB8  TIM4_CH3      Buzzer (PWM tone)
 *     PB9  GPIO          Relay IN (fan)
 *     PB12,PB13,PB14,PB15,PA8   LED array 1..5 (G,G,Y,R,R)
 *     TIM2               1 MHz microsecond timebase (DHT22 + mic sample timing)
 * ===================================================================================== */


/* ============================== SECTION A : Includes ============================== */
#include <stdio.h>
#include <string.h>
#include "ssd1306.h"
#include "fonts.h"
#include "bh1750.h"
#include "dht22.h"


/* ========================= SECTION B : Private variables ========================== */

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


/* ========================= SECTION C : Helper functions =========================== */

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

/* ---- Start-up self test: lets you check every output's wiring in 3 seconds ---- */
static void SelfTest(void)
{
  for (uint8_t n = 1; n <= 5; n++) { LedBar(n); HAL_Delay(150); }   /* LEDs fill up one by one */
  LedBar(0);
  RGB_Set(999, 0, 0);   HAL_Delay(300);                             /* red   */
  RGB_Set(0, 999, 0);   HAL_Delay(300);                             /* green */
  RGB_Set(0, 0, 999);   HAL_Delay(300);                             /* blue  */
  RGB_Set(0, 0, 0);
  Buzzer(1); HAL_Delay(100); Buzzer(0);                             /* short beep */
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
  else       snprintf(line, sizeof(line), "Lux: sensor err");
  SSD1306_GotoXY(0, 11);  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  /* Line 3: temperature + humidity */
  if (dhtValid)
  {
    int16_t t = tempX10;
    const char *sign = "";
    if (t < 0) { sign = "-"; t = (int16_t)-t; }
    snprintf(line, sizeof(line), "T %s%d.%dC H %u.%u%%", sign, t / 10, t % 10, humX10 / 10, humX10 % 10);
  }
  else snprintf(line, sizeof(line), "T/H: sensor err");
  SSD1306_GotoXY(0, 22);  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  /* Line 4: overall status */
  snprintf(line, sizeof(line), "Status:%s", envTxt[envStat]);
  SSD1306_GotoXY(0, 33);  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  /* Line 5: fan + thermal comfort */
  snprintf(line, sizeof(line), "Fan:%s %s", fanOn ? "ON " : "OFF", thermTxt[thermLvl]);
  SSD1306_GotoXY(0, 44);  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  /* Line 6: active warnings */
  line[0] = '\0';
  if (noiseLvl == NOISE_LOUD)                       strcat(line, "!NOISE ");
  if (lightLvl != LIGHT_ADEQUATE)                   strcat(line, "!DIM ");
  if (dhtValid && thermLvl == THERMAL_WARM)         strcat(line, "!HOT ");
  if (dhtValid && thermLvl == THERMAL_COLD)         strcat(line, "!COLD ");
  if (line[0] == '\0')                              strcpy(line, "No warnings");
  SSD1306_GotoXY(0, 54);  SSD1306_Puts(line, &Font_7x10, SSD1306_COLOR_WHITE);

  SSD1306_UpdateScreen();
}


/* =========================== SECTION D : Start-up code ============================ */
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

  SelfTest();                                       /* LEDs, RGB and buzzer check (~2.5 s) */
  HAL_Delay(500);                                   /* DHT22 needs ~1-2 s after power-up  */


/* ============================ SECTION E : Main loop =============================== */
    /* ---------- 1. Noise: one 50 ms window, then average the last 10 windows ---------- */
    noiseHist[noiseIdx] = Mic_PeakToPeak();
    noiseIdx = (uint8_t)((noiseIdx + 1) % 10);
    uint32_t sum = 0;
    for (int i = 0; i < 10; i++) sum += noiseHist[i];
    uint32_t p2p = sum / 10;
    noisePct = (p2p >= NOISE_FULL_SCALE) ? 100 : (uint8_t)((p2p * 100) / NOISE_FULL_SCALE);

    uint32_t now = HAL_GetTick();

    /* ---------- 2. Light: every 200 ms ---------- */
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
      if (DHT22_Read(&t, &h) == DHT22_OK) { tempX10 = t; humX10 = h; dhtValid = 1; dhtFails = 0; }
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
