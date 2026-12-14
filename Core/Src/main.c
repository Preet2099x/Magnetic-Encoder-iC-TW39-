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
FDCAN_HandleTypeDef hfdcan2;

SPI_HandleTypeDef hspi3;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_FDCAN2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ---- iC-TW39 presence check (SPI3 only) -------------------------------------
 * Wiring used by this project:  SCK=PC10  MISO=PC11  MOSI=PC12  CS=PA15
 * Output: text over USART1 (PC4=TX, PC5=RX) at 115200 8N1, and the same results
 *         in the dbg_* variables below (read over SWD with tools\read_encoder.ps1).
 *
 * Protocol (iC-TW39 datasheet Rev B6, "PROGRAMMER's REFERENCE - SPI COMMUNICATION"):
 *  - SPI mode 0 (CPOL=0, CPHA=0), MSB first, max 20 MHz, NCS active low.
 *  - Every packet is exactly 64 bits; the response to a command is clocked out
 *    while the NEXT command is clocked in (overlapped protocol).
 *  - Packet[63:48] = SPI control word: [15]=anc [14]=clr [13]=reg [12:10]=rm [9:8]=wm
 *      rm=4 -> position read, wm=0 -> null write, reg=1 -> also return a register
 *  - Register address is in packet[47:32]; returned register data is in
 *    response[63:48].
 *  - CHIP_ID  @0xE000 = 0x001D ; CHIP_REV @0xE002 = 0x1031 (Y2) or 0x2051 (Y3)
 * -------------------------------------------------------------------------- */
#define ENC_CS_PORT GPIOA
#define ENC_CS_PIN  GPIO_PIN_15

#define TW39_REG_CHIP_ID    0xE000u
#define TW39_REG_CHIP_REV   0xE002u
#define TW39_CHIP_ID_VALUE  0x001Du

#define TW39_CW_POS_READ    0x1000u   /* rm=4, reg=0, wm=0 (null write) */
#define TW39_CW_REG_READ    0x3000u   /* rm=4, reg=1, wm=0              */

/* Results mirrored in RAM so they can be read over SWD (no UART needed). */
volatile uint32_t dbg_count;
volatile uint32_t dbg_chip_id, dbg_chip_rev;
volatile uint32_t dbg_raw_id_hi, dbg_raw_id_lo;
volatile uint32_t dbg_raw_pos_hi, dbg_raw_pos_lo;

#include <stdarg.h>
static void log_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void log_printf(const char *fmt, ...)
{
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n > 0) HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)n, 100);
}

/* SPI3 as 8-bit master, mode 0, CS (PA15) driven by hand. */
static void enc_spi_setup(void)
{
  HAL_SPI_DeInit(&hspi3);
  hspi3.Init.DataSize          = SPI_DATASIZE_8BIT;
  hspi3.Init.CLKPolarity       = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase          = SPI_PHASE_1EDGE;
  hspi3.Init.BaudRatePrescaler = (HAL_RCC_GetPCLK1Freq() > 32000000u)
                               ? SPI_BAUDRATEPRESCALER_64   /* 170 MHz / 64 = 2.7 MHz */
                               : SPI_BAUDRATEPRESCALER_8;   /* 16 MHz / 8  = 2 MHz   */
  hspi3.Init.NSS               = SPI_NSS_SOFT;
  hspi3.Init.NSSPMode          = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK) Error_Handler();

  /* Chip-select: plain output, idles HIGH (NCS is active low). */
  GPIO_InitTypeDef g = {0};
  g.Pin   = ENC_CS_PIN;
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(ENC_CS_PORT, &g);
  HAL_GPIO_WritePin(ENC_CS_PORT, ENC_CS_PIN, GPIO_PIN_SET);
}

/* Time (CPU cycles) and command of the last packet sent. The reply to a command comes
 * back in the NEXT packet, so a position reply belongs to the previous packet's time. */
static uint32_t xfer_last_cyc;
static uint16_t xfer_last_cmd;

/* One 64-bit packet. Returns the response to the PREVIOUS command. */
static uint64_t tw39_xfer_raw(const uint8_t *tx)
{
  uint8_t rx[8] = {0};

  HAL_GPIO_WritePin(ENC_CS_PORT, ENC_CS_PIN, GPIO_PIN_RESET);
  xfer_last_cyc = DWT->CYCCNT;
  xfer_last_cmd = (uint16_t)((tx[0] << 8) | tx[1]);
  for (volatile int i = 0; i < 20; i++) { __NOP(); }          /* CS setup */
  HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi3, (uint8_t *)tx, rx, 8, 20);
  for (volatile int i = 0; i < 20; i++) { __NOP(); }
  HAL_GPIO_WritePin(ENC_CS_PORT, ENC_CS_PIN, GPIO_PIN_SET);
  if (st != HAL_OK) log_printf("SPI error %d\r\n", (int)st);

  uint64_t r = 0;
  for (int i = 0; i < 8; i++) r = (r << 8) | rx[i];
  return r;
}

static uint64_t tw39_xfer(uint16_t ctrl_word, uint16_t reg_addr)
{
  uint8_t tx[8] = { (uint8_t)(ctrl_word >> 8), (uint8_t)ctrl_word,
                    (uint8_t)(reg_addr >> 8),  (uint8_t)reg_addr,
                    0, 0, 0, 0 };
  return tw39_xfer_raw(tx);
}

/* Read a 16-bit register: command, wait, then clock the response out. */
static uint16_t tw39_read_reg(uint16_t addr, uint64_t *raw)
{
  tw39_xfer(TW39_CW_REG_READ, addr);
  HAL_Delay(1);                                    /* let the chip execute it */
  uint64_t r = tw39_xfer(TW39_CW_POS_READ, 0);     /* response to the read    */
  HAL_Delay(1);
  if (raw) *raw = r;
  return (uint16_t)(r >> 48);
}

/* ---- ABZ (incremental) input ---------------------------------------------
 * Set ENABLE_ABZ to 0 for the SPI-only firmware.
 * A = PA0 (TIM2_CH1), B = PA1 (TIM2_CH2): TIM2 hardware quadrature counter (x4).
 * Z = PC3: rising-edge interrupt, counted in dbg_z_count.
 * Read TIM2->CNT (0x40000024) over SWD for the position count.
 * -------------------------------------------------------------------------- */
#define ENABLE_ABZ 3   /* 0 = off, 1 = TIM2 quadrature, 2 = per-pin edge counts, 3 = software quadrature (A=PA0, B=PC3, Z=PA1) */
#if ENABLE_ABZ == 1
volatile uint32_t dbg_z_count;

static void abz_init(void)
{
  __HAL_RCC_TIM2_CLK_ENABLE();

  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_NOPULL;                            /* iC-TW39 drives A/B push-pull */
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &g);

  TIM2->CR1   = 0;
  TIM2->PSC   = 0;
  TIM2->ARR   = 0xFFFFFFFFu;                       /* 32-bit counter                */
  TIM2->CCMR1 = (1u << TIM_CCMR1_CC1S_Pos) | (1u << TIM_CCMR1_CC2S_Pos)
              | (3u << TIM_CCMR1_IC1F_Pos) | (3u << TIM_CCMR1_IC2F_Pos); /* TI1, TI2, small noise filter */
  TIM2->CCER  = 0;                                 /* both rising polarity (no invert) */
  TIM2->SMCR  = 3u;                                /* SMS=011: encoder mode 3 (x4)  */
  TIM2->CNT   = 0;
  TIM2->CR1   = TIM_CR1_CEN;

  g.Pin = GPIO_PIN_3;
  g.Mode = GPIO_MODE_IT_RISING;
  g.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &g);
  HAL_NVIC_SetPriority(EXTI3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);
}

void EXTI3_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_3); }
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) { if (GPIO_Pin == GPIO_PIN_3) dbg_z_count++; }
#endif /* ENABLE_ABZ == 1 */

#if ENABLE_ABZ == 2
/* Diagnostic: count every edge (rising + falling) on PA0, PA1 and PC3 independently,
 * so we can see which pin carries a fast, position-dependent signal. */
volatile uint32_t dbg_edge_pa0, dbg_edge_pa1, dbg_edge_pc3;
static void abz_init(void)
{
  GPIO_InitTypeDef g = {0};
  g.Mode = GPIO_MODE_IT_RISING_FALLING;
  g.Pull = GPIO_NOPULL;
  g.Pin = GPIO_PIN_0 | GPIO_PIN_1;  HAL_GPIO_Init(GPIOA, &g);
  g.Pin = GPIO_PIN_3;               HAL_GPIO_Init(GPIOC, &g);
  HAL_NVIC_SetPriority(EXTI0_IRQn, 5, 0); HAL_NVIC_EnableIRQ(EXTI0_IRQn);
  HAL_NVIC_SetPriority(EXTI1_IRQn, 5, 0); HAL_NVIC_EnableIRQ(EXTI1_IRQn);
  HAL_NVIC_SetPriority(EXTI3_IRQn, 5, 0); HAL_NVIC_EnableIRQ(EXTI3_IRQn);
}
void EXTI0_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0); }
void EXTI1_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_1); }
void EXTI3_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_3); }
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if      (GPIO_Pin == GPIO_PIN_0) dbg_edge_pa0++;
  else if (GPIO_Pin == GPIO_PIN_1) dbg_edge_pa1++;
  else if (GPIO_Pin == GPIO_PIN_3) dbg_edge_pc3++;
}
#endif /* ENABLE_ABZ == 2 */

#if ENABLE_ABZ == 3
/* Measured wiring: A/B = PA0 and PC3 (equal edge counts, proportional to movement),
 * Z = PA1 (two edges per revolution). PC3 has no timer input, so quadrature is decoded
 * in software from pin-change interrupts. Position sign is calibrated against the SPI
 * angle: if the two disagree in direction, swap A and B below. */
volatile int32_t  dbg_abz_count;       /* signed quadrature count (x4)                     */
volatile uint32_t dbg_abz_err;         /* double steps (A and B both changed before we looked);
                                          counted as 2 steps in the last known direction     */
volatile uint32_t dbg_z_count;         /* Z pulses seen                                    */
volatile int32_t  dbg_count_at_z;      /* dbg_abz_count when the last Z pulse arrived      */

/* Accuracy self-check: an ideal encoder gives exactly the same number of A/B counts
 * between two Z pulses on every revolution (4096 at the chip's default setting). */
#define ABZ_COUNTS_PER_REV 4096
volatile int32_t  dbg_rev_last;        /* counts between the last two Z pulses (signed)    */
volatile int32_t  dbg_rev_min, dbg_rev_max;  /* smallest / largest |counts| per revolution */
volatile uint32_t dbg_rev_n;           /* revolutions measured                             */
volatile uint32_t dbg_rev_exact;       /* revolutions with exactly ABZ_COUNTS_PER_REV      */
volatile uint32_t dbg_rev_near;        /* revolutions within +-4 counts                    */
volatile uint32_t dbg_rev_period;      /* CPU cycles for the last revolution (-> RPM)      */
volatile uint32_t dbg_rev_reset;       /* write 1 over SWD to clear the stats above        */
static uint8_t  abz_prev;
static int8_t   abz_dir = 1;
static int32_t  z_last_count;
static uint32_t z_last_cyc;
static uint8_t  z_have;

static inline uint8_t abz_state(void)
{
  uint32_t a = GPIOA->IDR & 1u;            /* A = PA0 */
  uint32_t b = (GPIOC->IDR >> 3) & 1u;     /* B = PC3 */
  return (uint8_t)((a << 1) | b);
}
/* "Live" speed: time stamp of the last visit to every one of the 4096 count positions.
 * On each edge, (now - last visit of this same position) is the time of exactly one
 * revolution ending right now -> a full-turn speed updated on every edge (4096x per turn
 * instead of once per Z), and still free of edge-spacing (INL) error because it always
 * spans a whole turn. Only valid after 4096 steps in the same direction. */
static uint32_t pos_t[ABZ_COUNTS_PER_REV];
static volatile uint32_t abz_rev1_period;   /* cycles for the last full turn, ending at the last edge */
static volatile uint32_t abz_last_edge;     /* CYCCNT of the last edge                                */
static volatile uint32_t abz_run;           /* single steps in a row in the same direction            */

static inline void abz_edge(void)
{
  static const int8_t t[16] = { 0, +1, -1, 0,   -1, 0, 0, +1,   +1, 0, 0, -1,   0, -1, +1, 0 };
  uint32_t now = DWT->CYCCNT;
  uint8_t s = abz_state();
  uint8_t ch = s ^ abz_prev;
  if (ch == 0u) return;
  abz_prev = s;
  int32_t c = dbg_abz_count;
  if (ch == 3u) { c += 2 * abz_dir; dbg_abz_err++; abz_run = 0; }   /* both changed */
  else
  {
    int8_t d = t[(s ^ ch) << 2 | s];      /* (s ^ ch) = previous state */
    if (d != abz_dir) abz_run = 0; else abz_run++;
    c += d; abz_dir = d;
    uint32_t *slot = &pos_t[(uint32_t)c & (ABZ_COUNTS_PER_REV - 1u)];
    abz_rev1_period = now - *slot;
    *slot = now;
  }
  abz_last_edge = now;
  dbg_abz_count = c;
}
/* RPM filter: moving average of the last RPM_AVG_N revolution times. */
#define RPM_AVG_N 16
volatile uint32_t dbg_rev_period_avg;  /* averaged CPU cycles per revolution               */
volatile uint32_t dbg_rev_period_min, dbg_rev_period_max;  /* fastest / slowest revolution */
volatile uint32_t dbg_z_rejected;      /* Z pulses ignored (less than half a turn since last) */
static uint32_t per_buf[RPM_AVG_N];
static uint64_t per_sum;               /* 64-bit: 16 slow revolutions overflow 32 bits */
static uint8_t  per_idx, per_fill;

static inline void abz_z(void)
{
  int32_t  c   = dbg_abz_count;
  uint32_t cyc = DWT->CYCCNT;
  dbg_z_count++;
  if (z_have)
  {
    int32_t d  = c - z_last_count;
    int32_t ad = d < 0 ? -d : d;
    /* Z filter: a real Z comes once per turn. Anything less than half a turn after the
     * last one is noise, or the shaft rocking back over the index, so ignore it. */
    if (ad < ABZ_COUNTS_PER_REV / 2) { dbg_z_rejected++; return; }
    uint32_t per = cyc - z_last_cyc;
    dbg_count_at_z = c;
    dbg_rev_last   = d;
    dbg_rev_period = per;
    per_sum -= per_buf[per_idx];
    per_buf[per_idx] = per;
    per_sum += per;
    per_idx = (uint8_t)((per_idx + 1u) % RPM_AVG_N);
    if (per_fill < RPM_AVG_N) per_fill++;
    dbg_rev_period_avg = (uint32_t)(per_sum / per_fill);
    if (dbg_rev_n == 0 || per < dbg_rev_period_min) dbg_rev_period_min = per;
    if (dbg_rev_n == 0 || per > dbg_rev_period_max) dbg_rev_period_max = per;
    if (dbg_rev_n == 0) { dbg_rev_min = ad; dbg_rev_max = ad; }
    else { if (ad < dbg_rev_min) dbg_rev_min = ad; if (ad > dbg_rev_max) dbg_rev_max = ad; }
    dbg_rev_n++;
    if (ad == ABZ_COUNTS_PER_REV) dbg_rev_exact++;
    if (ad >= ABZ_COUNTS_PER_REV - 4 && ad <= ABZ_COUNTS_PER_REV + 4) dbg_rev_near++;
  }
  else dbg_count_at_z = c;
  z_last_count = c; z_last_cyc = cyc; z_have = 1;
}
static void abz_rev_reset_check(void)
{
  if (dbg_rev_reset)
  {
    __disable_irq();
    dbg_rev_n = dbg_rev_exact = dbg_rev_near = 0;
    dbg_rev_min = dbg_rev_max = dbg_rev_last = 0;
    dbg_abz_err = 0;
    dbg_z_rejected = 0;
    dbg_rev_period_avg = dbg_rev_period_min = dbg_rev_period_max = 0;
    for (int i = 0; i < RPM_AVG_N; i++) per_buf[i] = 0;
    per_sum = 0; per_idx = 0; per_fill = 0;
    z_have = 0;
    abz_run = 0;
    dbg_rev_reset = 0;
    __enable_irq();
  }
}

/* RPM outputs (x1000), computed with the calibrated clock dbg_clk_hz. */
extern volatile uint32_t dbg_clk_hz;
volatile int32_t dbg_abz_rpm_avg_x1000;   /* Z method, average of the last 16 revolutions       */
volatile int32_t dbg_abz_rpm_rev_x1000;   /* Z method, last revolution                           */
volatile int32_t dbg_abz_rpm_live_x1000;  /* full-turn sliding window, updated on every edge     */
static void abz_rpm_update(void)
{
  __disable_irq();
  uint64_t sum = per_sum; uint32_t fill = per_fill, last = dbg_rev_period;
  uint32_t p1 = abz_rev1_period, le = abz_last_edge, run = abz_run;
  __enable_irq();
  double clk = (double)dbg_clk_hz;
  dbg_abz_rpm_avg_x1000 = (fill && sum) ? (int32_t)(60000.0 * clk * fill / (double)sum + 0.5) : 0;
  dbg_abz_rpm_rev_x1000 = last ? (int32_t)(60000.0 * clk / (double)last + 0.5) : 0;
  /* Live value is valid after one full turn in one direction, and only while edges keep
   * coming: if the gap since the last edge is longer than 4 edge periods, the shaft has
   * slowed / stopped, so report the speed that the gap itself proves (or 0 after 0.5 s). */
  uint32_t gap = DWT->CYCCNT - le;
  if (run < ABZ_COUNTS_PER_REV || p1 == 0 || gap > dbg_clk_hz / 2) dbg_abz_rpm_live_x1000 = 0;
  else
  {
    double per = (double)p1;
    double gap_rev = (double)gap * ABZ_COUNTS_PER_REV;     /* turn time implied by the gap */
    if (gap_rev > 4.0 * per) per = gap_rev;
    dbg_abz_rpm_live_x1000 = (int32_t)(60000.0 * clk / per + 0.5);
  }
}
static void abz_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;     /* cycle counter for RPM */
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

  GPIO_InitTypeDef g = {0};
  g.Pull = GPIO_NOPULL;
  g.Mode = GPIO_MODE_IT_RISING_FALLING;
  g.Pin = GPIO_PIN_0;  HAL_GPIO_Init(GPIOA, &g);      /* A */
  g.Pin = GPIO_PIN_3;  HAL_GPIO_Init(GPIOC, &g);      /* B */
  g.Mode = GPIO_MODE_IT_RISING;
  g.Pin = GPIO_PIN_1;  HAL_GPIO_Init(GPIOA, &g);      /* Z */
  abz_prev = abz_state();
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0); HAL_NVIC_EnableIRQ(EXTI0_IRQn);
  HAL_NVIC_SetPriority(EXTI3_IRQn, 0, 0); HAL_NVIC_EnableIRQ(EXTI3_IRQn);
  HAL_NVIC_SetPriority(EXTI1_IRQn, 1, 0); HAL_NVIC_EnableIRQ(EXTI1_IRQn);
}
/* Lean handlers (no HAL callback chain): clear the flag first, then sample the pins,
 * so an edge that arrives while we are in here raises a fresh interrupt. */
void EXTI0_IRQHandler(void) { EXTI->PR1 = EXTI_PR1_PIF0; abz_edge(); }
void EXTI3_IRQHandler(void) { EXTI->PR1 = EXTI_PR1_PIF3; abz_edge(); }
void EXTI1_IRQHandler(void) { EXTI->PR1 = EXTI_PR1_PIF1; abz_z(); }
#endif /* ENABLE_ABZ == 3 */

/* Run the CPU at 170 MHz from the internal 16 MHz HSI (no crystal needed), so the
 * software A/B decoder keeps up with a motor. Falls back to 16 MHz if anything fails. */
volatile uint32_t dbg_sysclk;
/* The board has no crystal (checked: HSE and LSE never start), so the clock is the
 * internal RC oscillator. Its real speed was measured against the PC clock over SWD
 * (tools\read_encoder.ps1 -CalClock) and is used for every RPM calculation.
 * CLK_CAL_PPM = measured error of this board's HSI; 0 = trust the nominal clock. */
#define CLK_CAL_PPM  (-500)
volatile uint32_t dbg_clk_hz;          /* true CPU clock in Hz (write over SWD to re-calibrate) */
static void clock_up_170mhz(void)
{
  RCC_OscInitTypeDef o = {0};
  RCC_ClkInitTypeDef c = {0};
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);
  o.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  o.HSIState            = RCC_HSI_ON;
  o.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  o.PLL.PLLState        = RCC_PLL_ON;
  o.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
  o.PLL.PLLM            = RCC_PLLM_DIV4;     /* 16 / 4  = 4 MHz   */
  o.PLL.PLLN            = 85;                /* 4 * 85  = 340 MHz */
  o.PLL.PLLP            = RCC_PLLP_DIV2;
  o.PLL.PLLQ            = RCC_PLLQ_DIV2;
  o.PLL.PLLR            = RCC_PLLR_DIV2;     /* 340 / 2 = 170 MHz */
  if (HAL_RCC_OscConfig(&o) == HAL_OK)
  {
    c.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    c.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    c.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    c.APB1CLKDivider = RCC_HCLK_DIV1;
    c.APB2CLKDivider = RCC_HCLK_DIV1;
    (void)HAL_RCC_ClockConfig(&c, FLASH_LATENCY_4);
  }
  dbg_sysclk = HAL_RCC_GetHCLKFreq();
  dbg_clk_hz = (uint32_t)((double)dbg_sysclk * (1.0 + CLK_CAL_PPM * 1e-6) + 0.5);
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;     /* cycle counter: time stamps + pacing */
  DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
}

/* SPI position sampling, ~1 kHz (paced in the main loop). One packet per sample: with the
 * overlapped protocol the reply to the previous Position Read arrives while the next is sent.
 *   Position packet: [63:32]=revolution count RC, [31:6]=angle (26 bit), [5:0]=status */
volatile uint32_t dbg_pos_count;
volatile uint32_t dbg_travel;
volatile int32_t  dbg_angle_signed;   /* signed angle movement, 1 unit = 360/2^26 deg */
volatile uint32_t dbg_spi_rejected;   /* position frames dropped because the fault flag was set */
volatile uint32_t dbg_spi_outliers;   /* frames dropped because the position jumped impossibly  */
#define SPI_DROP_FAULT_FRAMES 1       /* 1 = drop fault-flag frames (filter), 0 = keep everything */
#define SPI_PERIOD_US 1000            /* one position sample every 1 ms                          */
#define SPI_WIN       1024            /* filtered RPM uses the last 1024 samples (~1 s)          */
#define SPI_OUTLIER   (67108864.0 / 16.0)  /* > 22.5 deg away from where the speed says -> drop  */
volatile int32_t  dbg_spi_rpm_avg_x1000;  /* filtered RPM from SPI, x1000                         */
volatile int32_t  dbg_spi_rpm_x1000;      /* raw RPM from the last two SPI samples (1 ms), x1000  */
volatile int32_t  dbg_spi_rpm_min_x1000, dbg_spi_rpm_max_x1000;  /* raw min / max since reset     */
volatile uint32_t dbg_spi_rpm_n;          /* raw SPI RPM samples since reset                      */
volatile uint32_t dbg_spi_rpm_reset;      /* write 1 over SWD to clear the SPI stats              */
volatile int32_t  dbg_turns;              /* whole turns since power-up, counted from the angle   */
volatile uint32_t dbg_spi_rate_hz;        /* position samples per second actually achieved        */

/* Filter: least-noise slope over a 1 s window. The window is split into an older and a
 * newer half; speed = (mean position of newer half - mean of older half) / (same for time).
 * This uses every sample (not just the two end points), so angle noise averages out
 * ~20x better than end-point differencing. Sums are exact 64-bit integers, updated in O(1). */
static int64_t  sw_pos[SPI_WIN];
static uint64_t sw_cyc[SPI_WIN];
static uint32_t sw_head, sw_fill;
static int64_t  sw_sp1, sw_sp2;       /* position sums: older / newer half */
static uint64_t sw_st1, sw_st2;       /* time sums:     older / newer half */
static double   sw_vel;               /* counts per CPU cycle (used by the outlier check) */
static int      sw_have_vel;
static int64_t  sp_last_pos;
static uint64_t sp_last_cyc;
static int      sp_have_last;
static uint32_t sp_out_run;

static void spi_win_clear(void)
{
  sw_head = sw_fill = 0; sw_sp1 = sw_sp2 = 0; sw_st1 = sw_st2 = 0; sw_have_vel = 0;
  sp_have_last = 0; sp_out_run = 0;
}

/* 32-bit cycle counter -> 64 bit (it wraps every 25 s at 170 MHz). Monotonic calls only. */
static uint64_t cyc_extend(uint32_t c)
{
  static uint32_t last; static uint64_t hi;
  if (c < last) hi += 1ull << 32;
  last = c;
  return hi | c;
}

static void spi_win_add(int64_t pos, uint64_t cyc)
{
  const uint32_t H = SPI_WIN / 2;
  if (sw_fill < SPI_WIN)
  {
    sw_pos[sw_head] = pos; sw_cyc[sw_head] = cyc;
    sw_head = (sw_head + 1u) % SPI_WIN;
    if (++sw_fill < SPI_WIN) return;
    sw_sp1 = sw_sp2 = 0; sw_st1 = sw_st2 = 0;            /* just filled: head is 0 again */
    for (uint32_t i = 0; i < H; i++)       { sw_sp1 += sw_pos[i]; sw_st1 += sw_cyc[i]; }
    for (uint32_t i = H; i < SPI_WIN; i++) { sw_sp2 += sw_pos[i]; sw_st2 += sw_cyc[i]; }
  }
  else
  {
    uint32_t o = sw_head, m = (sw_head + H) % SPI_WIN;   /* oldest, oldest of newer half */
    sw_sp1 += sw_pos[m] - sw_pos[o];  sw_st1 += sw_cyc[m] - sw_cyc[o];
    sw_sp2 += pos - sw_pos[m];        sw_st2 += cyc - sw_cyc[m];
    sw_pos[o] = pos; sw_cyc[o] = cyc;
    sw_head = (sw_head + 1u) % SPI_WIN;
  }
  uint64_t dt = sw_st2 - sw_st1;
  if (dt)
  {
    sw_vel = (double)(sw_sp2 - sw_sp1) / (double)dt;
    sw_have_vel = 1;
    double rpm = sw_vel * 60.0 * (double)dbg_clk_hz / 67108864.0;
    if (rpm < 0) rpm = -rpm;
    dbg_spi_rpm_avg_x1000 = (int32_t)(rpm * 1000.0 + 0.5);
  }
}

static void enc_pos_update(void)
{
  uint32_t cyc_of_reply = xfer_last_cyc;                     /* when this reply was asked for */
  int      reply_is_pos = (xfer_last_cmd == TW39_CW_POS_READ);
  uint64_t p = tw39_xfer(TW39_CW_POS_READ, 0);
  if (dbg_spi_rpm_reset)
  {
    spi_win_clear(); dbg_spi_rpm_avg_x1000 = 0;
    dbg_spi_rpm_n = 0; dbg_spi_rejected = 0; dbg_spi_outliers = 0;
    dbg_spi_rpm_reset = 0;
  }
  if (!reply_is_pos) return;                 /* reply to a register read, not a position */
#if SPI_DROP_FAULT_FRAMES
  if (p & 0x20u) { dbg_spi_rejected++; return; }   /* chip's fault flag (bit 5) set */
#endif
  /* Turns are counted here from the 26-bit angle. The chip's own turn count (RC, bits
   * 63:32) is NOT usable: with the shaft spinning it was seen adding ~228 turns, in the
   * wrong direction, while the shaft made 99 (which broke the SPI RPM). The new position is
   * the one closest to where the last speed says the shaft should be. */
  static int pos_started;
  uint32_t ang = (uint32_t)(p >> 6) & 0x3FFFFFFu;
  uint64_t cyc = cyc_extend(cyc_of_reply);
  int64_t  expect = sp_last_pos;
  if (sp_have_last && sw_have_vel) expect += (int64_t)(sw_vel * (double)(cyc - sp_last_cyc));
  int32_t  err = ((int32_t)((ang - (uint32_t)expect) << 6)) >> 6;  /* -half .. +half turn */
  int64_t  pos = pos_started ? expect + err : (int64_t)ang;

  /* Outlier filter: the shaft cannot jump. Compare with where the filtered speed says it
   * should be; drop up to 2 bad frames in a row, a 3rd means it really moved -> restart. */
  if (sp_have_last && sw_have_vel)
  {
    if (err > SPI_OUTLIER || err < -SPI_OUTLIER)
    {
      dbg_spi_outliers++;
      if (++sp_out_run < 3) return;
      spi_win_clear();
    }
  }
  sp_out_run = 0;

  /* Raw (unfiltered) RPM: this sample vs. the previous one, 1 ms apart. */
  if (sp_have_last && cyc > sp_last_cyc)
  {
    double rpm = (double)(pos - sp_last_pos) * 60.0 * (double)dbg_clk_hz
               / (67108864.0 * (double)(cyc - sp_last_cyc));
    if (rpm < 0) rpm = -rpm;
    int32_t r = (int32_t)(rpm * 1000.0 + 0.5);
    dbg_spi_rpm_x1000 = r;
    if (dbg_spi_rpm_n == 0 || r < dbg_spi_rpm_min_x1000) dbg_spi_rpm_min_x1000 = r;
    if (dbg_spi_rpm_n == 0 || r > dbg_spi_rpm_max_x1000) dbg_spi_rpm_max_x1000 = r;
    dbg_spi_rpm_n++;
  }
  /* Total / signed travel (1 unit = 360/2^26 deg), compared against ABZ counts. */
  if (sp_have_last)
  {
    int64_t d = pos - sp_last_pos;
    dbg_travel += (uint32_t)(d < 0 ? -d : d);
    dbg_angle_signed += (int32_t)d;
  }
  sp_last_pos = pos; sp_last_cyc = cyc; sp_have_last = 1; pos_started = 1;
  dbg_turns = (int32_t)(pos >> 26);
  spi_win_add(pos, cyc);

  dbg_raw_pos_hi = (uint32_t)(p >> 32);
  dbg_raw_pos_lo = (uint32_t)p;
  dbg_pos_count++;
}

static void enc_probe(void)
{
  static int spi_ready = 0;
  if (!spi_ready) { enc_spi_setup(); HAL_Delay(15); spi_ready = 1; }  /* chip restart takes up to 10 ms */

  uint64_t raw_id = 0, raw_rev = 0, raw_pos = 0;
  uint16_t chip_id  = tw39_read_reg(TW39_REG_CHIP_ID,  &raw_id);
  uint16_t chip_rev = tw39_read_reg(TW39_REG_CHIP_REV, &raw_rev);

  dbg_chip_id = chip_id;  dbg_chip_rev = chip_rev;
  dbg_raw_id_hi = (uint32_t)(raw_id >> 32);  dbg_raw_id_lo = (uint32_t)raw_id;
  dbg_count++;

  /* UART text only when the result changes: printing blocks for ~25 ms, which would
   * leave a hole in the 1 kHz position sampling every second. */
  static uint32_t last_logged = 0xFFFFFFFFu;
  if (chip_id == last_logged) return;
  last_logged = chip_id;

  log_printf("\r\n=== iC-TW39 check ===\r\n");
  log_printf("CHIP_ID  = 0x%04X (expect 0x%04X)   raw=0x%08lX%08lX\r\n",
             chip_id, (unsigned)TW39_CHIP_ID_VALUE,
             (unsigned long)(raw_id >> 32), (unsigned long)raw_id);
  log_printf("CHIP_REV = 0x%04X (0x1031=Y2, 0x2051=Y3) raw=0x%08lX%08lX\r\n",
             chip_rev, (unsigned long)(raw_rev >> 32), (unsigned long)raw_rev);

  if (chip_id == TW39_CHIP_ID_VALUE)
  {
    log_printf("RESULT: iC-TW39 CONFIRMED\r\n");

    /* Bonus: read the angle so you can see it change when the magnet turns. */
    tw39_xfer(TW39_CW_POS_READ, 0);
    HAL_Delay(1);
    raw_pos = tw39_xfer(TW39_CW_POS_READ, 0);
    dbg_raw_pos_hi = (uint32_t)(raw_pos >> 32);  dbg_raw_pos_lo = (uint32_t)raw_pos;
    log_printf("Position: RC=0x%08lX  angle(raw)=0x%07lX  status=0x%02X%s\r\n",
               (unsigned long)(raw_pos >> 32),
               (unsigned long)((raw_pos >> 6) & 0x3FFFFFFu),
               (unsigned)(raw_pos & 0x3Fu),
               (raw_pos & 0x20u) ? "  (FATAL FAULT flag set)" : "");
  }
  else if (raw_id == 0 || raw_id == 0xFFFFFFFFFFFFFFFFull)
  {
    log_printf("RESULT: no answer on MISO (all %s). Check 3.3V power, NCS, MISO/MOSI/SCLK wiring.\r\n",
               raw_id ? "ones" : "zeros");
  }
  else
  {
    log_printf("RESULT: something answered but CHIP_ID != 0x%04X -> not an iC-TW39 (or wiring/timing issue).\r\n",
               (unsigned)TW39_CHIP_ID_VALUE);
  }
}

/* ---- CAN output (FDCAN2: PB6 = TX, PB5 = RX), classic CAN, 500 kbit/s -------------
 * Three 8-byte frames, little-endian, 100 times per second. The receiver is
 * CANtransceiver/src/main.cpp (Teensy CAN2) - keep the two layouts identical.
 *   0x100  uint32 angle (26 bit, 360 deg = 2^26)     | int32 turns
 *   0x101  int32  ABZ RPM x1000 (live, full turn)    | int32 SPI RPM x1000 (1 s average)
 *   0x102  int32  ABZ count | uint8 SPI status | uint8 flags (bit0 = chip ID ok) | uint16 sequence */
#define CAN_ID_POSITION  0x100u
#define CAN_ID_SPEED     0x101u
#define CAN_ID_STATUS    0x102u
#define CAN_EVERY_N      10u               /* loop runs at 1 kHz -> 100 Hz */
volatile uint32_t dbg_can_tx;              /* frames queued for sending                       */
volatile uint32_t dbg_can_drop;            /* frames skipped because the TX FIFO was full     */
volatile uint32_t dbg_can_psr;             /* FDCAN protocol status register                  */
volatile uint32_t dbg_can_ecr;             /* FDCAN error counter register (bits 7:0 = TX)    */

static void can_send(uint32_t id, const void *data)
{
  FDCAN_TxHeaderTypeDef h = {0};
  h.Identifier          = id;
  h.IdType              = FDCAN_STANDARD_ID;
  h.TxFrameType         = FDCAN_DATA_FRAME;
  h.DataLength          = FDCAN_DLC_BYTES_8;
  h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  h.BitRateSwitch       = FDCAN_BRS_OFF;
  h.FDFormat            = FDCAN_CLASSIC_CAN;
  h.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0 ||
      HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &h, (uint8_t *)data) != HAL_OK) dbg_can_drop++;
  else dbg_can_tx++;
}

static void can_update(void)
{
  static uint32_t div;
  static uint16_t seq;
  if (++div < CAN_EVERY_N) return;
  div = 0;

  dbg_can_psr = hfdcan2.Instance->PSR;
  dbg_can_ecr = hfdcan2.Instance->ECR;
  if (dbg_can_psr & FDCAN_PSR_BO) CLEAR_BIT(hfdcan2.Instance->CCCR, FDCAN_CCCR_INIT);  /* leave bus-off */

  uint32_t lo = dbg_raw_pos_lo;
  struct { uint32_t angle; int32_t turns; } pos = { (lo >> 6) & 0x3FFFFFFu, dbg_turns };
  struct { int32_t abz, spi; } spd = { 0, dbg_spi_rpm_avg_x1000 };
  struct { int32_t count; uint8_t status, flags; uint16_t seq; } st = { 0, (uint8_t)(lo & 0x3Fu), 0, seq++ };
#if ENABLE_ABZ == 3
  spd.abz  = dbg_abz_rpm_live_x1000;
  st.count = dbg_abz_count;
#endif
  if (dbg_chip_id == TW39_CHIP_ID_VALUE) st.flags |= 1u;

  can_send(CAN_ID_POSITION, &pos);
  can_send(CAN_ID_SPEED,    &spd);
  can_send(CAN_ID_STATUS,   &st);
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
  clock_up_170mhz();

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI3_Init();
  MX_USART1_UART_Init();
  MX_FDCAN2_Init();
  /* USER CODE BEGIN 2 */
#if ENABLE_ABZ
  abz_init();   /* ABZ quadrature counter (TIM2) + Z interrupt */
#endif

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    static uint32_t t_probe = 0;
    static int first = 1;
    if (first || (HAL_GetTick() - t_probe) >= 1000u)   /* ID check + UART text, 1x per second */
    {
      enc_probe();
      t_probe = HAL_GetTick();
      first = 0;
    }
    enc_pos_update();                                    /* angle, 1000x per second */
#if ENABLE_ABZ == 3
    abz_rev_reset_check();
    abz_rpm_update();
#endif
    can_update();                                        /* send over CAN2, 100x per second */
    /* Pace to one sample every SPI_PERIOD_US (each sample is time-stamped, so small
     * jitter here does not affect the RPM). Also count the achieved sample rate. */
    {
      static uint32_t t_next, t_rate, n_rate, init;
      uint32_t per = dbg_sysclk / 1000000u * SPI_PERIOD_US;
      if (!init) { t_next = DWT->CYCCNT; t_rate = HAL_GetTick(); init = 1; }
      t_next += per;
      if ((int32_t)(DWT->CYCCNT - t_next) > 0) t_next = DWT->CYCCNT;   /* fell behind: don't burst */
      while ((int32_t)(DWT->CYCCNT - t_next) < 0) { }
      n_rate++;
      if (HAL_GetTick() - t_rate >= 1000u) { dbg_spi_rate_hz = n_rate; n_rate = 0; t_rate += 1000u; }
    }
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief FDCAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN2_Init(void)
{

  /* USER CODE BEGIN FDCAN2_Init 0 */

  /* USER CODE END FDCAN2_Init 0 */

  /* USER CODE BEGIN FDCAN2_Init 1 */

  /* USER CODE END FDCAN2_Init 1 */
  hfdcan2.Instance = FDCAN2;
  hfdcan2.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan2.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan2.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan2.Init.AutoRetransmission = DISABLE;
  hfdcan2.Init.TransmitPause = DISABLE;
  hfdcan2.Init.ProtocolException = DISABLE;
  hfdcan2.Init.NominalPrescaler = 16;
  hfdcan2.Init.NominalSyncJumpWidth = 1;
  hfdcan2.Init.NominalTimeSeg1 = 1;
  hfdcan2.Init.NominalTimeSeg2 = 1;
  hfdcan2.Init.DataPrescaler = 1;
  hfdcan2.Init.DataSyncJumpWidth = 1;
  hfdcan2.Init.DataTimeSeg1 = 1;
  hfdcan2.Init.DataTimeSeg2 = 1;
  hfdcan2.Init.StdFiltersNbr = 0;
  hfdcan2.Init.ExtFiltersNbr = 0;
  hfdcan2.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN2_Init 2 */
  /* CubeMX's bit timing assumes a 16 MHz clock, but the firmware runs FDCAN from the
   * 170 MHz PCLK1. Set 500 kbit/s here (80% sample point), then start the bus. */
  if (HAL_RCC_GetPCLK1Freq() > 32000000u)
  {                                        /* 170 MHz / (17 * 20) = 500 kbit/s */
    hfdcan2.Init.NominalPrescaler = 17; hfdcan2.Init.NominalTimeSeg1 = 15;
    hfdcan2.Init.NominalTimeSeg2  = 4;  hfdcan2.Init.NominalSyncJumpWidth = 4;
  }
  else
  {                                        /* 16 MHz / (2 * 16) = 500 kbit/s */
    hfdcan2.Init.NominalPrescaler = 2;  hfdcan2.Init.NominalTimeSeg1 = 12;
    hfdcan2.Init.NominalTimeSeg2  = 3;  hfdcan2.Init.NominalSyncJumpWidth = 3;
  }
  hfdcan2.Init.AutoRetransmission = ENABLE;
  if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK) Error_Handler();
  if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK) Error_Handler();
  /* USER CODE END FDCAN2_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_4BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 7;
  hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC3 */
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA0 PA1 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA15 */
  GPIO_InitStruct.Pin = GPIO_PIN_15;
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
