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
SPI_HandleTypeDef hspi3;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI3_Init(void);
static void MX_USART1_UART_Init(void);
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
static inline void abz_edge(void)
{
  static const int8_t t[16] = { 0, +1, -1, 0,   -1, 0, 0, +1,   +1, 0, 0, -1,   0, -1, +1, 0 };
  uint8_t s = abz_state();
  uint8_t ch = s ^ abz_prev;
  if (ch == 3u)        { dbg_abz_count += 2 * abz_dir; dbg_abz_err++; }   /* both changed */
  else if (ch != 0u)   { int8_t d = t[(abz_prev << 2) | s]; dbg_abz_count += d; abz_dir = d; }
  abz_prev = s;
}
/* RPM filter: moving average of the last RPM_AVG_N revolution times. */
#define RPM_AVG_N 16
volatile uint32_t dbg_rev_period_avg;  /* averaged CPU cycles per revolution               */
volatile uint32_t dbg_rev_period_min, dbg_rev_period_max;  /* fastest / slowest revolution */
volatile uint32_t dbg_z_rejected;      /* Z pulses ignored (less than half a turn since last) */
static uint32_t per_buf[RPM_AVG_N];
static uint32_t per_sum;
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
    dbg_rev_period_avg = per_sum / per_fill;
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
    dbg_rev_reset = 0;
    __enable_irq();
  }
}
static void abz_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;     /* cycle counter for RPM */
  DWT->CYCCNT = 0;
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
}

/* Fast position sampling (every ~20 ms). One packet per sample: with the overlapped
 * protocol the reply to the previous Position Read arrives while the next is sent.
 *   Position packet: [63:32]=revolution count RC, [31:6]=angle (26 bit), [5:0]=status */
volatile uint32_t dbg_pos_count;
volatile uint32_t dbg_travel;
volatile int32_t  dbg_angle_signed;   /* signed angle movement, 1 unit = 360/2^26 deg */
volatile uint32_t dbg_spi_rejected;   /* position frames dropped because the fault flag was set */
#define SPI_DROP_FAULT_FRAMES 1       /* 1 = drop fault-flag frames (filter), 0 = keep everything */
#define SPI_AVG_N 16                  /* filtered SPI RPM spans the last 16 samples (~320 ms) */
volatile int32_t  dbg_spi_rpm_avg_x100;  /* filtered RPM from SPI, x100                   */
volatile int32_t  dbg_spi_rpm_x100;   /* raw RPM from the last two SPI samples, x100   */
volatile int32_t  dbg_spi_rpm_min_x100, dbg_spi_rpm_max_x100;  /* raw min / max since reset */
volatile uint32_t dbg_spi_rpm_n;      /* raw SPI RPM samples since reset               */
volatile uint32_t dbg_spi_rpm_reset;  /* write 1 over SWD to clear min / max           */
static void enc_pos_update(void)
{
  uint32_t cyc_of_reply = xfer_last_cyc;                     /* when this reply was asked for */
  int      reply_is_pos = (xfer_last_cmd == TW39_CW_POS_READ);
  uint64_t p = tw39_xfer(TW39_CW_POS_READ, 0);
#if SPI_DROP_FAULT_FRAMES
  /* SPI filter: drop frames with the chip's fault flag (bit 5) set. */
  if (p & 0x20u) { dbg_spi_rejected++; return; }
#endif

  /* Raw (unfiltered) RPM from SPI alone: full multi-turn position (turn count + angle)
   * now vs. the previous sample, divided by the time between them. No averaging. */
  {
    static int64_t  prev_pos; static uint32_t prev_cyc; static int have = 0;
    int32_t rc  = ((int32_t)((uint32_t)(p >> 32) << 8)) >> 8;      /* 24-bit signed turns */
    int64_t pos = (int64_t)rc * 67108864LL + (int64_t)((p >> 6) & 0x3FFFFFFu);
    /* Filter: ring of the last SPI_AVG_N+1 (position, time) samples. Filtered RPM =
     * (newest - oldest position) / (newest - oldest time), i.e. the average speed over
     * the whole window -- same idea as the ABZ 16-revolution average. */
    static int64_t  ring_pos[SPI_AVG_N + 1];
    static uint32_t ring_cyc[SPI_AVG_N + 1];
    static uint8_t  ring_head, ring_fill;
    if (dbg_spi_rpm_reset) { have = 0; ring_fill = 0; dbg_spi_rpm_n = 0; dbg_spi_rpm_reset = 0; }
    if (!reply_is_pos) ring_fill = 0;
    else
    {
      ring_pos[ring_head] = pos; ring_cyc[ring_head] = cyc_of_reply;
      uint8_t newest = ring_head;
      ring_head = (uint8_t)((ring_head + 1u) % (SPI_AVG_N + 1));
      if (ring_fill < SPI_AVG_N + 1) ring_fill++;
      if (ring_fill >= 2)
      {
        uint8_t oldest = (ring_fill < SPI_AVG_N + 1) ? 0 : ring_head;
        if (ring_fill < SPI_AVG_N + 1) oldest = (uint8_t)((newest + SPI_AVG_N + 2 - ring_fill) % (SPI_AVG_N + 1));
        uint32_t dc = ring_cyc[newest] - ring_cyc[oldest];
        int64_t  dp = ring_pos[newest] - ring_pos[oldest];
        if (dc > 0)
        {
          double rpm = (double)dp * 60.0 * (double)SystemCoreClock / (67108864.0 * (double)dc);
          if (rpm < 0) rpm = -rpm;
          dbg_spi_rpm_avg_x100 = (int32_t)(rpm * 100.0 + 0.5);
        }
      }
    }
    if (reply_is_pos)
    {
      if (have)
      {
        uint32_t dc = cyc_of_reply - prev_cyc;
        int64_t  dp = pos - prev_pos;
        if (dc > 0)
        {
          double rpm = (double)dp * 60.0 * (double)SystemCoreClock / (67108864.0 * (double)dc);
          if (rpm < 0) rpm = -rpm;
          int32_t r100 = (int32_t)(rpm * 100.0 + 0.5);
          dbg_spi_rpm_x100 = r100;
          if (dbg_spi_rpm_n == 0 || r100 < dbg_spi_rpm_min_x100) dbg_spi_rpm_min_x100 = r100;
          if (dbg_spi_rpm_n == 0 || r100 > dbg_spi_rpm_max_x100) dbg_spi_rpm_max_x100 = r100;
          dbg_spi_rpm_n++;
        }
      }
      prev_pos = pos; prev_cyc = cyc_of_reply; have = 1;
    }
    else have = 0;               /* reply to a register read: not a position, restart */
  }
  /* Total distance travelled (sum of |angle change|, 1 unit = 360/2^26 deg). Used to
   * compare against ABZ edge counts. */
  static uint32_t prev_angle; static int have_prev = 0;
  uint32_t ang = (uint32_t)(p >> 6) & 0x3FFFFFFu;
  if (have_prev)
  {
    int32_t d = ((int32_t)((ang - prev_angle) << 6)) >> 6;   /* signed 26-bit delta */
    dbg_travel += (uint32_t)(d < 0 ? -d : d);
    dbg_angle_signed += d;
  }
  prev_angle = ang; have_prev = 1;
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
    enc_pos_update();                                    /* angle, ~50x per second */
#if ENABLE_ABZ == 3
    abz_rev_reset_check();
#endif
    HAL_Delay(20);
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
