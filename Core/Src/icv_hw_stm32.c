/*
 * IC VISION v5 - icv_hw.h for NUCLEO-F401RE (HAL + direct registers).
 *
 * Socket -> MCU (each through 1 kohm), ADC1 channel
 *   S1 PA0 IN0    S2 PA1 IN1    S3 PA4 IN4    S4 PB0 IN8    S5 PC1 IN11   S6 PC0 IN10
 *   S7 PB1 IN9    S8 PA10 --    S9 PB5 --     S10 PA7 IN7   S11 PA6 IN6   S12 PC2 IN12
 *   S13 PC3 IN13  S14 PC4 IN14  S15 PC5 IN15  S16 = relay K9 COM (no MCU pin)
 * Q1 gate PB13 (S7 -> GND), Q2 gate PB14 (S8 -> GND): HIGH = on.
 * Relay module IN1 PB15 = K9 (DUT power), IN2 PA11 = K1 (op-amp, kept off here): LOW = relay on.
 */
#include "main.h"
#include "icv_hw.h"
#include "ina219.h"

typedef struct { GPIO_TypeDef *port; uint8_t pin; int8_t ch; } sock_t;
static const sock_t SOCK[16] = {
    [1]  = { GPIOA,  0,  0 }, [2]  = { GPIOA,  1,  1 }, [3]  = { GPIOA,  4,  4 }, [4]  = { GPIOB,  0,  8 },
    [5]  = { GPIOC,  1, 11 }, [6]  = { GPIOC,  0, 10 }, [7]  = { GPIOB,  1,  9 }, [8]  = { GPIOA, 10, -1 },
    [9]  = { GPIOB,  5, -1 }, [10] = { GPIOA,  7,  7 }, [11] = { GPIOA,  6,  6 }, [12] = { GPIOC,  2, 12 },
    [13] = { GPIOC,  3, 13 }, [14] = { GPIOC,  4, 14 }, [15] = { GPIOC,  5, 15 },
};

#define Q1_PORT GPIOB
#define Q1_PIN  13
#define Q2_PORT GPIOB
#define Q2_PIN  14
#define K9_PORT GPIOB
#define K9_PIN  15
#define K1_PORT GPIOA
#define K1_PIN  11

#define ADC_AVG 8
#define ADC_CH_VREFINT 17u
#ifndef VREFINT_CAL_RAW
#define VREFINT_CAL_RAW (*(const uint16_t *)0x1FFF7A2AUL)   /* VREFINT at VDDA = 3.3 V, 30 degC */
#endif

static bool  s_ina;
static float s_vdda = 3.3f;

/* ---------------- GPIO ---------------- */
enum { M_IN = 0u, M_OUT = 1u, M_AF = 2u, M_AN = 3u };
enum { PL_NONE = 0u, PL_UP = 1u, PL_DOWN = 2u };

static void cfg(GPIO_TypeDef *g, uint8_t n, uint32_t mode, uint32_t pull)
{
    uint32_t s = 2u * n;
    g->OTYPER &= ~(1u << n);
    g->PUPDR = (g->PUPDR & ~(3u << s)) | (pull << s);
    g->MODER = (g->MODER & ~(3u << s)) | (mode << s);
}
static inline void wr(GPIO_TypeDef *g, uint8_t n, bool v) { g->BSRR = v ? (1u << n) : (1u << (n + 16u)); }

void hw_sock_mode(uint8_t s, hw_mode_t m)
{
    if (s < 1 || s > ICV_SOCK_MCU) return;
    const sock_t *k = &SOCK[s];
    switch (m) {
        case HW_OUT0:   wr(k->port, k->pin, false); cfg(k->port, k->pin, M_OUT, PL_NONE); break;   /* ODR first: no glitch */
        case HW_OUT1:   wr(k->port, k->pin, true);  cfg(k->port, k->pin, M_OUT, PL_NONE); break;
        case HW_PULLUP: cfg(k->port, k->pin, M_IN, PL_UP);   break;
        case HW_PULLDN: cfg(k->port, k->pin, M_IN, PL_DOWN); break;
        default:        cfg(k->port, k->pin, k->ch >= 0 ? M_AN : M_IN, PL_NONE); break;
    }
}

bool hw_sock_read(uint8_t s) { const sock_t *k = &SOCK[s]; return (k->port->IDR >> k->pin) & 1u; }
bool hw_sock_has_adc(uint8_t s) { return s >= 1 && s <= ICV_SOCK_MCU && SOCK[s].ch >= 0; }

/* ---------------- ADC ---------------- */
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}
void hw_delay_us(uint32_t us)
{
    uint32_t n = us * (SystemCoreClock / 1000000u), t0 = DWT->CYCCNT;
    while (DWT->CYCCNT - t0 < n) { }
}
void     hw_delay_ms(uint32_t ms) { HAL_Delay(ms); }
uint32_t hw_ms(void)              { return HAL_GetTick(); }

static uint16_t adc_read(uint8_t ch)
{
    ADC1->SQR3 = ch;
    ADC1->SR   = 0;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    uint32_t guard = 100000;
    while (!(ADC1->SR & ADC_SR_EOC) && --guard) { }
    return (uint16_t)ADC1->DR;
}

static void adc_init(void)
{
    __HAL_RCC_ADC1_CLK_ENABLE();
    ADC1_COMMON->CCR = (ADC1_COMMON->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0 | ADC_CCR_TSVREFE;   /* /4, VREFINT on */
    ADC1->CR1 = 0;
    ADC1->CR2 = 0;
    uint32_t s1 = 0, s2 = 0;
    for (uint32_t i = 0; i < 10; i++) s2 |= 4u << (3u * i);          /* ch0-9: 84 cycles (1 kohm source) */
    for (uint32_t i = 0; i < 9;  i++) s1 |= 4u << (3u * i);          /* ch10-18 */
    s1 = (s1 & ~(7u << (3u * (ADC_CH_VREFINT - 10u)))) | (7u << (3u * (ADC_CH_VREFINT - 10u)));
    ADC1->SMPR1 = s1;
    ADC1->SMPR2 = s2;
    ADC1->SQR1  = 0;
    ADC1->CR2   = ADC_CR2_ADON;
    hw_delay_us(20);
}

void hw_vdda_measure(void)
{
    uint32_t s = 0;
    for (uint8_t i = 0; i < 16; i++) s += adc_read(ADC_CH_VREFINT);
    float raw = s / 16.0f;
    uint16_t cal = VREFINT_CAL_RAW;
    s_vdda = (raw > 100.0f && cal > 1300 && cal < 1800) ? 3.3f * cal / raw : 3.3f;
}
float hw_vdda(void) { return s_vdda; }

/* The ADC samples the pad directly, so it also reads a pin in input + pull mode (contact scan). */
float hw_sock_volts(uint8_t s)
{
    if (!hw_sock_has_adc(s)) return -1.0f;
    uint32_t a = 0;
    for (uint8_t i = 0; i < ADC_AVG; i++) a += adc_read((uint8_t)SOCK[s].ch);
    return (float)a * s_vdda / (ADC_AVG * 4095.0f);
}

/* ---------------- power ---------------- */
void hw_power(bool on) { wr(K9_PORT, K9_PIN, !on); }                  /* relay module: LOW = on */
void hw_gnd(bool a, bool b) { wr(Q1_PORT, Q1_PIN, a); wr(Q2_PORT, Q2_PIN, b); }

bool  hw_has_idd(void)    { return s_ina; }
float hw_idd_raw_mA(void) { return s_ina ? ina219_current_mA() : 0.0f; }
float hw_vcc(void)
{
    if (!s_ina) return s_vdda;
    float v = ina219_bus_V();
    return (v < 1.0f) ? s_vdda : v;                                   /* failed read: fall back */
}

void hw_set_ina(bool present) { s_ina = present; }

/* call once, before anything else touches the socket */
void hw_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    dwt_init();
    /* relays off before their pins become outputs: write ODR HIGH first */
    wr(K9_PORT, K9_PIN, true); cfg(K9_PORT, K9_PIN, M_OUT, PL_NONE);
    wr(K1_PORT, K1_PIN, true); cfg(K1_PORT, K1_PIN, M_OUT, PL_NONE);
    wr(Q1_PORT, Q1_PIN, false); cfg(Q1_PORT, Q1_PIN, M_OUT, PL_NONE);
    wr(Q2_PORT, Q2_PIN, false); cfg(Q2_PORT, Q2_PIN, M_OUT, PL_NONE);
    for (uint8_t s = 1; s <= ICV_SOCK_MCU; s++) hw_sock_mode(s, HW_HIZ);
    adc_init();
    hw_vdda_measure();
}
