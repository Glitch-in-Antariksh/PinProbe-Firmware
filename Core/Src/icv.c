/*
 * IC VISION v5 - logic IC tester application, NUCLEO-F401RE, STM32CubeIDE / HAL.
 *
 * Test engine: icv_core.c (what is measured: see icv_core.h). Hardware: icv_hw_stm32.c.
 *
 * CubeMX (.ioc): NUCLEO-F401RE defaults (84 MHz, USART2 PA2/PA3 115200 8N1 with "USART2 global
 * interrupt" enabled), I2C1 enabled (any pins: this file moves it to PB8/PB9). Nothing else.
 * main.c: #include "icv.h"; icv_init() after the MX_..._Init() calls; icv_loop() inside while (1).
 * Do not define HAL_UART_RxCpltCallback / TxCpltCallback / ErrorCallback anywhere else.
 *
 * The chip is unpowered (relay K9 off) except during a test: insert and remove chips any time
 * the screen is not showing TESTING.
 *
 * Buttons  RUN (blue B1): test             SEL (D8) short: next result page / next IC type in idle
 *          SEL long: back to idle          MAN (D5) short: lot mode on/off, long: reset lot stats
 * LEDs     green (D7) PASS/MARGINAL   red (D10) FAIL / wrong part / setup problem   D3 heartbeat
 */
#include "main.h"
#include "icv.h"
#include "icv_core.h"
#include "icv_hw.h"
#include "ina219.h"
#include "oled.h"

#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern UART_HandleTypeDef huart2;
extern I2C_HandleTypeDef  hi2c1;

/* icv_hw_stm32.c */
void  hw_init(void);
void  hw_set_ina(bool present);
void  hw_vdda_measure(void);
float hw_vdda(void);

/* ============================== CONFIG ============================== */
#define FW_VERSION    "icvision-f401-hal-5.0"
#define SHUNT_OHMS    10.0f          /* INA219 #1 shunt: 10.0 = R100 replaced (option A), 0.1 = as shipped */
#define SHUNT_MAX_MA  30.0f          /* full scale; 400 for 0.1 ohm */
#define AUTO_START    1              /* 1 = test automatically when a chip is inserted */
#define OLED_SH1106   0
#define OLED_ADDR     0x3C
#define OLED_ADDR_ALT 0x3D
#define INA_ADDR      0x40
#define I2C_HZ        400000
#define I2C_HZ_SAFE   100000

#define BTN_SEL_PORT GPIOA
#define BTN_SEL_PIN  9               /* D8 */
#define BTN_RUN_PORT GPIOC
#define BTN_RUN_PIN  13              /* B1 */
#define BTN_MAN_PORT GPIOB
#define BTN_MAN_PIN  4               /* D5 */
#define BUZ_PORT     GPIOB
#define BUZ_PIN      10              /* D6 -> 1 k -> 2N2222 */
#define LEDP_PORT    GPIOA
#define LEDP_PIN     8               /* D7 green */
#define LEDF_PORT    GPIOB
#define LEDF_PIN     6               /* D10 red */
#define HB_PORT      GPIOB
#define HB_PIN       3               /* D3 heartbeat */

#define SCAN_MS      400u            /* idle contact scan period (chip unpowered) */
#define LONG_MS      800u
#define DEBOUNCE_MS  30u
#define PAT_MIN_N    8u              /* PAT limits start after this many good parts */

/* ============================== STATE ============================== */
typedef enum { UI_IDLE, UI_BUSY, UI_RESULT, UI_ALERT } UiMode;

static icv_result_t R;
static bool        haveResult;
static UiMode      ui = UI_IDLE;
static uint8_t     resPage;
static const icv_chip_t *selType;            /* NULL = auto identify */
static bool        inaOk, oledOk;
static icv_scan_t  idleScan;
static bool        armed = true;            /* auto-start allowed (reset when the socket empties) */
static uint8_t     okStreak;
static uint32_t    i2cRecoveries, i2cHz = I2C_HZ, i2cRecT, i2cRecBurst;
static const char *resetCause = "?";
static const char *alertMsg;
static bool        patFlag;

typedef struct { uint32_t n; float mean, m2; } wf_t;
static struct {
    bool on;
    const icv_chip_t *c;
    uint32_t total, bins[6];
    wf_t idd, voh, vol;
} LOT;

static void flush(void);
static void i2c_recover(void);

/* ============================== GPIO helpers ============================== */
enum { M_IN = 0u, M_OUT = 1u, M_AF = 2u, M_AN = 3u };
enum { PL_NONE = 0u, PL_UP = 1u, PL_DOWN = 2u };
static void pin_cfg(GPIO_TypeDef *g, uint8_t n, uint32_t mode, uint32_t pull)
{
    uint32_t s = 2u * n;
    g->PUPDR = (g->PUPDR & ~(3u << s)) | (pull << s);
    g->MODER = (g->MODER & ~(3u << s)) | (mode << s);
}
static inline void pin_wr(GPIO_TypeDef *g, uint8_t n, bool v) { g->BSRR = v ? (1u << n) : (1u << (n + 16u)); }
static inline bool pin_rd(GPIO_TypeDef *g, uint8_t n)         { return (g->IDR >> n) & 1u; }

/* ============================== UART TX ring ============================== */
static uint8_t           txr[12288];
static volatile uint16_t txHead, txTail, txLen;
static volatile bool     txBusy;
static bool              uartIrq;

static void tx_kick_locked(void)
{
    if (txBusy || txHead == txTail) return;
    uint16_t end = (txHead > txTail) ? txHead : (uint16_t)sizeof txr;
    txLen  = (uint16_t)(end - txTail);
    txBusy = true;
    if (HAL_UART_Transmit_IT(&huart2, (uint8_t *)&txr[txTail], txLen) != HAL_OK) txBusy = false;
}
static void tx_kick(void) { __disable_irq(); tx_kick_locked(); __enable_irq(); }

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h)
{
    if (h != &huart2) return;
    txTail = (uint16_t)((txTail + txLen) % sizeof txr);
    txBusy = false;
    tx_kick_locked();
}

static void tx_write(const char *s, size_t n)
{
    if (!uartIrq) { HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)n, 2000); return; }
    uint32_t t0 = HAL_GetTick();
    for (size_t i = 0; i < n; i++) {
        uint16_t nx = (uint16_t)((txHead + 1u) % sizeof txr);
        while (nx == txTail) { tx_kick(); if (HAL_GetTick() - t0 > 2000) return; }
        txr[txHead] = (uint8_t)s[i];
        txHead = nx;
    }
    tx_kick();
}

/* ============================== JSON ============================== */
static char   jbuf[10240];
static size_t jlen;
static void j_reset(void)         { jlen = 0; }
static void j_putc(char c)        { if (jlen < sizeof jbuf - 3) jbuf[jlen++] = c; }
static void j_puts(const char *s) { while (*s) j_putc(*s++); }
static void j_key(const char *k)  { if (k) { j_putc('"'); j_puts(k); j_putc('"'); j_putc(':'); } }
static void j_open(const char *k, char c) { j_key(k); j_putc(c); }
static void j_close(char c)       { if (jlen && jbuf[jlen - 1] == ',') jlen--; j_putc(c); j_putc(','); }
static void j_bool(const char *k, bool v) { j_key(k); j_puts(v ? "true" : "false"); j_putc(','); }
static void j_null(const char *k) { j_key(k); j_puts("null"); j_putc(','); }
static void j_int(const char *k, long v) { char b[16]; snprintf(b, sizeof b, "%ld", v); j_key(k); j_puts(b); j_putc(','); }
static void j_str(const char *k, const char *v)
{
    j_key(k); j_putc('"');
    for (; v && *v; v++) { if (*v == '"' || *v == '\\') j_putc('\\'); if ((unsigned char)*v >= 0x20) j_putc(*v); }
    j_putc('"'); j_putc(',');
}
static void j_chr(const char *k, char c) { char s[2] = { c, 0 }; j_str(k, s); }
static void j_num(const char *k, float x)       /* up to 3 decimals, no float printf needed */
{
    char b[24], f[4];
    int32_t v = (int32_t)(x * 1000.0f + (x >= 0 ? 0.5f : -0.5f));
    bool ng = v < 0;
    uint32_t a = ng ? (uint32_t)(-v) : (uint32_t)v, ip = a / 1000u, fp = a % 1000u;
    if (fp == 0) snprintf(b, sizeof b, "%s%lu", ng ? "-" : "", (unsigned long)ip);
    else {
        snprintf(f, sizeof f, "%03lu", (unsigned long)fp);
        for (int i = 2; i > 0 && f[i] == '0'; i--) f[i] = 0;
        snprintf(b, sizeof b, "%s%lu.%s", ng ? "-" : "", (unsigned long)ip, f);
    }
    j_key(k); j_puts(b); j_putc(',');
}
static void j_send(void)
{
    if (jlen && jbuf[jlen - 1] == ',') jlen--;
    jbuf[jlen++] = '\r'; jbuf[jlen++] = '\n';
    tx_write(jbuf, jlen);
}
static void send_err(const char *e) { j_reset(); j_putc('{'); j_str("type", "error"); j_str("error", e); j_close('}'); j_send(); }

/* ============================== OLED helpers ============================== */
static const char *F(float x, uint8_t dec)
{
    static char b[6][16];
    static uint8_t k;
    char *o = b[k++ % 6u];
    uint32_t mul = dec == 0 ? 1u : dec == 1 ? 10u : dec == 2 ? 100u : 1000u;
    int32_t  v = (int32_t)(x * (float)mul + (x >= 0 ? 0.5f : -0.5f));
    bool     ng = v < 0;
    uint32_t a = ng ? (uint32_t)(-v) : (uint32_t)v;
    if (dec == 0) snprintf(o, 16, "%s%lu", ng ? "-" : "", (unsigned long)a);
    else          snprintf(o, 16, "%s%lu.%0*lu", ng ? "-" : "", (unsigned long)(a / mul), (int)dec, (unsigned long)(a % mul));
    return o;
}
static void L(int16_t x, int16_t y, uint8_t size, const char *fmt, ...)
{
    char b[26];
    va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
    oled_text(x, y, b, size);
}

/* ============================== LEDs / buzzer ============================== */
static void leds(int8_t m)          /* 1 green, 0 red, -1 off */
{
    pin_wr(LEDP_PORT, LEDP_PIN, m == 1);
    pin_wr(LEDF_PORT, LEDF_PIN, m == 0);
}
static void led_pins_init(void)
{
    LEDP_PORT->OTYPER &= ~(1u << LEDP_PIN);
    LEDF_PORT->OTYPER &= ~(1u << LEDF_PIN);
    pin_cfg(LEDP_PORT, LEDP_PIN, M_OUT, PL_NONE);
    pin_cfg(LEDF_PORT, LEDF_PIN, M_OUT, PL_NONE);
}
/* 2.7 kHz PWM on PB10 (TIM2_CH3): an active buzzer just sees it as ON, a passive one plays a tone */
static void buzzer_init(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();
    uint32_t tclk = HAL_RCC_GetPCLK1Freq();
    if (RCC->CFGR & RCC_CFGR_PPRE1_2) tclk *= 2u;
    TIM2->CR1   = 0;
    TIM2->PSC   = tclk / 1000000u - 1u;
    TIM2->ARR   = 370u - 1u;
    TIM2->CCR3  = 185u;
    TIM2->CCMR2 = (TIM2->CCMR2 & ~0xFFu) | (6u << 4) | (1u << 3);
    TIM2->CCER |= 1u << 8;
    TIM2->EGR   = 1u;
    TIM2->CR1   = (1u << 7) | 1u;
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~(0xFu << 8)) | (1u << 8);
}
static void buzzer_on(bool on)
{
    if (on) pin_cfg(BUZ_PORT, BUZ_PIN, M_AF, PL_NONE);
    else  { pin_wr(BUZ_PORT, BUZ_PIN, false); pin_cfg(BUZ_PORT, BUZ_PIN, M_OUT, PL_NONE); }
}
static struct { uint8_t left; uint16_t on, off; uint32_t t; bool st; } bz;
static void buzz(uint8_t n, uint16_t on, uint16_t off) { bz.left = n; bz.on = on; bz.off = off; bz.st = false; bz.t = HAL_GetTick() - off; }
static void buzz_tick(void)
{
    uint32_t now = HAL_GetTick();
    if (bz.st) { if (now - bz.t >= bz.on) { buzzer_on(false); bz.st = false; bz.t = now; if (bz.left) bz.left--; } }
    else if (bz.left && now - bz.t >= bz.off) { buzzer_on(true); bz.st = true; bz.t = now; }
}

/* ============================== LOT / PAT ============================== */
static void wf_add(wf_t *w, float x) { w->n++; float d = x - w->mean; w->mean += d / w->n; w->m2 += d * (x - w->mean); }
static float wf_sd(const wf_t *w)    { return w->n > 1 ? sqrtf(w->m2 / (w->n - 1)) : 0.0f; }
static float lim_hi(const wf_t *w, float floor) { float s = 6 * wf_sd(w); return w->mean + (s > floor ? s : floor); }
static float lim_lo(const wf_t *w, float floor) { float s = 6 * wf_sd(w); return w->mean - (s > floor ? s : floor); }

static void lot_reset(void) { bool on = LOT.on; memset(&LOT, 0, sizeof LOT); LOT.on = on; }

static float out_voh_min(const icv_result_t *r)
{
    float m = -1;
    for (uint8_t p = 1; r->c && p <= r->c->pins; p++) if (r->pin[p].voh >= 0 && (m < 0 || r->pin[p].voh < m)) m = r->pin[p].voh;
    return m;
}
static float out_vol_max(const icv_result_t *r)
{
    float m = -1;
    for (uint8_t p = 1; r->c && p <= r->c->pins; p++) if (r->pin[p].vol > m) m = r->pin[p].vol;
    return m;
}

/* Part Average Testing (AEC-Q001 style): once PAT_MIN_N good parts of one type are in the lot,
 * a part outside mean +/- 6 sigma on IDDq, VOH or VOL is flagged even though it works. */
static void lot_apply(icv_result_t *r)
{
    patFlag = false;
    if (!LOT.on || r->bin == BIN_SETUP) return;
    if (r->c && LOT.c != r->c && r->bin <= BIN_MARGINAL) {            /* new part type: new lot */
        lot_reset(); LOT.c = r->c;
    }
    float idd = r->iddQ, voh = out_voh_min(r), vol = out_vol_max(r);
    if (r->bin <= BIN_MARGINAL && r->c == LOT.c) {
        if (LOT.idd.n >= PAT_MIN_N || LOT.voh.n >= PAT_MIN_N) {
            if (idd >= 0 && LOT.idd.n >= PAT_MIN_N && idd > lim_hi(&LOT.idd, 0.02f)) patFlag = true;
            if (voh >= 0 && LOT.voh.n >= PAT_MIN_N && voh < lim_lo(&LOT.voh, 0.05f)) patFlag = true;
            if (vol >= 0 && LOT.vol.n >= PAT_MIN_N && vol > lim_hi(&LOT.vol, 0.05f)) patFlag = true;
        }
        if (patFlag) {
            r->bin = BIN_MARGINAL; r->verdict = "MARGINAL"; r->reason = "PAT_OUTLIER";
        } else {
            if (idd >= 0) wf_add(&LOT.idd, idd);
            if (voh >= 0) wf_add(&LOT.voh, voh);
            if (vol >= 0) wf_add(&LOT.vol, vol);
        }
    }
    LOT.total++;
    LOT.bins[r->bin]++;
}

static void j_lot(void)
{
    j_open("lot", '{');
    j_bool("on", LOT.on);
    j_str("ic", LOT.c ? LOT.c->id : "");
    j_int("n", (long)LOT.total);
    j_open("bins", '['); for (uint8_t b = 0; b < 6; b++) j_int(NULL, (long)LOT.bins[b]); j_close(']');
    j_num("yield", LOT.total ? 100.0f * (LOT.bins[0] + LOT.bins[1]) / LOT.total : 0);
    j_open("pat", '{');
    j_int("n", (long)LOT.idd.n > (long)LOT.voh.n ? (long)LOT.idd.n : (long)LOT.voh.n);
    j_bool("active", LOT.idd.n >= PAT_MIN_N || LOT.voh.n >= PAT_MIN_N);
    if (LOT.idd.n) { j_num("iddq_mean", LOT.idd.mean); j_num("iddq_hi", lim_hi(&LOT.idd, 0.02f)); }
    if (LOT.voh.n) { j_num("voh_mean", LOT.voh.mean); j_num("voh_lo", lim_lo(&LOT.voh, 0.05f)); }
    if (LOT.vol.n) { j_num("vol_mean", LOT.vol.mean); j_num("vol_hi", lim_hi(&LOT.vol, 0.05f)); }
    j_close('}');
    j_close('}');
}

/* ============================== SCREENS ============================== */
static const char *scan_text(const icv_scan_t *s)
{
    switch (s->st) {
        case SCAN_OK:       return s->pkg == 16 ? "16-PIN" : "14-PIN";
        case SCAN_ROTATED:  return "TURN IT";
        case SCAN_CONTACT:  return "CONTACT";
        case SCAN_MISPLACED:return "PLACE?";
        default:            return "EMPTY";
    }
}

static void ui_idle(void)
{
    oled_clear();
    L(0, 0, 1, "IC VISION v5");
    L(84, 0, 1, "%s", selType ? selType->id : "AUTO");
    oled_hline(0, 9, 128);
    oled_text(0, 13, scan_text(&idleScan), 2);
    switch (idleScan.st) {
        case SCAN_OK:        L(0, 31, 1, AUTO_START && armed ? "Testing..." : "RUN: test"); break;
        case SCAN_ROTATED:   L(0, 31, 1, "Notch to lever end,"); L(0, 39, 1, "pin 1 at S1"); break;
        case SCAN_CONTACT:   L(0, 31, 1, "No contact: S%u%s", idleScan.missing[0], idleScan.nMissing > 1 ? " +" : ""); break;
        case SCAN_MISPLACED: L(0, 31, 1, "Seat chip at lever"); break;
        default:             L(0, 31, 1, "Insert chip at the"); L(0, 39, 1, "lever end, notch up"); break;
    }
    if (LOT.on) L(0, 47, 1, "LOT n=%lu Y=%s%%", (unsigned long)LOT.total, F(LOT.total ? 100.0f * (LOT.bins[0] + LOT.bins[1]) / LOT.total : 0, 0));
    else        L(0, 47, 1, "INA %s VDDA %sV", inaOk ? "ok" : "--", F(hw_vdda(), 2));
    L(0, 56, 1, "RUN:test SEL:type");
    flush();
}

static void ui_busy(uint8_t n, uint8_t of, const char *name)
{
    if (!oledOk) return;
    oled_clear();
    L(0, 0, 1, "TESTING %s", R.claimed ? R.claimed->id : selType ? selType->id : "AUTO");
    oled_hline(0, 9, 128);
    L(0, 14, 1, "Step %u/%u", n, of);
    char up[16]; size_t k = 0;
    for (; name[k] && k < sizeof up - 1; k++) up[k] = (char)toupper((unsigned char)(name[k] == '_' ? ' ' : name[k]));
    up[k] = 0;
    oled_text(0, 25, up, up[10] ? 1 : 2);
    oled_rect(0, 46, 128, 8, false);
    oled_rect(2, 48, (int16_t)(124 * n / of), 4, true);
    L(0, 56, 1, "chip powered - wait");
    flush();
}

static void ui_result(void)
{
    const icv_chip_t *c = R.c;
    oled_clear();
    switch (resPage) {
    case 0: {
        L(0, 0, 1, "RESULT"); L(98, 0, 1, "1/5");
        oled_hline(0, 9, 128);
        oled_text(0, 12, c ? c->id : R.nMatch ? R.match[0]->id : "----", 2);
        L(72, 12, 1, "%s", R.verdict);
        L(72, 21, 1, "BIN%u", R.bin);
        L(0, 30, 1, "Score %s/100", F(R.score, 0));
        if (R.bin == BIN_WRONG && R.nMatch)        L(0, 39, 1, "Acts like %s!", R.match[0]->id);
        else if (R.reason)                         L(0, 39, 1, "%s", R.reason);
        else if (R.badGate >= 0)                   L(0, 39, 1, "Gate %d bad (pin %u)", R.badGate + 1, R.badPin);
        else if (R.badPin)                         L(0, 39, 1, "Pin %u bad", R.badPin);
        else if (c)                                L(0, 39, 1, "%s", c->name);
        if (R.iddQ >= 0) L(0, 48, 1, "VCC %sV IDDq %smA", F(R.vcc, 2), F(R.iddQ, 3));
        else             L(0, 48, 1, "VCC %sV IDD n/a", F(R.vcc, 2));
        L(0, 56, 1, "SEL:page RUN:retest");
        break;
    }
    case 1:
        L(0, 0, 1, "FUNCTION"); L(98, 0, 1, "2/5");
        oled_hline(0, 9, 128);
        if (!R.tested) { L(0, 14, 1, "not run"); break; }
        { uint8_t vok = 0; for (uint8_t i = 0; i < R.nvec; i++) vok += R.vec[i].ok;
          L(0, 12, 1, "Vectors %u/%u ok", vok, R.nvec); }
        L(0, 21, 1, "Reads   %u/%u", R.correct, R.reads);
        if (R.zTot) L(0, 30, 1, "3-state %u/%u float", R.zOk, R.zTot);
        if (c && c->ngates) {
            char ok[8] = {0}, bad[8] = {0}; uint8_t a = 0, b = 0;
            for (uint8_t g = 0; g < c->ngates; g++) { if (R.gateOk & (1u << g)) ok[a++] = (char)('1' + g); else bad[b++] = (char)('1' + g); }
            L(0, 39, 1, "%s ok:%s", icv_fn_name(c->fn), a ? ok : "-");
            L(0, 48, 1, "bad gates: %s", b ? bad : "-");
        } else {
            char fp[22] = {0}; size_t n = 0;
            for (uint8_t p = 1; c && p <= c->pins && n < 18; p++) if (R.pin[p].bad) n += (size_t)snprintf(fp + n, sizeof fp - n, "%u ", p);
            L(0, 39, 1, "Bad pins: %s", n ? fp : "-");
        }
        break;
    case 2: {
        L(0, 0, 1, "OUTPUT V H/L"); L(98, 0, 1, "3/5");
        oled_hline(0, 9, 128);
        uint8_t k = 0;
        for (uint8_t p = 1; c && p <= c->pins && k < 12; p++) {
            if (R.pin[p].role != 'O' && R.pin[p].role != 'T') continue;
            int16_t x = (int16_t)((k / 6) * 64), y = (int16_t)(11 + (k % 6) * 9);
            if (R.pin[p].voh < 0 && R.pin[p].vol < 0) L(x, y, 1, "%2u dig", p);
            else L(x, y, 1, "%2u %s/%s", p, R.pin[p].voh < 0 ? "-" : F(R.pin[p].voh, 1), R.pin[p].vol < 0 ? "-" : F(R.pin[p].vol, 1));
            k++;
        }
        if (!k) L(0, 14, 1, "not run");
        break;
    }
    case 3:
        L(0, 0, 1, "PINS / SUPPLY"); L(98, 0, 1, "4/5");
        oled_hline(0, 9, 128);
        L(0, 11, 1, "Out drive %u/%u", R.driveOk, R.driveTot);
        L(0, 20, 1, "In follow %u/%u", R.inOk, R.inTot);
        L(0, 29, 1, "Strong lvl %u/%u", R.strong, R.adcReads);
        if (R.iddQ >= 0) {
            L(0, 38, 1, "IDDq lo %s hi %s", F(R.iddLo, 3), F(R.iddHi, 3));
            L(0, 47, 1, "IDD max %smA", F(R.iddMax, 3));
        } else L(0, 38, 1, "IDD n/a (no INA219)");
        L(0, 56, 1, "Contact %s pkg %u", R.scan.st == SCAN_OK ? "ok" : "BAD", R.scan.pkg);
        break;
    default:
        L(0, 0, 1, "LOT %s", LOT.on ? "ON" : "OFF"); L(98, 0, 1, "5/5");
        oled_hline(0, 9, 128);
        L(0, 11, 1, "%s n=%lu yield %s%%", LOT.c ? LOT.c->id : "-", (unsigned long)LOT.total,
          F(LOT.total ? 100.0f * (LOT.bins[0] + LOT.bins[1]) / LOT.total : 0, 0));
        L(0, 20, 1, "B0 %lu B1 %lu B2 %lu", (unsigned long)LOT.bins[0], (unsigned long)LOT.bins[1], (unsigned long)LOT.bins[2]);
        L(0, 29, 1, "B3 %lu B4 %lu B5 %lu", (unsigned long)LOT.bins[3], (unsigned long)LOT.bins[4], (unsigned long)LOT.bins[5]);
        if (LOT.idd.n >= PAT_MIN_N) L(0, 38, 1, "PAT IDDq<%smA", F(lim_hi(&LOT.idd, 0.02f), 3));
        else                        L(0, 38, 1, "PAT after %u good", PAT_MIN_N);
        if (LOT.voh.n >= PAT_MIN_N) L(0, 47, 1, "VOH>%s VOL<%s", F(lim_lo(&LOT.voh, 0.05f), 2), F(lim_hi(&LOT.vol, 0.05f), 2));
        L(0, 56, 1, "MAN:on/off hold:rst");
        break;
    }
    flush();
}

static void ui_alert(void)
{
    oled_clear();
    L(0, 0, 1, "!!!   ALERT   !!!");
    oled_hline(0, 9, 128);
    oled_text(0, 14, "OVERCURR", 2);
    L(0, 34, 1, "IDD %smA: power cut", F(R.iddMax, 1));
    L(0, 43, 1, "Chip shorted inside");
    L(0, 52, 1, "Remove it. SEL=back");
    flush();
}

static void ui_render(void)
{
    if (!oledOk) return;
    switch (ui) {
        case UI_IDLE:   ui_idle();   break;
        case UI_RESULT: ui_result(); break;
        case UI_ALERT:  ui_alert();  break;
        default: break;
    }
}

/* ============================== JSON messages ============================== */
static const char *role_name(char r)
{
    return r == 'I' ? "in" : r == 'O' ? "out" : r == 'T' ? "out3" : r == 'V' ? "vcc" : r == 'G' ? "gnd" : "nc";
}

static void j_scan(const icv_scan_t *s)
{
    char a[16], b[16];
    for (uint8_t k = 1; k <= 15; k++) { a[k - 1] = s->a[k] ? s->a[k] : '?'; b[k - 1] = s->b[k] ? s->b[k] : '?'; }
    a[15] = b[15] = 0;
    j_open("scan", '{');
    static const char *const st[] = { "empty", "ok", "rotated", "contact", "misplaced" };
    j_str("state", st[s->st]);
    j_int("pkg", s->pkg);
    j_str("a", a); j_str("b", b);
    j_open("va", '['); for (uint8_t k = 1; k <= 15; k++) j_num(NULL, s->va[k]); j_close(']');
    j_open("missing", '['); for (uint8_t k = 0; k < s->nMissing && k < 4; k++) j_int(NULL, s->missing[k]); j_close(']');
    j_int("short_sock", s->shortSock);
    j_close('}');
}

static const char *check_state(void)
{
    switch (R.bin) {
        case BIN_PASS: case BIN_MARGINAL: return "good";
        case BIN_FUNC: case BIN_PARAM:    return "bad";
        case BIN_WRONG:                   return strcmp(R.verdict, "UNKNOWN") ? "bad" : "unknown";
        default:                          return R.scan.st == SCAN_EMPTY ? "empty" : "error";
    }
}

static void send_result(void)
{
    const icv_chip_t *c = R.c;
    j_reset(); j_putc('{');
    j_str("type", "result"); j_str("fw", FW_VERSION);
    if (c) { j_str("ic", c->id); j_str("name", c->name); j_int("pins", c->pins); }
    else   { j_null("ic"); }
    if (R.claimed) j_str("claimed", R.claimed->id); else j_null("claimed");
    j_bool("ina", inaOk);
    j_num("shunt_ohm", SHUNT_OHMS);
    j_scan(&R.scan);
    j_num("vcc", R.vcc); j_num("vdda", hw_vdda());
    j_open("idd", '{');
    j_num("offset", R.iddOff); j_num("q_lo", R.iddLo); j_num("q_hi", R.iddHi); j_num("q", R.iddQ); j_num("max", R.iddMax);
    j_num("warn", ICV_LIM.iddqWarn); j_num("fail", ICV_LIM.iddqFail);
    j_close('}');
    j_open("identify", '{');
    j_open("matches", '['); for (uint8_t i = 0; i < R.nMatch; i++) j_str(NULL, R.match[i]->id); j_close(']');
    if (R.best) j_str("best", R.best->id); else j_null("best");
    j_num("best_match", 100 * R.bestScore);
    j_close('}');

    if (R.tested && c && c->ngates) {                  /* v4-compatible truth-table block */
        uint8_t nv = (uint8_t)(1u << c->g[0].nin);
        j_open("gates", '[');
        for (uint8_t g = 0; g < c->ngates; g++) {
            j_open(NULL, '{');
            j_int("g", g + 1);
            j_open("in", '['); for (uint8_t k = 0; k < c->g[g].nin; k++) j_int(NULL, c->g[g].in[k]); j_close(']');
            j_int("out", c->g[g].out);
            j_open("vec", '[');
            for (uint8_t x = 0; x < nv; x++) {
                const icv_vec_t *e = &R.vec[g * nv + x];
                j_open(NULL, '{');
                j_int("x", x); j_int("exp", e->exp == 'H'); j_num("v", e->v); j_chr("m", e->m); j_bool("ok", e->m == e->exp);
                j_close('}');
            }
            j_close(']');
            j_bool("pass", (R.gateOk >> g) & 1u);
            j_close('}');
        }
        j_close(']');
    } else if (R.tested && c) {
        char v[ICV_MAX_PINS + 1];
        j_open("vectors", '[');
        for (uint8_t i = 0; i < R.nvec; i++) {
            const icv_vec_t *e = &R.vec[i];
            icv_vec_get(c, i, v);
            j_open(NULL, '{');
            j_int("i", i); j_str("pattern", v); j_bool("ok", e->ok);
            if (!e->ok) { j_int("fail_pin", e->failPin); j_chr("exp", e->exp); j_chr("m", e->m); j_num("v", e->v); }
            j_close('}');
        }
        j_close(']');
    }
    if (c) {
        j_open("pins", '[');
        for (uint8_t p = 1; p <= c->pins; p++) {
            const icv_pin_t *q = &R.pin[p];
            j_open(NULL, '{');
            j_int("p", p); j_int("s", q->sock); j_str("role", role_name(q->role));
            if (q->role == 'I') { if (q->inPU >= 0) { j_bool("pu", q->inPU); j_bool("pd", q->inPD); } }
            if (q->role == 'O' || q->role == 'T') {
                if (q->voh >= 0) j_num("voh", q->voh);
                if (q->vol >= 0) j_num("vol", q->vol);
                j_int("reads", q->reads); j_int("bad", q->bad);
                j_int("drive_ok", q->driveOk); j_int("drive_tot", q->driveTot);
                if (q->zTot) { j_int("z_ok", q->zOk); j_int("z_tot", q->zTot); }
            }
            j_close('}');
        }
        j_close(']');
    }
    j_open("stats", '{');
    j_int("reads", R.reads); j_int("correct", R.correct); j_int("strong", R.strong); j_int("adc_reads", R.adcReads);
    j_int("drive_ok", R.driveOk); j_int("drive_tot", R.driveTot); j_int("in_ok", R.inOk); j_int("in_tot", R.inTot);
    j_int("z_ok", R.zOk); j_int("z_tot", R.zTot);
    j_close('}');
    j_open("score", '{');
    j_num("functional", 100 * R.fFunc); j_num("levels", 100 * R.fLevel); j_num("drive", 100 * R.fDrive);
    j_num("inputs", 100 * R.fInput); j_num("supply", R.fSupply < 0 ? -1 : 100 * R.fSupply);
    j_num("electrical", R.score); j_num("weight", 0.8f);
    j_close('}');
    j_int("bin", R.bin); j_str("bin_name", icv_bin_name(R.bin)); j_str("verdict", R.verdict);
    if (R.reason) j_str("reason", R.reason);
    if (R.badGate >= 0) j_int("bad_gate", R.badGate + 1);
    if (R.badPin) j_int("bad_pin", R.badPin);
    if (R.bin == BIN_WRONG || (R.bin >= BIN_FUNC && R.nMatch && R.c != R.match[0])) {
        j_open("looks_like", '['); for (uint8_t i = 0; i < R.nMatch; i++) j_str(NULL, R.match[i]->id); j_close(']');
    }
    j_bool("pat_outlier", patFlag);
    j_lot();
    j_int("ms", (long)R.ms);
    j_close('}');
    j_send();

    /* one-line summary the dashboard waits for */
    j_reset(); j_putc('{');
    j_str("type", "check"); j_str("state", check_state());
    if (c) { j_str("ic", c->id); j_str("name", c->name); j_int("pins", c->pins); }
    j_num("score", R.score); j_int("bin", R.bin); j_str("verdict", R.verdict);
    if (R.badGate >= 0) j_int("bad_gate", R.badGate + 1);
    if (R.reason) j_str("reason", R.reason);
    if (R.bin == BIN_WRONG && R.nMatch) j_str("looks_like", R.match[0]->id);
    j_num("vcc", R.vcc); j_num("idd_ma", R.iddQ);
    j_close('}');
    j_send();
}

static void send_scan(void)
{
    j_reset(); j_putc('{'); j_str("type", "socket"); j_scan(&idleScan); j_close('}'); j_send();
}

/* ============================== TEST ============================== */
static void progress(uint8_t n, uint8_t of, const char *name)
{
    ui_busy(n, of, name);
    j_reset(); j_putc('{');
    j_str("type", "step"); j_int("n", n); j_int("of", of); j_str("name", name);
    j_close('}'); j_send();
}

static void run_test(const icv_chip_t *claimed)
{
    ui = UI_BUSY;
    leds(-1);
    icv_run(claimed, &R, progress);
    lot_apply(&R);
    haveResult = true;
    send_result();
    armed = false;                                 /* no auto re-test until the socket is emptied */

    if (R.aborted && R.reason && !strcmp(R.reason, "OVERCURRENT")) {
        alertMsg = R.reason; ui = UI_ALERT; leds(0); buzz(5, 60, 60);
        j_reset(); j_putc('{'); j_str("type", "alert"); j_str("reason", R.reason); j_num("idd_ma", R.iddMax); j_close('}'); j_send();
        ui_render();
        return;
    }
    switch (R.bin) {
        case BIN_PASS:     leds(1);  buzz(1, 150, 60); break;
        case BIN_MARGINAL: leds(1);  buzz(2, 80, 80);  break;
        case BIN_SETUP:    leds(R.scan.st == SCAN_EMPTY ? -1 : 0); buzz(2, 40, 120); break;
        default:           leds(0);  buzz(3, 80, 80);  break;
    }
    ui = UI_RESULT; resPage = 0;
    ui_render();
}

/* ============================== SELF TEST ============================== */
static void selftest(void)
{
    hw_vdda_measure();
    icv_safe();
    icv_scan(&idleScan);
    float idd0 = inaOk ? ina219_current_mA() : -1;
    bool selOk = pin_rd(BTN_SEL_PORT, BTN_SEL_PIN), runOk = pin_rd(BTN_RUN_PORT, BTN_RUN_PIN), manOk = pin_rd(BTN_MAN_PORT, BTN_MAN_PIN);
    j_reset(); j_putc('{');
    j_str("type", "selftest"); j_str("fw", FW_VERSION); j_str("reset", resetCause);
    j_bool("oled", oledOk); j_bool("ina", inaOk); j_num("vdda", hw_vdda());
    j_num("idd_relay_off_ma", idd0); j_num("ina_lsb_ma", inaOk ? ina219_lsb_mA() : -1);
    j_bool("btn_sel_ok", selOk); j_bool("btn_run_ok", runOk); j_bool("btn_man_ok", manOk);
    j_scan(&idleScan);
    j_bool("ok", oledOk && selOk && runOk && manOk);
    j_close('}'); j_send();
}

/* ============================== HOST RX ============================== */
static volatile uint8_t rxRing[256];
static volatile uint8_t rxHead, rxTail;
static uint8_t          rxByte;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    if (h != &huart2) return;
    uint8_t n = (uint8_t)(rxHead + 1);
    if (n != rxTail) { rxRing[rxHead] = rxByte; rxHead = n; }
    HAL_UART_Receive_IT(&huart2, &rxByte, 1);
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    if (h != &huart2) return;
    __HAL_UART_CLEAR_OREFLAG(h);
    if (h->gState == HAL_UART_STATE_READY) txBusy = false;
    HAL_UART_Receive_IT(&huart2, &rxByte, 1);
}

static bool json_str(const char *line, const char *key, char *out, size_t n)
{
    char k[24]; snprintf(k, sizeof k, "\"%s\"", key);
    const char *p = strstr(line, k);
    if (!p) return false;
    p += strlen(k);
    while (isspace((unsigned char)*p)) p++;
    if (*p++ != ':') return false;
    while (isspace((unsigned char)*p)) p++;
    if (*p != '"') return false;
    size_t i = 0;
    for (p++; *p && *p != '"'; p++) if (i < n - 1) out[i++] = *p;
    out[i] = 0;
    return true;
}
static int json_bool(const char *line, const char *key)
{
    char k[24]; snprintf(k, sizeof k, "\"%s\"", key);
    const char *p = strstr(line, k);
    if (!p) return -1;
    p = strchr(p + strlen(k), ':');
    if (!p) return -1;
    while (isspace((unsigned char)*++p)) { }
    return !strncmp(p, "true", 4) ? 1 : !strncmp(p, "false", 5) ? 0 : -1;
}

static void handle_line(char *line)
{
    while (isspace((unsigned char)*line)) line++;
    size_t n = strlen(line);
    while (n && isspace((unsigned char)line[n - 1])) line[--n] = 0;
    if (n < 2 || line[0] != '{' || line[n - 1] != '}') { send_err("bad_json"); return; }
    char cmd[16] = "", ic[32] = "";
    json_str(line, "cmd", cmd, sizeof cmd);
    bool hasIc = json_str(line, "ic", ic, sizeof ic);
    const icv_chip_t *c = hasIc ? icv_find(ic) : NULL;
    bool autoIc = hasIc && (strstr(ic, "auto") || strstr(ic, "AUTO"));

    if (!strcmp(cmd, "ping")) {
        j_reset(); j_putc('{'); j_str("type", "pong"); j_str("fw", FW_VERSION); j_bool("ina", inaOk); j_bool("oled", oledOk);
        j_num("shunt_ohm", SHUNT_OHMS); j_close('}'); j_send();
    } else if (!strcmp(cmd, "list")) {
        j_reset(); j_putc('{'); j_str("type", "list"); j_open("ics", '[');
        for (uint8_t i = 0; i < ICV_DB_N; i++) {
            j_open(NULL, '{'); j_str("id", ICV_DB[i].id); j_str("name", ICV_DB[i].name); j_int("pins", ICV_DB[i].pins);
            j_int("vectors", icv_vec_count(&ICV_DB[i])); j_close('}');
        }
        j_close(']'); j_close('}'); j_send();
    } else if (!strcmp(cmd, "select")) {
        if (autoIc) selType = NULL;
        else if (!c) { send_err("unknown_ic"); return; }
        else selType = c;
        ui = UI_IDLE; ui_render();
        j_reset(); j_putc('{'); j_str("type", "selected"); j_str("ic", selType ? selType->id : "auto"); j_close('}'); j_send();
    } else if (!strcmp(cmd, "test") || !strcmp(cmd, "identify")) {
        if (hasIc && !autoIc && !c) { send_err("unknown_ic"); return; }
        run_test(!strcmp(cmd, "identify") || autoIc ? NULL : (c ? c : selType));
    } else if (!strcmp(cmd, "scan")) {
        icv_safe(); icv_scan(&idleScan); send_scan();
    } else if (!strcmp(cmd, "live")) {
        j_reset(); j_putc('{'); j_str("type", "live");
        j_num("vdda", hw_vdda()); j_num("vcc", inaOk ? ina219_bus_V() : -1); j_num("idd_ma", inaOk ? ina219_current_mA() : -1);
        j_int("i2c_recoveries", (long)i2cRecoveries); j_int("i2c_hz", (long)i2cHz);
        j_close('}'); j_send();
    } else if (!strcmp(cmd, "lot")) {
        int on = json_bool(line, "on");
        if (on >= 0) LOT.on = on;
        j_reset(); j_putc('{'); j_str("type", "lot"); j_lot(); j_close('}'); j_send();
    } else if (!strcmp(cmd, "lot_reset")) {
        lot_reset();
        j_reset(); j_putc('{'); j_str("type", "lot"); j_lot(); j_close('}'); j_send();
    } else if (!strcmp(cmd, "selftest")) {
        selftest();
    } else {
        send_err("unknown_cmd");
    }
}

static void poll_host(void)
{
    static char    buf[192];
    static uint8_t len;
    if (uartIrq) {
        if (huart2.RxState == HAL_UART_STATE_READY) HAL_UART_Receive_IT(&huart2, &rxByte, 1);
        if (huart2.gState == HAL_UART_STATE_READY && txBusy) { txBusy = false; tx_kick(); }
    } else if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
        uint8_t n = (uint8_t)(rxHead + 1), c = (uint8_t)(huart2.Instance->DR & 0xFF);
        if (n != rxTail) { rxRing[rxHead] = c; rxHead = n; }
    }
    while (rxTail != rxHead) {
        char c = (char)rxRing[rxTail];
        rxTail = (uint8_t)(rxTail + 1);
        if (c == '\n' || c == '\r') { if (len) { buf[len] = 0; handle_line(buf); len = 0; } }
        else if (len < sizeof buf - 1) buf[len++] = c;
    }
}

/* ============================== BUTTONS ============================== */
typedef struct { GPIO_TypeDef *port; uint8_t pin; bool prev; uint32_t t; bool longFired; } Btn;
static Btn bSel = { BTN_SEL_PORT, BTN_SEL_PIN, false, 0, false };
static Btn bRun = { BTN_RUN_PORT, BTN_RUN_PIN, false, 0, false };
static Btn bMan = { BTN_MAN_PORT, BTN_MAN_PIN, false, 0, false };
enum { EV_NONE, EV_SHORT, EV_LONG };

static uint8_t btn_poll(Btn *b)
{
    bool pressed = !pin_rd(b->port, b->pin);
    uint32_t now = HAL_GetTick();
    uint8_t ev = EV_NONE;
    if (pressed && !b->prev)                                               { b->t = now; b->longFired = false; }
    else if (pressed && b->prev && !b->longFired && now - b->t >= LONG_MS) { b->longFired = true; ev = EV_LONG; }
    else if (!pressed && b->prev && !b->longFired && now - b->t >= DEBOUNCE_MS) ev = EV_SHORT;
    b->prev = pressed;
    return ev;
}

static void handle_buttons(void)
{
    uint8_t s = btn_poll(&bSel), r = btn_poll(&bRun), m = btn_poll(&bMan);
    if (!s && !r && !m) return;
    if (ui == UI_ALERT) {
        if (s) { ui = UI_IDLE; leds(-1); ui_render(); }
        return;
    }
    if (m == EV_SHORT) { LOT.on = !LOT.on; buzz(LOT.on ? 2 : 1, 40, 60); ui_render(); }
    if (m == EV_LONG)  { lot_reset(); buzz(3, 40, 60); ui_render(); }
    if (r)             { run_test(selType); return; }
    if (ui == UI_RESULT) {
        if (s == EV_SHORT) { resPage = (uint8_t)((resPage + 1) % 5); ui_render(); }
        if (s == EV_LONG)  { ui = UI_IDLE; leds(-1); ui_render(); }
    } else if (ui == UI_IDLE && s == EV_SHORT) {                    /* AUTO -> 7400 -> ... -> 74595 -> AUTO */
        if (!selType)                            selType = &ICV_DB[0];
        else if (selType == &ICV_DB[ICV_DB_N - 1]) selType = NULL;
        else                                     selType++;
        ui_render();
    }
}

/* ============================== I2C1 on PB8/PB9 ============================== */
static void i2c_setup(void)
{
    HAL_I2C_DeInit(&hi2c1);
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIOB->OTYPER |= (1u << 8) | (1u << 9);
    pin_wr(GPIOB, 8, true); pin_wr(GPIOB, 9, true);
    pin_cfg(GPIOB, 8, M_OUT, PL_UP); pin_cfg(GPIOB, 9, M_OUT, PL_UP);
    for (uint8_t i = 0; i < 9; i++) { pin_wr(GPIOB, 8, false); hw_delay_us(5); pin_wr(GPIOB, 8, true); hw_delay_us(5); }
    pin_wr(GPIOB, 9, false); hw_delay_us(5); pin_wr(GPIOB, 9, true); hw_delay_us(5);
    hi2c1.Init.ClockSpeed = i2cHz;
    hi2c1.Init.DutyCycle  = I2C_DUTYCYCLE_2;
    HAL_I2C_Init(&hi2c1);
    pin_cfg(GPIOB, 6, M_IN, PL_NONE);                     /* release PB6/PB7 (default I2C1 pins) */
    pin_cfg(GPIOB, 7, M_IN, PL_NONE);
    GPIOB->AFR[1]   = (GPIOB->AFR[1] & ~0xFFu) | 0x44u;   /* PB8, PB9 -> AF4 */
    GPIOB->OSPEEDR |= (3u << 16) | (3u << 18);
    pin_cfg(GPIOB, 8, M_AF, PL_UP);
    pin_cfg(GPIOB, 9, M_AF, PL_UP);
    hi2c1.Instance->CR1 |= I2C_CR1_SWRST;
    hi2c1.Instance->CR1 &= ~I2C_CR1_SWRST;
    HAL_I2C_Init(&hi2c1);
    led_pins_init();                                      /* PB6 = red LED again */
}

static bool ina_start(void)
{
    return ina219_begin_shunt(&hi2c1, INA_ADDR, SHUNT_OHMS, SHUNT_MAX_MA);
}

static void i2c_recover(void)
{
    i2cRecoveries++;
    uint32_t now = HAL_GetTick();
    i2cRecBurst = (now - i2cRecT < 5000) ? i2cRecBurst + 1 : 1;
    i2cRecT = now;
    if (i2cRecBurst >= 3 && i2cHz > I2C_HZ_SAFE) i2cHz = I2C_HZ_SAFE;
    i2c_setup();
    if (oledOk) oled_reinit();
    if (inaOk) ina_start();
}

static void devices_try(void)
{
    if (!oledOk) {
        oledOk = oled_begin(&hi2c1, OLED_ADDR, OLED_SH1106);
        if (!oledOk) oledOk = oled_begin(&hi2c1, OLED_ADDR_ALT, OLED_SH1106);
    }
    if (!inaOk) { inaOk = ina_start(); hw_set_ina(inaOk); }
}

static void flush(void)
{
    if (oled_flush()) return;
    i2c_recover();
    oled_flush();
}

static void reset_cause_read(void)
{
    uint32_t c = RCC->CSR;
    resetCause = (c & RCC_CSR_IWDGRSTF) ? "IWDG" : (c & RCC_CSR_WWDGRSTF) ? "WWDG" : (c & RCC_CSR_LPWRRSTF) ? "LPWR" :
                 (c & RCC_CSR_SFTRSTF)  ? "SOFT" : (c & RCC_CSR_PORRSTF)  ? "POWER" : (c & RCC_CSR_BORRSTF)  ? "BROWNOUT" :
                 (c & RCC_CSR_PINRSTF)  ? "RESET-BTN" : "?";
    RCC->CSR |= RCC_CSR_RMVF;
}

/* ============================== ENTRY ============================== */
void icv_init(void)
{
    hw_init();                                            /* relays OFF, FETs OFF, socket hi-Z, ADC */
    reset_cause_read();
    i2c_setup();
    pin_cfg(BTN_SEL_PORT, BTN_SEL_PIN, M_IN, PL_UP);
    pin_cfg(BTN_RUN_PORT, BTN_RUN_PIN, M_IN, PL_UP);
    pin_cfg(BTN_MAN_PORT, BTN_MAN_PIN, M_IN, PL_UP);      /* PB4: overrides NJTRST */
    leds(-1); led_pins_init();
    pin_wr(HB_PORT, HB_PIN, false); pin_cfg(HB_PORT, HB_PIN, M_OUT, PL_NONE);   /* PB3: overrides JTDO */
    buzzer_init(); buzzer_on(false);

    if (SHUNT_OHMS < 1.0f) { ICV_LIM.iddqWarn = 2.0f; ICV_LIM.iddqFail = 8.0f; }   /* 0.1 ohm: ~0.1 mA steps */

    uartIrq = NVIC_GetEnableIRQ(USART2_IRQn) != 0;
    if (uartIrq) HAL_UART_Receive_IT(&huart2, &rxByte, 1);

    HAL_Delay(150);
    for (uint8_t a = 0; a < 5 && !(oledOk && inaOk); a++) { if (a) { i2c_setup(); HAL_Delay(50); } devices_try(); }
    hw_set_ina(inaOk);

    pin_wr(LEDP_PORT, LEDP_PIN, true); pin_wr(LEDF_PORT, LEDF_PIN, true); buzzer_on(true);   /* lamp test */
    if (oledOk) { oled_clear(); oled_text(4, 16, "IC VISION", 2); L(28, 40, 1, "v5  14/16-pin"); flush(); }
    HAL_Delay(400);
    buzzer_on(false); leds(-1);

    j_reset(); j_putc('{');
    j_str("type", "hello"); j_str("fw", FW_VERSION); j_str("reset", resetCause); j_bool("ina", inaOk); j_bool("oled", oledOk);
    j_bool("uart_irq", uartIrq); j_num("shunt_ohm", SHUNT_OHMS); j_int("ics", ICV_DB_N);
    j_close('}'); j_send();

    selftest();
    ui = UI_IDLE;
    armed = idleScan.st == SCAN_EMPTY;                    /* chip already in at boot: wait for RUN */
    ui_render();
}

void icv_loop(void)
{
    static uint32_t hbT, scanT, retryT;
    poll_host();
    buzz_tick();
    handle_buttons();
    uint32_t now = HAL_GetTick();

    if (now - hbT >= 500) {
        hbT = now;
        HB_PORT->ODR ^= 1u << HB_PIN;
        if (hi2c1.Instance->SR2 & I2C_SR2_BUSY) { hw_delay_us(2000); if (hi2c1.Instance->SR2 & I2C_SR2_BUSY) i2c_recover(); }
    }
    if ((!oledOk || !inaOk) && now - retryT >= 1000) {
        retryT = now;
        bool had = oledOk;
        devices_try();
        if (oledOk && !had) { oled_invalidate(); ui_render(); }
    }

    /* idle contact scan: chip unpowered, only weak pull-ups toggle */
    if ((ui == UI_IDLE || ui == UI_RESULT) && now - scanT >= SCAN_MS) {
        scanT = now;
        icv_scan_t s;
        icv_scan(&s);
        bool changed = s.st != idleScan.st || s.pkg != idleScan.pkg || s.missing[0] != idleScan.missing[0];
        idleScan = s;
        if (s.st == SCAN_EMPTY) { armed = true; okStreak = 0; }
        if (changed) {
            send_scan();
            if (s.st == SCAN_EMPTY && ui == UI_RESULT) { ui = UI_IDLE; leds(-1); }
            else if (ui == UI_IDLE) leds(s.st == SCAN_ROTATED || s.st == SCAN_CONTACT || s.st == SCAN_MISPLACED ? 0 : -1);
            if (ui == UI_IDLE) ui_render();
        }
        okStreak = s.st == SCAN_OK ? (uint8_t)(okStreak + 1) : 0;
        if (AUTO_START && armed && okStreak >= 2) { okStreak = 0; run_test(selType); }   /* seated for 2 scans */
    }
}
