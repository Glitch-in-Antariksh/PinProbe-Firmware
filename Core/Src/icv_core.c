/*
 * IC VISION v5 - logic IC test engine. Portable C99: all hardware access goes through icv_hw.h.
 * See icv_core.h for what is measured.
 */
#include "icv_core.h"
#include "icv_hw.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

icv_limits_t ICV_LIM = {
    .vccMin = 3.00f, .vccMax = 3.60f,
    .iddAbort = 20.0f,
    .iddqWarn = 0.10f, .iddqFail = 0.50f,      /* 10 ohm shunt; the app raises these for 0.1 ohm */
    .strongMargin = 0.15f,
};

#define SETTLE_US   100u        /* after inputs change (74HC tpd ~ 20 ns, 1 kohm + pin C ~ 50 ns) */
#define PULL_US     150u        /* 40 kohm pull into the 1 kohm + pin capacitance */
#define CLK_US       20u        /* clock pulse width */
#define SCAN_MS       2u
#define VALID_HI   0.70f        /* x VCC */
#define VALID_LO   0.30f
#define SHORT_V    0.25f        /* contact scan: lead tied to VCC reads below this */

static const float W_FUNC = 50, W_LEVEL = 15, W_DRIVE = 10, W_INPUT = 10, W_SUPPLY = 15;

/* ============================== DATABASE ============================== */
#define QUAD_A  {{{1, 2}, 2, 3}, {{4, 5}, 2, 6}, {{9, 10}, 2, 8}, {{12, 13}, 2, 11}}
#define QUAD_02 {{{2, 3}, 2, 1}, {{5, 6}, 2, 4}, {{8, 9}, 2, 10}, {{11, 12}, 2, 13}}
#define HEX     {{{1}, 1, 2}, {{3}, 1, 4}, {{5}, 1, 6}, {{9}, 1, 8}, {{11}, 1, 10}, {{13}, 1, 12}}
#define TRI3    {{{1, 2, 13}, 3, 12}, {{3, 4, 5}, 3, 6}, {{9, 10, 11}, 3, 8}}
#define DUAL4   {{{1, 2, 4, 5}, 4, 6}, {{9, 10, 12, 13}, 4, 8}}
#define NOGATE  {{{0}, 0, 0}}

/* 74HC125: 1 1OE# 2 1A 3 1Y 4 2OE# 5 2A 6 2Y 7 GND 8 3Y 9 3A 10 3OE# 11 4Y 12 4A 13 4OE# 14 VCC */
static const char *const V125[] = {
    "00L00LGL00L00V",            /* enabled, A = 0 */
    "01H01HGH10H10V",            /* enabled, A = 1 */
    "01H00LGH10L00V",            /* alternate */
    "00L01HGL00H10V",
    "10Z10ZGZ01Z01V",            /* disabled: outputs must float */
    "11Z11ZGZ11Z11V",
    "01H11ZGL00Z11V",            /* mixed enable */
    "10Z00LGZ11H10V",
};
/* 74HC126: same pinout, OE active HIGH */
static const char *const V126[] = {
    "10L10LGL01L01V",
    "11H11HGH11H11V",
    "11H10LGH11L01V",
    "10L11HGL01H11V",
    "00Z00ZGZ00Z00V",
    "01Z01ZGZ10Z10V",
    "11H01ZGL01Z10V",
    "00Z10LGZ10H11V",
};
/* 74HC138: 1 A0 2 A1 3 A2 4 E1# 5 E2# 6 E3 7 Y7 8 GND 9 Y6 10 Y5 11 Y4 12 Y3 13 Y2 14 Y1 15 Y0 16 VCC */
static const char *const V138[] = {
    "000001HGHHHHHHLV", "100001HGHHHHHLHV", "010001HGHHHHLHHV", "110001HGHHHLHHHV",
    "001001HGHHLHHHHV", "101001HGHLHHHHHV", "011001HGLHHHHHHV", "111001LGHHHHHHHV",
    "000000HGHHHHHHHV",          /* E3 = 0 */
    "000101HGHHHHHHHV",          /* E1# = 1 */
    "000011HGHHHHHHHV",          /* E2# = 1 */
    "111100HGHHHHHHHV",
};
/* 74HC157: 1 S 2 1I0 3 1I1 4 1Y 5 2I0 6 2I1 7 2Y 8 GND 9 3Y 10 3I1 11 3I0 12 4Y 13 4I1 14 4I0 15 E# 16 VCC */
static const char *const V157[] = {
    "010H01LGH01L100V",          /* S=0  I0=1010 I1=0101 */
    "110L01HGL01H100V",          /* S=1 */
    "001L10HGL10H010V",          /* S=0  I0=0101 I1=1010 */
    "101H10LGH10L010V",          /* S=1 */
    "011L11LGL11L111V",          /* E#=1: all Y LOW */
    "111L11LGL11L111V",
    "010H10HGH01H010V",          /* S=0  I0=1111 I1=0000 */
    "110L10LGL01L010V",          /* S=1 */
    "101H01HGH10H100V",          /* S=1  I0=0000 I1=1111 */
    "001L01LGL10L100V",          /* S=0 */
};
/* 74HC161: 1 MR# 2 CP 3 D0 4 D1 5 D2 6 D3 7 CEP 8 GND 9 PE# 10 CET 11 Q3 12 Q2 13 Q1 14 Q0 15 TC 16 VCC */
static const char *const V161[] = {
    "0000000G10LLLLLV",          /* async clear -> 0000 */
    "1C10110G00HHLHLV",          /* load 1101 (13) */
    "1C00001G10HHLHLV",          /* CET=0: hold */
    "1C00000G11HHLHLV",          /* CEP=0: hold */
    "1C00001G11HHHLLV",          /* count -> 14 */
    "1C00001G11HHHHHV",          /* count -> 15, TC = 1 */
    "1000001G10HHHHLV",          /* CET=0 gates TC */
    "1C00001G11LLLLLV",          /* wrap -> 0 */
    "1C00001G11LLLHLV",          /* -> 1 */
    "1C01101G01LHHLLV",          /* load 0110 (load beats count) */
    "1C00001G11LHHHLV",          /* -> 7 */
    "0000001G11LLLLLV",          /* async clear */
    "0C11111G01LLLLLV",          /* clear beats load */
    "1C11111G01HHHHHV",          /* load 1111, TC = 1 */
};
/* 74HC595: 1 Q1 2 Q2 3 Q3 4 Q4 5 Q5 6 Q6 7 Q7 8 GND 9 Q7S 10 MR# 11 SHCP 12 STCP 13 OE# 14 DS 15 Q0 16 VCC */
static const char *const V595[] = {
    "ZZZZZZZGL00010ZV",          /* OE#=1 -> Q float, MR# clears shift reg */
    "LLLLLLLGL00C00LV",          /* latch zeros */
    "LLLLLLLGL1C001LV",          /* shift 1,0,1,1,0,0,1,0 */
    "LLLLLLLGL1C000LV",
    "LLLLLLLGL1C001LV",
    "LLLLLLLGL1C001LV",
    "LLLLLLLGL1C000LV",
    "LLLLLLLGL1C000LV",
    "LLLLLLLGL1C001LV",
    "LLLLLLLGH1C000LV",          /* 8th shift: first bit reaches Q7S */
    "HLLHHLHGH10C00LV",          /* latch -> Q0..Q7 = 0 1 0 0 1 1 0 1 */
    "ZZZZZZZGH10010ZV",          /* OE#=1 */
    "HLLHHLHGL1C001LV",          /* shift without latch: Q hold, Q7S moves */
    "HLLHHLHGL00000LV",          /* MR# clears shift reg only */
    "LLLLLLLGL00C00LV",          /* latch zeros */
    "LLLLLLLGL1C000LV",          /* shift 0,1,0,0,1,1,0,1 */
    "LLLLLLLGL1C001LV",
    "LLLLLLLGL1C000LV",
    "LLLLLLLGL1C000LV",
    "LLLLLLLGL1C001LV",
    "LLLLLLLGL1C001LV",
    "LLLLLLLGL1C000LV",
    "LLLLLLLGL1C001LV",
    "LHHLLHLGL10C00HV",          /* latch -> Q0..Q7 = 1 0 1 1 0 0 1 0 */
};

#define NV(a) ((uint8_t)(sizeof(a) / sizeof((a)[0])))

const icv_chip_t ICV_DB[] = {
    {"7400",  "Quad 2-in NAND",          14, "IIOIIOGOIIOIIV", FN_NAND, 4, QUAD_A,  NULL, 0},
    {"7402",  "Quad 2-in NOR",           14, "OIIOIIGIIOIIOV", FN_NOR,  4, QUAD_02, NULL, 0},
    {"7404",  "Hex inverter",            14, "IOIOIOGOIOIOIV", FN_NOT,  6, HEX,     NULL, 0},
    {"7408",  "Quad 2-in AND",           14, "IIOIIOGOIIOIIV", FN_AND,  4, QUAD_A,  NULL, 0},
    {"7410",  "Triple 3-in NAND",        14, "IIIIIOGOIIIOIV", FN_NAND, 3, TRI3,    NULL, 0},
    {"7411",  "Triple 3-in AND",         14, "IIIIIOGOIIIOIV", FN_AND,  3, TRI3,    NULL, 0},
    {"7414",  "Hex Schmitt inverter",    14, "IOIOIOGOIOIOIV", FN_NOT,  6, HEX,     NULL, 0},
    {"7420",  "Dual 4-in NAND",          14, "IINIIOGOIINIIV", FN_NAND, 2, DUAL4,   NULL, 0},
    {"7421",  "Dual 4-in AND",           14, "IINIIOGOIINIIV", FN_AND,  2, DUAL4,   NULL, 0},
    {"7427",  "Triple 3-in NOR",         14, "IIIIIOGOIIIOIV", FN_NOR,  3, TRI3,    NULL, 0},
    {"7432",  "Quad 2-in OR",            14, "IIOIIOGOIIOIIV", FN_OR,   4, QUAD_A,  NULL, 0},
    {"7486",  "Quad 2-in XOR",           14, "IIOIIOGOIIOIIV", FN_XOR,  4, QUAD_A,  NULL, 0},
    {"74125", "Quad 3-state buf, OE#",   14, "IITIITGTIITIIV", FN_NOT,  0, NOGATE,  V125, NV(V125)},
    {"74126", "Quad 3-state buf, OE",    14, "IITIITGTIITIIV", FN_NOT,  0, NOGATE,  V126, NV(V126)},
    {"74138", "3-to-8 decoder",          16, "IIIIIIOGOOOOOOOV", FN_NOT, 0, NOGATE, V138, NV(V138)},
    {"74157", "Quad 2-to-1 mux",         16, "IIIOIIOGOIIOIIIV", FN_NOT, 0, NOGATE, V157, NV(V157)},
    {"74161", "4-bit sync counter",      16, "IIIIIIIGIIOOOOOV", FN_NOT, 0, NOGATE, V161, NV(V161)},
    {"74595", "8-bit shift reg, latch",  16, "TTTTTTTGOIIIIITV", FN_NOT, 0, NOGATE, V595, NV(V595)},
};
const uint8_t ICV_DB_N = NV(ICV_DB);

/* ============================== HELPERS ============================== */
const char *icv_fn_name(icv_fn_t f)
{
    return f == FN_NAND ? "NAND" : f == FN_AND ? "AND" : f == FN_OR ? "OR" : f == FN_NOR ? "NOR" : f == FN_XOR ? "XOR" : "NOT";
}

const char *icv_bin_name(uint8_t b)
{
    static const char *const n[] = { "PASS", "MARGINAL", "FUNCTIONAL FAIL", "PARAMETRIC FAIL", "WRONG/UNKNOWN", "SETUP" };
    return b < 6 ? n[b] : "?";
}

uint8_t icv_sock_of(const icv_chip_t *c, uint8_t p)
{
    return (c->pins == 16 || p <= 7) ? p : (uint8_t)(p + 2);     /* 14-pin chips sit at the lever end */
}

static bool occupied(uint8_t pkg, uint8_t s)
{
    return pkg == 16 ? (s >= 1 && s <= 16) : (s <= 7 || s >= 10);
}

static bool eval_fn(icv_fn_t f, uint8_t bits, uint8_t n)
{
    bool all = bits == (uint8_t)((1u << n) - 1u), any = bits != 0;
    switch (f) {
        case FN_NAND: return !all;
        case FN_AND:  return all;
        case FN_OR:   return any;
        case FN_NOR:  return !any;
        case FN_XOR:  { uint8_t p = 0; for (uint8_t k = 0; k < n; k++) p ^= (bits >> k) & 1u; return p; }
        case FN_NOT:  return !any;
    }
    return false;
}

uint16_t icv_vec_count(const icv_chip_t *c)
{
    return c->ngates ? (uint16_t)(c->ngates * (1u << c->g[0].nin)) : c->nvec;
}

/* Gate chips: gate-major, every input combination of one gate while all other inputs are LOW,
 * every output checked on every vector (crosstalk). Vector chips: the stored strings. */
void icv_vec_get(const icv_chip_t *c, uint16_t i, char *out)
{
    uint8_t n = c->pins;
    if (!c->ngates) { memcpy(out, c->vec[i], n); out[n] = 0; return; }
    uint8_t nv = (uint8_t)(1u << c->g[0].nin), gs = (uint8_t)(i / nv), x = (uint8_t)(i % nv);
    for (uint8_t p = 0; p < n; p++) {
        char r = c->roles[p];
        out[p] = r == 'I' ? '0' : r == 'O' ? 'X' : r;
    }
    for (uint8_t h = 0; h < c->ngates; h++) {
        const icv_gate_t *g = &c->g[h];
        uint8_t bits = h == gs ? x : 0;
        for (uint8_t k = 0; k < g->nin; k++) out[g->in[k] - 1] = ((bits >> k) & 1u) ? '1' : '0';
        out[g->out - 1] = eval_fn(c->fn, bits, g->nin) ? 'H' : 'L';
    }
    out[n] = 0;
}

/* "7400" "74HC00" "SN74HC08N" "74hct595" "IC 74LS138" -> DB entry */
const icv_chip_t *icv_find(const char *s)
{
    if (!s) return NULL;
    const char *p = strstr(s, "74");
    while (p) {
        const char *q = p + 2;
        while (*q && isalpha((unsigned char)*q)) q++;
        char num[4] = {0}; uint8_t n = 0;
        while (*q && isdigit((unsigned char)*q) && n < 3) num[n++] = *q++;
        if (n >= 2) {
            char id[8]; snprintf(id, sizeof id, "74%s", num);
            for (uint8_t i = 0; i < ICV_DB_N; i++) if (!strcmp(ICV_DB[i].id, id)) return &ICV_DB[i];
        }
        p = strstr(p + 2, "74");
    }
    return NULL;
}

static void hiz_all(void) { for (uint8_t s = 1; s <= ICV_SOCK_MCU; s++) hw_sock_mode(s, HW_HIZ); }

void icv_safe(void)
{
    hiz_all();
    hw_power(false);
    hw_delay_ms(30);                              /* 100 nF + chip discharge through 100 ohm: < 1 ms */
    hw_gnd(false, false);
}

/* ============================== CURRENT ============================== */
static bool  s_idd;
static float s_off;
static float s_abort;                 /* active cut-off: iddAbort, or ID_ABORT_MA while identifying */
#define ID_ABORT_MA 60.0f             /* identify drives other parts' vectors: pins that are really outputs
                                       * fight the MCU through 1 kohm (3.3 mA each, <= 15 pins = 50 mA) */

static float idd_now(void)
{
    if (!s_idd) return -1.0f;
    float i = hw_idd_raw_mA() - s_off;
    return i < 0 ? -i : i;
}

static float idd_avg(uint8_t n)
{
    if (!s_idd) return -1.0f;
    float s = 0;
    for (uint8_t k = 0; k < n; k++) { hw_delay_ms(5); s += idd_now(); }      /* > one INA219 average (4.3 ms) */
    return s / n;
}

/* Over the abort limit on 3 readings 5 ms apart: one bad I2C read never cuts power. */
static const char *guard(icv_result_t *r)
{
    if (!s_idd) return NULL;
    float i = idd_now();
    if (i <= s_abort) { if (i > r->iddMax) r->iddMax = i; return NULL; }
    for (uint8_t k = 0; k < 2; k++) {
        hw_delay_ms(5);
        i = idd_now();
        if (i <= s_abort) return NULL;
    }
    r->iddMax = i;
    return "OVERCURRENT";
}

/* ============================== CONTACT SCAN (unpowered) ==============================
 * Relay off: S16 (chip VCC) is held at 0 V through 100 ohm. A weak pull-up on a chip lead then
 * forward-biases its protection diode into VCC: the lead reads ~0.6 V = LOW. An empty contact
 * reads HIGH.
 *  pass A  all S1..S15 pulled up         upright chip: every lead LOW (its VCC is on S16)
 *  pass B  S7, S8 held LOW, rest pulled up  any chip: leads LOW through VCC or GND diodes
 * Upright -> A LOW on every occupied position. Rotated (VCC lands on S7/S8) -> A mostly HIGH,
 * B LOW. Empty -> both HIGH. Package: S8/S9 LOW in pass A only with a 16-pin chip. */
void icv_scan(icv_scan_t *s)
{
    memset(s, 0, sizeof *s);
    hw_power(false);
    hw_gnd(false, false);
    for (uint8_t k = 1; k <= ICV_SOCK_MCU; k++) hw_sock_mode(k, HW_PULLUP);
    hw_delay_ms(SCAN_MS);
    for (uint8_t k = 1; k <= ICV_SOCK_MCU; k++) {
        bool hi = hw_sock_read(k);
        s->a[k]  = hi ? 'H' : 'L';
        s->va[k] = hw_sock_volts(k);
        if (!hi) s->nA++;
    }
    hw_sock_mode(7, HW_OUT0);
    hw_sock_mode(8, HW_OUT0);
    hw_delay_ms(SCAN_MS);
    for (uint8_t k = 1; k <= ICV_SOCK_MCU; k++) {
        if (k == 7 || k == 8) { s->b[k] = '-'; continue; }
        bool hi = hw_sock_read(k);
        s->b[k] = hi ? 'H' : 'L';
        if (!hi) s->nB++;
    }
    hiz_all();

    if (s->nB == 0) { s->st = s->nA ? SCAN_MISPLACED : SCAN_EMPTY; return; }
    uint8_t pkg = (s->a[8] == 'L' || s->a[9] == 'L') ? 16 : 14;
    for (uint8_t k = 1; k <= ICV_SOCK_MCU; k++) {
        if (!occupied(pkg, k) || s->a[k] == 'L') continue;
        if (s->nMissing < 4) s->missing[s->nMissing] = k;
        s->nMissing++;
    }
    if (s->nMissing == 0)      s->st = SCAN_OK;
    else if (s->nMissing <= 3) s->st = SCAN_CONTACT;
    else                       s->st = SCAN_ROTATED;
    s->pkg = s->st == SCAN_ROTATED ? 0 : pkg;
    if (s->st == SCAN_OK)
        for (uint8_t k = 1; k <= ICV_SOCK_MCU && !s->shortSock; k++)
            if (occupied(pkg, k) && s->va[k] >= 0 && s->va[k] < SHORT_V) s->shortSock = k;
}

/* ============================== POWER ============================== */
static const char *power_on(uint8_t pkg, icv_result_t *r)
{
    uint8_t gs = pkg == 14 ? 7 : 8;
    for (uint8_t s = 1; s <= ICV_SOCK_MCU; s++)       /* unknown pins: defined LOW, weakly */
        hw_sock_mode(s, (occupied(pkg, s) && s != gs) ? HW_PULLDN : HW_HIZ);
    hw_gnd(pkg == 14, pkg == 16);
    hw_delay_ms(2);
    hw_power(true);
    hw_delay_ms(25);                                   /* relay operate ~10 ms + bounce */
    r->vcc = hw_vcc();
    const char *e = guard(r);
    if (e) return e;
    if (r->vcc < ICV_LIM.vccMin) return "VCC_LOW";
    if (r->vcc > ICV_LIM.vccMax) return "VCC_HIGH";
    return NULL;
}

/* inputs driven LOW, outputs / NC hi-Z, supply pins never driven */
static void park(const icv_chip_t *c)
{
    for (uint8_t p = 1; p <= c->pins; p++) {
        uint8_t s = icv_sock_of(c, p);
        if (s > ICV_SOCK_MCU) continue;
        hw_sock_mode(s, c->roles[p - 1] == 'I' ? HW_OUT0 : HW_HIZ);
    }
}

/* ============================== MEASURE ============================== */
static void apply_inputs(const icv_chip_t *c, const char *v)
{
    bool clk = false;
    for (uint8_t p = 1; p <= c->pins; p++) {
        if (c->roles[p - 1] != 'I') continue;
        char ch = v[p - 1];
        hw_sock_mode(icv_sock_of(c, p), ch == '1' ? HW_OUT1 : HW_OUT0);
        if (ch == 'C') clk = true;
    }
    hw_delay_us(SETTLE_US);
    if (!clk) return;
    for (uint8_t p = 1; p <= c->pins; p++) if (c->roles[p - 1] == 'I' && v[p - 1] == 'C') hw_sock_mode(icv_sock_of(c, p), HW_OUT1);
    hw_delay_us(CLK_US);
    for (uint8_t p = 1; p <= c->pins; p++) if (c->roles[p - 1] == 'I' && v[p - 1] == 'C') hw_sock_mode(icv_sock_of(c, p), HW_OUT0);
    hw_delay_us(SETTLE_US);
}

typedef struct { char m; float v; bool adc; } rd_t;

static rd_t read_out(uint8_t s, float vcc)
{
    rd_t r;
    float v = hw_sock_volts(s);
    if (v >= 0) {
        float x = v / vcc;
        r.adc = true; r.v = v;
        r.m = x >= VALID_HI ? 'H' : x <= VALID_LO ? 'L' : 'X';
    } else {
        r.adc = false; r.v = -1;
        r.m = hw_sock_read(s) ? 'H' : 'L';
    }
    return r;
}

/* 3-state check: a floating output follows both pulls */
static bool floats(uint8_t s)
{
    hw_sock_mode(s, HW_PULLUP); hw_delay_us(PULL_US); bool a = hw_sock_read(s);
    hw_sock_mode(s, HW_PULLDN); hw_delay_us(PULL_US); bool b = hw_sock_read(s);
    hw_sock_mode(s, HW_HIZ);
    return a && !b;
}

/* drive check: the output keeps its level against the opposite 40 kohm pull */
static bool holds(uint8_t s, bool high)
{
    hw_sock_mode(s, high ? HW_PULLDN : HW_PULLUP); hw_delay_us(PULL_US);
    bool v = hw_sock_read(s);
    hw_sock_mode(s, HW_HIZ);
    return v == high;
}

static float level_q(float x, bool high, float vcc)
{
    float sr = ICV_LIM.strongMargin / vcc;
    float q  = high ? (x - VALID_HI) / ((1.0f - sr) - VALID_HI) : (VALID_LO - x) / (VALID_LO - sr);
    return q < 0 ? 0 : q > 1 ? 1 : q;
}

static int8_t gate_of_out(const icv_chip_t *c, uint8_t p)
{
    for (uint8_t h = 0; h < c->ngates; h++) if (c->g[h].out == p) return (int8_t)h;
    return -1;
}

/* Runs every vector of c. full = record everything into r (levels, drive, per-vector detail);
 * otherwise only the match fraction is returned (identify). */
static float run_vectors(const icv_chip_t *c, icv_result_t *r, bool full, const char **ab)
{
    char v[ICV_MAX_PINS + 1];
    char tm[ICV_MAX_PINS + 1];
    float tv[ICV_MAX_PINS + 1];
    uint16_t n = icv_vec_count(c), ok = 0, tot = 0;
    uint8_t  pinTried[ICV_MAX_PINS + 1] = {0}, pinBad[ICV_MAX_PINS + 1] = {0};
    float vcc = r->vcc > 0.5f ? r->vcc : 3.3f;
    park(c);
    hw_delay_us(500);
    for (uint16_t i = 0; i < n; i++) {
        icv_vec_get(c, i, v);
        apply_inputs(c, v);
        bool vok = true;
        uint8_t failPin = 0, firstOut = 0;
        for (uint8_t p = 1; p <= c->pins; p++) {
            char role = c->roles[p - 1], ex = v[p - 1];
            tm[p] = 'X'; tv[p] = -1;
            if ((role != 'O' && role != 'T') || ex == 'X') continue;
            if (!firstOut) firstOut = p;
            uint8_t s = icv_sock_of(c, p);
            icv_pin_t *pr = &r->pin[p];
            bool good;
            if (ex == 'Z') {
                good = floats(s);
                tm[p] = good ? 'Z' : 'D';
                if (full) { r->zTot++; r->zOk += good; pr->zTot++; pr->zOk += good; }
            } else {
                rd_t q = read_out(s, vcc);
                bool high = ex == 'H';
                good = q.m == ex;
                tm[p] = q.m; tv[p] = q.v;
                if (full && q.adc) {
                    if (high) { if (pr->voh < 0 || q.v < pr->voh) pr->voh = q.v; }
                    else      { if (q.v > pr->vol) pr->vol = q.v; }
                    if (good) {
                        float lq = level_q(q.v / vcc, high, vcc);
                        r->adcReads++; r->qsum += lq; if (lq >= 1.0f) r->strong++;
                    }
                }
                if (full && good) {
                    bool h = holds(s, high);
                    pr->driveTot++; pr->driveOk += h; r->driveTot++; r->driveOk += h;
                    if (!h && !r->badPin) r->badPin = p;
                }
            }
            tot++; ok += good;
            pinTried[p] = 1; if (!good) pinBad[p] = 1;
            if (full) {
                r->reads++; r->correct += good; pr->reads++;
                if (!good) {
                    pr->bad++;
                    if (!r->badPin) r->badPin = p;
                    int8_t gh = gate_of_out(c, p);
                    if (gh >= 0) r->gateOk &= (uint8_t)~(1u << gh);
                }
            }
            if (!good) { vok = false; if (!failPin) failPin = p; }
        }
        if (full && i < ICV_MAX_VEC) {
            icv_vec_t *e = &r->vec[i];
            uint8_t rp = c->ngates ? c->g[i / (1u << c->g[0].nin)].out : (failPin ? failPin : firstOut);
            e->ok = vok; e->failPin = failPin; e->rpin = rp;
            e->exp = rp ? v[rp - 1] : 'X'; e->m = rp ? tm[rp] : 'X'; e->v = rp ? tv[rp] : -1;
            r->nvec = (uint8_t)(i + 1);
        }
        const char *g = guard(r);
        if (g) { *ab = g; return 0; }
    }
    park(c);
    /* match score: mostly the share of output pins that were right on every vector, so one dead
     * output on a real 7400 still beats a different part that happens to agree on many reads */
    uint8_t pt = 0, pg = 0;
    for (uint8_t p = 1; p <= c->pins; p++) if (pinTried[p]) { pt++; pg += !pinBad[p]; }
    float readF = tot ? (float)ok / tot : 0.0f, pinF = pt ? (float)pg / pt : 0.0f;
    return 0.6f * pinF + 0.4f * readF;
}

static void iddq(const icv_chip_t *c, icv_result_t *r, const char **ab)
{
    park(c);
    hw_delay_ms(10);
    r->iddLo = idd_avg(3);
    for (uint8_t p = 1; p <= c->pins; p++)
        if (c->roles[p - 1] == 'I') hw_sock_mode(icv_sock_of(c, p), HW_OUT1);
    hw_delay_ms(10);
    r->iddHi = idd_avg(3);
    park(c);
    r->iddQ = r->iddLo > r->iddHi ? r->iddLo : r->iddHi;
    if (s_idd && r->iddQ > s_abort) *ab = guard(r);
    if (r->iddQ > r->iddMax) r->iddMax = r->iddQ;
}

/* each input must follow a pull-up and a pull-down: an input shorted to a rail, to another pin
 * or with heavy leakage cannot */
static void input_check(const icv_chip_t *c, icv_result_t *r)
{
    park(c);
    hw_delay_us(SETTLE_US);
    for (uint8_t p = 1; p <= c->pins; p++) {
        if (c->roles[p - 1] != 'I') continue;
        uint8_t s = icv_sock_of(c, p);
        hw_sock_mode(s, HW_PULLUP); hw_delay_us(PULL_US); bool u = hw_sock_read(s);
        hw_sock_mode(s, HW_PULLDN); hw_delay_us(PULL_US); bool d = !hw_sock_read(s);
        hw_sock_mode(s, HW_OUT0);
        r->pin[p].inPU = u; r->pin[p].inPD = d;
        r->inTot += 2; r->inOk += (uint16_t)(u + d);
        if (!(u && d) && !r->badPin) r->badPin = p;
    }
}

static void identify(uint8_t pkg, icv_result_t *r, const char **ab)
{
    float second = 0, maxBefore = r->iddMax;
    r->nMatch = 0; r->best = NULL; r->bestScore = 0;
    s_abort = ID_ABORT_MA;
    for (uint8_t i = 0; i < ICV_DB_N; i++) {
        const icv_chip_t *c = &ICV_DB[i];
        if (c->pins != pkg) continue;
        float sc = run_vectors(c, r, false, ab);
        if (*ab) { s_abort = ICV_LIM.iddAbort; return; }
        if (sc >= 0.9999f && r->nMatch < ICV_MAX_MATCH) r->match[r->nMatch++] = c;
        if (sc > r->bestScore) { second = r->bestScore; r->bestScore = sc; r->best = c; }
        else if (sc > second)  second = sc;
    }
    s_abort = ICV_LIM.iddAbort;
    r->iddMax = maxBefore;                             /* contention current is not the chip's own */
    if (r->bestScore - second < 0.10f && r->nMatch == 0) r->best = NULL;   /* no clear winner */
}

/* ============================== VERDICT ============================== */
static void finish(icv_result_t *r)
{
    float fF = r->reads    ? (float)r->correct / r->reads : 0;
    float fL = r->adcReads ? r->qsum / r->adcReads        : (r->reads ? 1.0f : 0);
    float fD = r->driveTot ? (float)r->driveOk / r->driveTot : 1.0f;
    float fI = r->inTot    ? (float)r->inOk / r->inTot       : 1.0f;
    float fS = -1;
    if (r->iddQ >= 0) fS = r->iddQ <= ICV_LIM.iddqWarn ? 1.0f : r->iddQ <= ICV_LIM.iddqFail ? 0.5f : 0.0f;
    r->fFunc = fF; r->fLevel = fL; r->fDrive = fD; r->fInput = fI; r->fSupply = fS;
    float wsum = W_FUNC + W_LEVEL + W_DRIVE + W_INPUT + (fS >= 0 ? W_SUPPLY : 0);
    float sc   = 100.0f * (W_FUNC * fF + W_LEVEL * fL + W_DRIVE * fD + W_INPUT * fI + (fS >= 0 ? W_SUPPLY * fS : 0)) / wsum;
    if (!r->tested || r->aborted) sc = 0;

    for (uint8_t h = 0; r->c && h < r->c->ngates; h++)
        if (!(r->gateOk & (1u << h))) { r->badGate = (int8_t)h; break; }

    if (r->scan.st != SCAN_OK) {
        r->bin = BIN_SETUP;
        r->verdict = r->scan.st == SCAN_EMPTY ? "NO_IC" : "SETUP";
        if (!r->reason) r->reason = r->scan.st == SCAN_EMPTY ? "EMPTY" : r->scan.st == SCAN_ROTATED ? "ROTATED" :
                                    r->scan.st == SCAN_CONTACT ? "CONTACT" : "MISPLACED";
    } else if (r->aborted) {
        bool oc = r->reason && !strcmp(r->reason, "OVERCURRENT");
        r->bin = oc ? BIN_PARAM : BIN_SETUP;
        r->verdict = oc ? "FAIL" : "SETUP";
    } else if (!r->tested) {
        r->bin = BIN_WRONG;
        r->verdict = (r->reason && !strcmp(r->reason, "PACKAGE")) ? "WRONG_PART" : "UNKNOWN";
        if (!r->reason) r->reason = "UNKNOWN";
    } else if (fF < 1.0f) {
        bool other = r->claimed && r->nMatch && r->match[0] != r->claimed;
        r->bin = other ? BIN_WRONG : BIN_FUNC;
        r->verdict = other ? "WRONG_PART" : "FAIL";
    } else if (fD < 1.0f || fI < 1.0f || (fS >= 0 && r->iddQ > ICV_LIM.iddqFail) || r->scan.shortSock) {
        r->bin = BIN_PARAM; r->verdict = "FAIL";
    } else if (r->strong < r->adcReads || (fS >= 0 && r->iddQ > ICV_LIM.iddqWarn)) {
        r->bin = BIN_MARGINAL; r->verdict = "MARGINAL";
    } else {
        r->bin = BIN_PASS; r->verdict = "PASS";
    }
    if (r->bin == BIN_WRONG && !strcmp(r->verdict, "UNKNOWN") && sc > 20) sc = 20;
    if ((r->bin == BIN_FUNC || r->bin == BIN_PARAM || r->bin == BIN_WRONG) && sc > 49) sc = 49;
    r->score = sc;
}

/* ============================== ENTRY ============================== */
#define STEP(n, name) do { if (cb) cb((n), 7, (name)); } while (0)

void icv_run(const icv_chip_t *claimed, icv_result_t *r, icv_progress_cb cb)
{
    uint32_t t0 = hw_ms();
    memset(r, 0, sizeof *r);
    r->claimed = claimed;
    r->badGate = -1;
    r->iddOff = r->iddLo = r->iddHi = r->iddQ = r->iddMax = -1;
    for (uint8_t p = 0; p <= ICV_MAX_PINS; p++) { r->pin[p].voh = r->pin[p].vol = -1; r->pin[p].inPU = r->pin[p].inPD = -1; }
    s_idd = hw_has_idd();
    s_abort = ICV_LIM.iddAbort;
    const char *ab = NULL;

    STEP(1, "contact");
    icv_safe();
    icv_scan(&r->scan);
    if (r->scan.st != SCAN_OK) { finish(r); r->ms = hw_ms() - t0; return; }
    uint8_t pkg = r->scan.pkg;

    if (s_idd) {                                       /* relay off = zero current: sensor offset */
        float s = 0;
        for (uint8_t k = 0; k < 4; k++) { hw_delay_ms(5); s += hw_idd_raw_mA(); }
        s_off = s / 4; r->iddOff = s_off; r->iddMax = 0;
    }

    STEP(2, "power");
    ab = power_on(pkg, r);
    if (ab) goto abort;

    STEP(3, "identify");
    identify(pkg, r, &ab);
    if (ab) goto abort;

    const icv_chip_t *t = NULL;
    if (claimed && claimed->pins == pkg) t = claimed;
    else if (claimed)                    r->reason = "PACKAGE";
    else if (r->nMatch)                  t = r->match[0];
    else if (r->best && r->bestScore >= 0.50f) t = r->best;        /* damaged part: test as its best match */
    else                                 r->reason = "UNKNOWN";

    if (t) {
        r->c = t;
        r->gateOk = (uint8_t)((1u << t->ngates) - 1u);
        for (uint8_t p = 1; p <= t->pins; p++) { r->pin[p].role = t->roles[p - 1]; r->pin[p].sock = icv_sock_of(t, p); }
        STEP(4, "supply_current");
        iddq(t, r, &ab);
        if (ab) goto abort;
        STEP(5, "functional");
        run_vectors(t, r, true, &ab);
        if (ab) goto abort;
        STEP(6, "pins");
        input_check(t, r);
        r->tested = true;
    }
    icv_safe();
    STEP(7, "score");
    finish(r);
    r->ms = hw_ms() - t0;
    return;

abort:
    icv_safe();
    r->aborted = true;
    r->reason = ab;
    STEP(7, "score");
    finish(r);
    r->ms = hw_ms() - t0;
}
