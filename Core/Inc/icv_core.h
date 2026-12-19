/*
 * IC VISION v5 - logic IC test engine (portable C, no HAL).
 *
 * Supported: 14-pin 74HC00/02/04/08/10/11/14/20/21/27/32/86/125/126
 *            16-pin 74HC138/157/161/595
 *
 * Every test measures, in order:
 *   1. contact scan (unpowered): presence, package 14/16, orientation, per-pin contact
 *   2. power-up: VCC at the socket, inrush / short guard
 *   3. identify: which supported part the chip behaves like (wrong part / remark check)
 *   4. quiescent supply current IDDq, inputs all LOW and all HIGH
 *   5. functional vectors: truth table / sequence / tri-state, every output on every vector,
 *      output voltage VOH / VOL, output drive against a 40 kohm load, dynamic IDD
 *   6. input integrity: every input must follow pull-up and pull-down (no short / leakage)
 *   7. score, bin, verdict
 */
#ifndef ICV_CORE_H
#define ICV_CORE_H

#include <stdbool.h>
#include <stdint.h>

#define ICV_MAX_PINS   16
#define ICV_MAX_VEC    64
#define ICV_MAX_MATCH  4
#define ICV_SOCK_ARR   17            /* arrays indexed by socket 1..16 */

typedef enum { FN_NAND, FN_AND, FN_OR, FN_NOR, FN_XOR, FN_NOT } icv_fn_t;
typedef struct { uint8_t in[4]; uint8_t nin; uint8_t out; } icv_gate_t;

/* roles: one char per chip pin (index 0 = pin 1)
 *   I input   O output   T 3-state output   V supply   G ground   N not connected
 * vector strings: same length, per pin
 *   inputs  '0' '1', or 'C' = positive clock pulse (0 -> 1 -> 0) after the other inputs are set
 *   outputs 'L' 'H' 'Z' (must float), 'X' (don't care)
 *   V/G/N   the role letter itself */
typedef struct {
    const char *id;
    const char *name;
    uint8_t     pins;                /* 14 or 16 */
    const char *roles;
    icv_fn_t    fn;                  /* gate chips */
    uint8_t     ngates;              /* 0 = vector chip */
    icv_gate_t  g[6];
    const char *const *vec;          /* vector chips */
    uint8_t     nvec;
} icv_chip_t;

extern const icv_chip_t ICV_DB[];
extern const uint8_t    ICV_DB_N;

typedef enum {
    SCAN_EMPTY = 0,                  /* nothing in the socket (or chip not at the lever end) */
    SCAN_OK,                         /* upright chip, every lead in contact */
    SCAN_ROTATED,                    /* chip present but its VCC pin is not on S16: turned round */
    SCAN_CONTACT,                    /* upright chip, 1..3 leads not touching */
    SCAN_MISPLACED                   /* pattern that fits no orientation */
} icv_scan_state_t;

typedef struct {
    icv_scan_state_t st;
    uint8_t pkg;                     /* 14 / 16, 0 = unknown */
    char    a[ICV_SOCK_ARR];         /* pass A per socket 1..15: 'L' diode/low, 'H' open */
    char    b[ICV_SOCK_ARR];         /* pass B (S7, S8 held LOW) */
    float   va[ICV_SOCK_ARR];        /* pass A ADC volts, -1 = no ADC on that pin */
    uint8_t nA, nB;                  /* LOW counts */
    uint8_t missing[4], nMissing;    /* sockets of leads with no contact */
    uint8_t shortSock;               /* a lead reading < 0.2 V in pass A (tied to VCC), 0 = none */
} icv_scan_t;

typedef struct {
    char     role;
    uint8_t  sock;
    float    voh, vol;               /* lowest HIGH / highest LOW seen on this output (V), -1 = none */
    uint16_t reads, bad;
    uint8_t  driveTot, driveOk;      /* held its level against the opposite 40 kohm pull */
    uint8_t  zTot, zOk;              /* floated when disabled */
    int8_t   inPU, inPD;             /* inputs: followed pull-up / pull-down, -1 = not tested */
} icv_pin_t;

typedef struct {
    uint8_t ok;
    uint8_t failPin;                 /* first chip pin that disagreed, 0 = none */
    uint8_t rpin;                    /* report pin (gate output / first failing output) */
    char    exp, m;                  /* expected / measured level on rpin: H L Z X */
    float   v;                       /* volts on rpin, -1 = digital only */
} icv_vec_t;

enum { BIN_PASS = 0, BIN_MARGINAL, BIN_FUNC, BIN_PARAM, BIN_WRONG, BIN_SETUP };

typedef struct {
    const icv_chip_t *c;             /* type the full test ran on (NULL if none) */
    const icv_chip_t *claimed;       /* type asked for (NULL = auto) */
    icv_scan_t scan;
    bool    tested;                  /* full test ran */
    bool    aborted;
    const char *reason;              /* EMPTY ROTATED CONTACT MISPLACED VCC_LOW VCC_HIGH OVERCURRENT PACKAGE UNKNOWN */
    float   vcc;
    float   iddOff, iddLo, iddHi, iddQ, iddMax;     /* mA, -1 = no current sensor */
    uint8_t nvec;
    icv_vec_t vec[ICV_MAX_VEC];
    uint16_t reads, correct, strong, adcReads;
    float    qsum;
    uint16_t zTot, zOk, driveTot, driveOk, inTot, inOk;
    icv_pin_t pin[ICV_MAX_PINS + 1];
    uint8_t  gateOk;                 /* bit g = gate g passed (gate chips) */
    int8_t   badGate;                /* first failing gate, -1 = none */
    uint8_t  badPin;                 /* first failing chip pin, 0 = none */
    uint8_t  nMatch;                 /* identify: parts it passes 100 % */
    const icv_chip_t *match[ICV_MAX_MATCH];
    const icv_chip_t *best;
    float    bestScore;
    float    fFunc, fLevel, fDrive, fInput, fSupply, score;   /* 0..1, supply -1 = not measured */
    uint8_t  bin;
    const char *verdict;             /* PASS MARGINAL FAIL WRONG_PART UNKNOWN NO_IC SETUP */
    uint32_t ms;
} icv_result_t;

typedef struct {
    float vccMin, vccMax;            /* V */
    float iddAbort;                  /* mA: power is cut above this */
    float iddqWarn, iddqFail;        /* mA: quiescent current marginal / fail */
    float strongMargin;              /* V from the rail for a "strong" level */
} icv_limits_t;
extern icv_limits_t ICV_LIM;

typedef void (*icv_progress_cb)(uint8_t step, uint8_t of, const char *name);

void              icv_safe(void);                                  /* power off, pins hi-Z */
void              icv_scan(icv_scan_t *s);                         /* chip must be unpowered */
const icv_chip_t *icv_find(const char *s);                         /* "7400" "74HC00" "SN74HC595N" */
void              icv_run(const icv_chip_t *claimed, icv_result_t *r, icv_progress_cb cb);
uint16_t          icv_vec_count(const icv_chip_t *c);
void              icv_vec_get(const icv_chip_t *c, uint16_t i, char *out);   /* out >= pins+1 bytes */
uint8_t           icv_sock_of(const icv_chip_t *c, uint8_t pin);
const char       *icv_bin_name(uint8_t bin);
const char       *icv_fn_name(icv_fn_t f);

#endif /* ICV_CORE_H */
