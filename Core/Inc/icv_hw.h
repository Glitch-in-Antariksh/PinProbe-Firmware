/*
 * IC VISION v5 - hardware layer used by the test engine (icv_core.c).
 *
 * The engine never touches GPIO registers itself. icv_hw_stm32.c implements this for the
 * NUCLEO-F401RE; host_test/sim_hw.c implements it with a simulated socket and chip.
 *
 * Socket numbering: ZIF-16 positions S1..S16 (S1 = lever end, left row S1..S8 top to bottom,
 * right row S16..S9 top to bottom). S1..S15 reach an MCU pin through 1 kohm. S16 is the chip
 * supply (relay K9 COM), it has no MCU pin.
 */
#ifndef ICV_HW_H
#define ICV_HW_H

#include <stdbool.h>
#include <stdint.h>

#define ICV_SOCK_N   16          /* S1..S16 */
#define ICV_SOCK_MCU 15          /* S1..S15 have an MCU pin */

typedef enum {
    HW_HIZ = 0,                  /* input, no pull (analog mode where the pin has an ADC channel) */
    HW_OUT0,                     /* push-pull output LOW  */
    HW_OUT1,                     /* push-pull output HIGH */
    HW_PULLUP,                   /* input, internal pull-up (~40 kohm) */
    HW_PULLDN                    /* input, internal pull-down (~40 kohm) */
} hw_mode_t;

void     hw_sock_mode(uint8_t s, hw_mode_t m);   /* s = 1..15 */
bool     hw_sock_read(uint8_t s);                /* digital level */
bool     hw_sock_has_adc(uint8_t s);
float    hw_sock_volts(uint8_t s);               /* volts, < 0 if the pin has no ADC channel */

void     hw_power(bool on);                      /* relay K9: true = S16 gets 3V3 through the INA219 */
void     hw_gnd(bool q1_s7, bool q2_s8);         /* IRLZ44N ground switches */

bool     hw_has_idd(void);                       /* INA219 #1 fitted and answering */
float    hw_idd_raw_mA(void);                    /* signed shunt current, mA (no offset removed) */
float    hw_vcc(void);                           /* supply at the socket (INA219 bus V, else VDDA) */

void     hw_delay_us(uint32_t us);
void     hw_delay_ms(uint32_t ms);
uint32_t hw_ms(void);

#endif /* ICV_HW_H */
