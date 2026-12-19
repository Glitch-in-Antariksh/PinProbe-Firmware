#ifndef INA219_H
#define INA219_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"

/* Old call: 0.1 ohm shunt (module as shipped), 400 mA range. */
bool  ina219_begin(I2C_HandleTypeDef *hi2c, uint8_t addr7);
/* Any shunt: picks the PGA range and calibration for max_mA through shunt_ohm.
 * IC VISION v5: 10 ohm (R100 replaced) with max 30 mA, or 0.1 ohm with max 400 mA. */
bool  ina219_begin_shunt(I2C_HandleTypeDef *hi2c, uint8_t addr7, float shunt_ohm, float max_mA);
float ina219_current_mA(void);   /* signed */
float ina219_bus_V(void);        /* voltage at VIN- */
float ina219_lsb_mA(void);       /* current resolution in use */
uint32_t ina219_errors(void);    /* running count of failed I2C transfers */

#endif /* INA219_H */
