/* Minimal INA219 driver (HAL I2C) with shunt-dependent calibration. */
#include "ina219.h"

#define REG_CONFIG   0x00u
#define REG_BUSV     0x02u
#define REG_CURRENT  0x04u
#define REG_CAL      0x05u
/* BRNG = 16 V | PGA (bits 12:11) | BADC 12-bit | SADC 12-bit x8 average (4.3 ms) | shunt+bus continuous */
#define CFG_BASE     0x01DFu

static I2C_HandleTypeDef *s_i2c;
static uint16_t           s_addr;
static volatile uint32_t  s_err;
static float              s_lsb_mA = 0.05f;

uint32_t ina219_errors(void) { return s_err; }
float    ina219_lsb_mA(void) { return s_lsb_mA; }

static bool wr16(uint8_t reg, uint16_t v)
{
    uint8_t b[2] = { (uint8_t)(v >> 8), (uint8_t)v };
    if (HAL_I2C_Mem_Write(s_i2c, s_addr, reg, I2C_MEMADD_SIZE_8BIT, b, 2, 20) == HAL_OK) return true;
    s_err++;
    return false;
}

static bool rd16(uint8_t reg, uint16_t *v)
{
    uint8_t b[2];
    if (HAL_I2C_Mem_Read(s_i2c, s_addr, reg, I2C_MEMADD_SIZE_8BIT, b, 2, 20) != HAL_OK) { s_err++; return false; }
    *v = (uint16_t)((b[0] << 8) | b[1]);
    return true;
}

bool ina219_begin_shunt(I2C_HandleTypeDef *hi2c, uint8_t addr7, float shunt_ohm, float max_mA)
{
    s_i2c  = hi2c;
    s_addr = (uint16_t)(addr7 << 1);
    if (HAL_I2C_IsDeviceReady(s_i2c, s_addr, 3, 10) != HAL_OK) return false;

    float vmax = max_mA * 1e-3f * shunt_ohm;                          /* shunt voltage at max current */
    uint16_t pg = vmax <= 0.040f ? 0u : vmax <= 0.080f ? 1u : vmax <= 0.160f ? 2u : 3u;
    float lsbA = (max_mA * 1e-3f) / 32767.0f;
    float calF = 0.04096f / (lsbA * shunt_ohm);
    if (calF > 65534.0f) calF = 65534.0f;
    uint16_t cal = (uint16_t)calF & 0xFFFEu;
    s_lsb_mA = 1000.0f * 0.04096f / ((float)cal * shunt_ohm);         /* LSB actually in use */
    return wr16(REG_CAL, cal) && wr16(REG_CONFIG, (uint16_t)(CFG_BASE | (pg << 11)));
}

bool ina219_begin(I2C_HandleTypeDef *hi2c, uint8_t addr7) { return ina219_begin_shunt(hi2c, addr7, 0.1f, 400.0f); }

float ina219_current_mA(void)
{
    uint16_t r;
    if (!rd16(REG_CURRENT, &r)) return 0.0f;
    return (float)(int16_t)r * s_lsb_mA;
}

float ina219_bus_V(void)
{
    uint16_t r;
    if (!rd16(REG_BUSV, &r)) return 0.0f;
    return (float)(r >> 3) * 0.004f;                                   /* 4 mV LSB */
}
