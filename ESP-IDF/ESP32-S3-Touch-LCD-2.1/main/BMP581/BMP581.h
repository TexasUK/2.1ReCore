#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "I2C_Driver/I2C_Driver.h"

/* -------- I2C address -------- */
#define BMP581_I2C_ADDR              0x47

/* -------- Register map (per Bosch BMP581 datasheet) -------- */
/* IDs */
#define BMP581_REG_CHIP_ID           0x01  // should read 0x50
#define BMP581_REG_REV_ID            0x02

/* Temperature (compensated, 24-bit unsigned) */
#define BMP581_REG_TEMP_XLSB         0x1D
#define BMP581_REG_TEMP_LSB          0x1E
#define BMP581_REG_TEMP_MSB          0x1F

/* Pressure (compensated, 24-bit unsigned) */
#define BMP581_REG_PRESS_XLSB        0x20
#define BMP581_REG_PRESS_LSB         0x21
#define BMP581_REG_PRESS_MSB         0x22

#define BMP581_REG_STATUS            0x28

/* Config */
#define BMP581_REG_DSP_CONFIG        0x30
#define BMP581_REG_DSP_IIR           0x31
#define BMP581_REG_OSR_CONFIG        0x36
#define BMP581_REG_ODR_CONFIG        0x37
#define BMP581_REG_OSR_EFF           0x38

/* Command */
#define BMP581_REG_CMD               0x7E
#define BMP581_CMD_SOFT_RESET        0xB6

/* -------- Bit helpers for OSR/ODR --------
 * OSR_CONFIG (0x36):
 *   [2:0] osr_t, [5:3] osr_p, [6] press_en
 */
#define BMP581_OSR_T(v)              ((uint8_t)((v) & 0x07))
#define BMP581_OSR_P(v)              ((uint8_t)(((v) & 0x07) << 3))
#define BMP581_PRESS_EN              (1u << 6)

/* Oversampling enum */
typedef enum {
    BMP581_OSR_1X   = 0,
    BMP581_OSR_2X   = 1,
    BMP581_OSR_4X   = 2,
    BMP581_OSR_8X   = 3,
    BMP581_OSR_16X  = 4,
    BMP581_OSR_32X  = 5,
    BMP581_OSR_64X  = 6,
    BMP581_OSR_128X = 7
} bmp581_osr_t;

/* ODR_CONFIG (0x37): bit0 = power mode (1 = NORMAL)
 * We keep ODR code at reset default; just set NORMAL mode.
 */
#define BMP581_PWR_MODE_NORMAL       (1u << 0)

/* -------- Public data -------- */
typedef struct {
    float pressure;            // Pa
    float temperature;         // °C
    float altitude;            // m
    float sea_level_pressure;  // Pa
    bool  valid;
    uint32_t timestamp;        // ms
} baro_data_t;

/* API */
void  BMP581_Init(void);
bool  BMP581_IsConnected(void);
bool  BMP581_ReadData(baro_data_t *data);
void  BMP581_SetSeaLevelPressure(float pressure);
float BMP581_CalculateAltitude(float pressure, float sea_level_pressure);

/* Optional logging hooks (kept for compatibility) */
void  BMP581_StartLogging(void);
void  BMP581_StopLogging(void);
void  BMP581_LogData(const baro_data_t *data);

/* Globals */
extern baro_data_t bmp581_current_data;
extern bool        bmp581_logging_enabled;
extern uint32_t    bmp581_log_count;
