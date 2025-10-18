#include "BMP581.h"
#include "SD_Card/SD_MMC.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "BMP581";

/* Globals */
baro_data_t bmp581_current_data = {0};
bool        bmp581_logging_enabled = false;
uint32_t    bmp581_log_count = 0;

/* Internal state */
static bool  s_initialized = false;
static float s_sea_level_pa = 101325.0f;

/* ---- low-level helpers ---- */
static inline bool reg_write(uint8_t reg, uint8_t val) {
    esp_err_t err = I2C_Write(BMP581_I2C_ADDR, reg, &val, 1);
    if (err != ESP_OK) ESP_LOGE(TAG, "I2C write 0x%02X<-0x%02X failed: %s", reg, val, esp_err_to_name(err));
    return err == ESP_OK;
}

static inline bool reg_read(uint8_t reg, uint8_t *val) {
    esp_err_t err = I2C_Read(BMP581_I2C_ADDR, reg, val, 1);
    if (err != ESP_OK) ESP_LOGE(TAG, "I2C read 0x%02X failed: %s", reg, esp_err_to_name(err));
    return err == ESP_OK;
}

static inline bool burst_read(uint8_t start_reg, uint8_t *buf, uint8_t len) {
    esp_err_t err = I2C_Read(BMP581_I2C_ADDR, start_reg, buf, len);
    if (err != ESP_OK) ESP_LOGE(TAG, "I2C burst read 0x%02X len %u failed: %s", start_reg, (unsigned)len, esp_err_to_name(err));
    return err == ESP_OK;
}

/* ---- Public API ---- */

bool BMP581_IsConnected(void) {
    uint8_t id = 0;
    if (!reg_read(BMP581_REG_CHIP_ID, &id)) return false;
    if (id != 0x50) {
        ESP_LOGW(TAG, "CHIP_ID=0x%02X (expected 0x50). Continuing anyway.", id);
    }
    return id != 0x00;
}

void BMP581_Init(void) {
    if (s_initialized) return;

    ESP_LOGI(TAG, "Initializing BMP581 @0x%02X", BMP581_I2C_ADDR);

    if (!BMP581_IsConnected()) {
        ESP_LOGE(TAG, "BMP581 not detected");
        return;
    }

    /* Soft reset (may not ACK; ignore result) */
    (void)reg_write(BMP581_REG_CMD, BMP581_CMD_SOFT_RESET);
    vTaskDelay(pdMS_TO_TICKS(4));    // >=2ms

    /* Enable pressure and set modest oversampling for T and P (8x) */
    uint8_t osr_cfg = (uint8_t)(BMP581_PRESS_EN | BMP581_OSR_T(BMP581_OSR_8X) | BMP581_OSR_P(BMP581_OSR_8X));
    if (!reg_write(BMP581_REG_OSR_CONFIG, osr_cfg)) {
        ESP_LOGE(TAG, "OSR_CONFIG write failed");
        return;
    }

    /* NORMAL power mode; keep ODR code at reset default (0x70 on many revs) */
    uint8_t odr_cfg = 0x70 | BMP581_PWR_MODE_NORMAL;
    if (!reg_write(BMP581_REG_ODR_CONFIG, odr_cfg)) {
        ESP_LOGE(TAG, "ODR_CONFIG write failed");
        return;
    }

    memset(&bmp581_current_data, 0, sizeof(bmp581_current_data));
    bmp581_current_data.sea_level_pressure = s_sea_level_pa;

    s_initialized = true;
    ESP_LOGI(TAG, "BMP581 init OK (OSR_CONFIG=0x%02X, ODR_CONFIG=0x%02X)", osr_cfg, odr_cfg);
}

bool BMP581_ReadData(baro_data_t *out) {
    if (!s_initialized || !out) return false;

    /* Read TEMP_XLSB..TEMP_MSB and PRESS_XLSB..PRESS_MSB in one shot.
       Start at 0x1D; the device shadows coherently. */
    uint8_t raw[6];
    if (!burst_read(BMP581_REG_TEMP_XLSB, raw, sizeof(raw))) return false;

    uint32_t t_u24 = ((uint32_t)raw[2] << 16) | ((uint32_t)raw[1] << 8) | raw[0];  // MSB:LSB:XLSB
    uint32_t p_u24 = ((uint32_t)raw[5] << 16) | ((uint32_t)raw[4] << 8) | raw[3];

    /* Datasheet scaling:
       T[°C] = u24 / 2^16
       p[Pa] = u24 / 2^6
    */
    float T = (float)t_u24 / 65536.0f;
    float P = (float)p_u24 / 64.0f;

    out->temperature       = T;
    out->pressure          = P;
    out->sea_level_pressure= s_sea_level_pa;
    out->altitude          = BMP581_CalculateAltitude(P, s_sea_level_pa);
    out->valid             = (P > 1000.0f && P < 125000.0f);  // crude sanity
    out->timestamp         = xTaskGetTickCount() * portTICK_PERIOD_MS;

    bmp581_current_data = *out;

    ESP_LOGI(TAG, "BMP581: P=%.2f Pa  T=%.2f C  Alt=%.2f m  valid=%d",
             out->pressure, out->temperature, out->altitude, out->valid);

    return out->valid;
}

void BMP581_SetSeaLevelPressure(float pressure) {
    s_sea_level_pa = pressure;
    bmp581_current_data.sea_level_pressure = pressure;
}

float BMP581_CalculateAltitude(float pressure, float sea_level_pressure) {
    if (pressure <= 0.0f || sea_level_pressure <= 0.0f) return NAN;
    /* ISA barometric formula (simple): h = 44330 * (1 - (P/SLP)^(1/5.255)) */
    return 44330.0f * (1.0f - powf(pressure / sea_level_pressure, 0.1902949572f));
}

/* ----- optional logging (compatibility with your app) ----- */
void BMP581_StartLogging(void) {
    bmp581_logging_enabled = true;
    bmp581_log_count = 0;
    ESP_LOGI(TAG, "BMP581 logging started");
}

void BMP581_StopLogging(void) {
    bmp581_logging_enabled = false;
    ESP_LOGI(TAG, "BMP581 logging stopped. Total logs: %u", (unsigned)bmp581_log_count);
}

void BMP581_LogData(const baro_data_t *d) {
    if (!bmp581_logging_enabled || !d || !d->valid) return;

    char filename[48];
    snprintf(filename, sizeof(filename), "/sdcard/baro_data_%lu.csv", bmp581_log_count / 1000);

    FILE *f = fopen(filename, "a");
    if (!f) return;

    if (bmp581_log_count % 1000 == 0) {
        fprintf(f, "Timestamp,Pressure(Pa),Temperature(C),Altitude(m),SeaLevelPressure(Pa)\n");
    }
    fprintf(f, "%lu,%.2f,%.2f,%.2f,%.2f\n",
            (unsigned long)d->timestamp, d->pressure, d->temperature, d->altitude, d->sea_level_pressure);
    fclose(f);
    bmp581_log_count++;
}
