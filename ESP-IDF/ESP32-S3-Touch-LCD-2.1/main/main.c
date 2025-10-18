#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "I2C_Driver/I2C_Driver.h"
#include "PCF85063/PCF85063.h"
#include "QMI8658/QMI8658.h"

#include "LCD_Driver/ST7701S.h"
#include "Touch_Driver/CST820.h"
#include "SD_Card/SD_MMC.h"
#include "LVGL_Driver/LVGL_Driver.h"

#include "Navigation_UI/Navigation_UI.h"
#include "BMP581/BMP581.h"

// Optional: declare if you kept the scanner helper
extern void I2C_ScanOnce(void);

static const char *TAG = "APP";

static void Driver_Loop(void *parameter)
{
    while (1) {
        // lightweight periodic drivers
        QMI8658_Loop();
        RTC_Loop();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    vTaskDelete(NULL);
}

static void Driver_Init(void)
{
    // I2C + quick bus scan (nice sanity check)
    I2C_Init();
#ifdef I2C_ScanOnce
    I2C_ScanOnce();
#endif

    // Basics
    PCF85063_Init();         // RTC
    QMI8658_Init();          // IMU
    // EXIO_Init();          // If you use the IO expander, uncomment

    // Peripherals
    LCD_Init();
    Touch_Init();
    SD_Init();

    // LVGL
    LVGL_Init();

    // BMP581 (baro)
    BMP581_Init();

    // Kick a background driver loop (low prio)
    xTaskCreatePinnedToCore(
        Driver_Loop,
        "DriverLoop",
        4096,
        NULL,
        3,
        NULL,
        0
    );
}

void app_main(void)
{
    ESP_LOGI(TAG, "Booting…");

    Driver_Init();

    // UI
    ESP_LOGI(TAG, "Starting Navigation UI…");
    Navigation_UI_Init();
    Navigation_UI_Create();
    ESP_LOGI(TAG, "UI ready.");

    // LVGL pump — make sure lv_tick is driven elsewhere (LVGL_Driver)
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10));
        lv_timer_handler();
    }
}
