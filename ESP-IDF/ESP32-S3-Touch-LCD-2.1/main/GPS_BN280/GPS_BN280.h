#pragma once

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "string.h"
#include "math.h"

// GPS Configuration
#define GPS_UART_NUM UART_NUM_1
#define GPS_TX_PIN 43
#define GPS_RX_PIN 44
#define GPS_BAUD_RATE 9600
#define GPS_BUF_SIZE 1024

// GPS Data Structure
typedef struct {
    float latitude;         // Latitude in decimal degrees
    float longitude;        // Longitude in decimal degrees
    float altitude;         // Altitude in meters
    float speed;           // Speed in km/h
    float course;          // Course in degrees
    uint8_t satellites;    // Number of satellites
    uint8_t fix_quality;   // Fix quality (0=invalid, 1=GPS fix, 2=DGPS fix)
    bool valid;            // Data validity flag
    char time_str[12];     // Time string (HH:MM:SS)
    char date_str[12];     // Date string (DD/MM/YY)
} gps_data_t;

// GPS Status
typedef enum {
    GPS_STATUS_NO_FIX,
    GPS_STATUS_2D_FIX,
    GPS_STATUS_3D_FIX,
    GPS_STATUS_DGPS_FIX
} gps_status_t;

// Function Prototypes
void GPS_Init(void);
void GPS_Task(void *parameter);
bool GPS_GetData(gps_data_t *data);
gps_status_t GPS_GetStatus(void);
void GPS_StartLogging(void);
void GPS_StopLogging(void);
void GPS_LogData(const gps_data_t *data);
float GPS_CalculateDistance(float lat1, float lon1, float lat2, float lon2);
float GPS_CalculateBearing(float lat1, float lon1, float lat2, float lon2);

// Global Variables
extern gps_data_t gps_current_data;
extern bool gps_logging_enabled;
extern uint32_t gps_log_count;

