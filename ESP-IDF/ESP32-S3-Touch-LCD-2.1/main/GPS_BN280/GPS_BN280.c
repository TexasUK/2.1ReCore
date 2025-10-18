#include "GPS_BN280.h"
#include "SD_Card/SD_MMC.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const char *TAG = "GPS_BN280";

// Global variables
gps_data_t gps_current_data = {0};
bool gps_logging_enabled = false;
uint32_t gps_log_count = 0;

// Private variables
static QueueHandle_t gps_queue;
static TaskHandle_t gps_task_handle = NULL;
static bool gps_initialized = false;

// NMEA sentence parsing
static bool parse_gprmc(const char *sentence, gps_data_t *data);
static bool parse_gpgga(const char *sentence, gps_data_t *data);
static float parse_coordinate(const char *coord_str, char direction);

void GPS_Init(void) {
    if (gps_initialized) return;
    
    ESP_LOGI(TAG, "Initializing GPS BN-280...");
    
    // Configure UART
    uart_config_t uart_config = {
        .baud_rate = GPS_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    
    // Install UART driver
    ESP_ERROR_CHECK(uart_driver_install(GPS_UART_NUM, GPS_BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(GPS_UART_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(GPS_UART_NUM, GPS_TX_PIN, GPS_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    
    // Create queue for GPS data
    gps_queue = xQueueCreate(10, sizeof(gps_data_t));
    
    // Initialize GPS data structure
    memset(&gps_current_data, 0, sizeof(gps_data_t));
    gps_current_data.valid = false;
    
    // Create GPS task
    xTaskCreatePinnedToCore(GPS_Task, "GPS_Task", 4096, NULL, 5, &gps_task_handle, 1);
    
    // Test UART by sending a command to GPS (some modules respond to commands)
    ESP_LOGI(TAG, "GPS: Testing UART communication...");
    const char *test_cmd = "$PMTK314,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0*28\r\n";
    uart_write_bytes(GPS_UART_NUM, test_cmd, strlen(test_cmd));
    ESP_LOGI(TAG, "GPS: Sent test command to GPS module");
    
    gps_initialized = true;
    ESP_LOGI(TAG, "GPS BN-280 initialized successfully");
}

void GPS_Task(void *parameter) {
    uint8_t data[GPS_BUF_SIZE];
    char sentence[256];
    int sentence_pos = 0;
    int data_count = 0;
    int no_data_count = 0;
    
    ESP_LOGI(TAG, "GPS task started");
    ESP_LOGI(TAG, "GPS: UART configured on GPIO %d (RX) and GPIO %d (TX)", GPS_RX_PIN, GPS_TX_PIN);
    ESP_LOGI(TAG, "GPS: Baud rate set to %d", GPS_BAUD_RATE);
    
    while (1) {
        int len = uart_read_bytes(GPS_UART_NUM, data, GPS_BUF_SIZE, portMAX_DELAY);
        
        if (len > 0) {
            data_count += len;
            no_data_count = 0;  // Reset no-data counter
            
            // Log every 100 bytes received to see if GPS is sending data
            if (data_count >= 100) {
                ESP_LOGI(TAG, "GPS: Received %d bytes total", data_count);
                data_count = 0;
            }
            
            // Log raw data for debugging (first 20 bytes)
            ESP_LOGI(TAG, "GPS: Raw data (%d bytes):", len);
            for (int j = 0; j < len && j < 20; j++) {
                printf("%02X ", data[j]);
            }
            printf("\n");
            
            for (int i = 0; i < len; i++) {
                char c = data[i];
                
                if (c == '\n' || c == '\r') {
                    if (sentence_pos > 0) {
                        sentence[sentence_pos] = '\0';
                        
                        // Log received sentences for debugging
                        ESP_LOGI(TAG, "GPS: Received sentence: %s", sentence);
                        
                        // Parse NMEA sentences
                        if (strncmp(sentence, "$GPRMC", 6) == 0) {
                            parse_gprmc(sentence, &gps_current_data);
                            ESP_LOGI(TAG, "GPS: Parsed GPRMC, valid=%d, lat=%.6f, lon=%.6f", gps_current_data.valid, gps_current_data.latitude, gps_current_data.longitude);
                        } else if (strncmp(sentence, "$GPGGA", 6) == 0) {
                            parse_gpgga(sentence, &gps_current_data);
                            ESP_LOGI(TAG, "GPS: Parsed GPGGA, valid=%d, sats=%d, fix_quality=%d, lat=%.6f, lon=%.6f", gps_current_data.valid, gps_current_data.satellites, gps_current_data.fix_quality, gps_current_data.latitude, gps_current_data.longitude);
                        } else if (strncmp(sentence, "$GNGGA", 6) == 0) {
                            parse_gpgga(sentence, &gps_current_data);
                            ESP_LOGI(TAG, "GPS: Parsed GNGGA, valid=%d, sats=%d, fix_quality=%d, lat=%.6f, lon=%.6f", gps_current_data.valid, gps_current_data.satellites, gps_current_data.fix_quality, gps_current_data.latitude, gps_current_data.longitude);
                        }
                        
                        sentence_pos = 0;
                    }
                } else if (sentence_pos < sizeof(sentence) - 1) {
                    sentence[sentence_pos++] = c;
                }
            }
        } else {
            no_data_count++;
            // Log every 10 seconds if no data received
            if (no_data_count % 100 == 0) {
                ESP_LOGW(TAG, "GPS: No data received for %d seconds", no_data_count / 10);
            }
        }
        
        // Log data if enabled
        if (gps_logging_enabled && gps_current_data.valid) {
            GPS_LogData(&gps_current_data);
        }
        
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

bool parse_gprmc(const char *sentence, gps_data_t *data) {
    char *token;
    char *sentence_copy = strdup(sentence);
    int field = 0;
    bool valid = false;
    
    token = strtok(sentence_copy, ",");
    while (token != NULL && field < 12) {
        switch (field) {
            case 1: // Time
                if (strlen(token) >= 6) {
                    snprintf(data->time_str, sizeof(data->time_str), "%.2s:%.2s:%.2s", 
                            token, token + 2, token + 4);
                }
                break;
            case 2: // Status (A=valid, V=invalid)
                valid = (token[0] == 'A');
                break;
            case 3: // Latitude
                if (strlen(token) > 0) {
                    data->latitude = parse_coordinate(token, 'N');
                }
                break;
            case 4: // Latitude direction
                if (token[0] == 'S') {
                    data->latitude = -data->latitude;
                }
                break;
            case 5: // Longitude
                if (strlen(token) > 0) {
                    data->longitude = parse_coordinate(token, 'E');
                }
                break;
            case 6: // Longitude direction
                if (token[0] == 'W') {
                    data->longitude = -data->longitude;
                }
                break;
            case 7: // Speed in knots
                if (strlen(token) > 0) {
                    data->speed = atof(token) * 1.852; // Convert knots to km/h
                }
                break;
            case 8: // Course
                if (strlen(token) > 0) {
                    data->course = atof(token);
                }
                break;
            case 9: // Date
                if (strlen(token) >= 6) {
                    snprintf(data->date_str, sizeof(data->date_str), "%.2s/%.2s/%.2s", 
                            token + 4, token + 2, token);
                }
                break;
        }
        token = strtok(NULL, ",");
        field++;
    }
    
    data->valid = valid;
    free(sentence_copy);
    return valid;
}

bool parse_gpgga(const char *sentence, gps_data_t *data) {
    char *token;
    char *sentence_copy = strdup(sentence);
    int field = 0;
    
    token = strtok(sentence_copy, ",");
    while (token != NULL && field < 15) {
        switch (field) {
            case 1: // Time
                if (strlen(token) >= 6) {
                    snprintf(data->time_str, sizeof(data->time_str), "%.2s:%.2s:%.2s", 
                            token, token + 2, token + 4);
                }
                break;
            case 2: // Latitude
                if (strlen(token) > 0) {
                    data->latitude = parse_coordinate(token, 'N');
                }
                break;
            case 3: // Latitude direction
                if (token[0] == 'S') {
                    data->latitude = -data->latitude;
                }
                break;
            case 4: // Longitude
                if (strlen(token) > 0) {
                    data->longitude = parse_coordinate(token, 'E');
                }
                break;
            case 5: // Longitude direction
                if (token[0] == 'W') {
                    data->longitude = -data->longitude;
                }
                break;
            case 6: // Fix quality
                data->fix_quality = atoi(token);
                break;
            case 7: // Number of satellites
                data->satellites = atoi(token);
                break;
            case 9: // Altitude
                if (strlen(token) > 0) {
                    data->altitude = atof(token);
                }
                break;
        }
        token = strtok(NULL, ",");
        field++;
    }
    
    // Set valid flag based on fix quality
    data->valid = (data->fix_quality > 0);
    
    free(sentence_copy);
    return data->valid;
}

float parse_coordinate(const char *coord_str, char direction) {
    if (strlen(coord_str) < 4) return 0.0;
    
    // Find decimal point
    char *decimal_pos = strchr(coord_str, '.');
    if (!decimal_pos) return 0.0;
    
    // Extract degrees and minutes
    int degrees = atoi(coord_str);
    float minutes = atof(decimal_pos - 2);
    
    // Convert to decimal degrees
    return degrees + (minutes / 60.0);
}

bool GPS_GetData(gps_data_t *data) {
    if (!gps_initialized || !data) return false;
    
    *data = gps_current_data;
    return data->valid;
}

gps_status_t GPS_GetStatus(void) {
    if (!gps_initialized) return GPS_STATUS_NO_FIX;
    
    if (gps_current_data.fix_quality == 0) return GPS_STATUS_NO_FIX;
    if (gps_current_data.fix_quality == 1) return GPS_STATUS_3D_FIX;
    if (gps_current_data.fix_quality == 2) return GPS_STATUS_DGPS_FIX;
    
    return GPS_STATUS_NO_FIX;
}

void GPS_StartLogging(void) {
    gps_logging_enabled = true;
    gps_log_count = 0;
    ESP_LOGI(TAG, "GPS logging started");
}

void GPS_StopLogging(void) {
    gps_logging_enabled = false;
    ESP_LOGI(TAG, "GPS logging stopped. Total logs: %u", gps_log_count);
}

void GPS_LogData(const gps_data_t *data) {
    if (!data || !data->valid) return;
    
    char log_entry[256];
    snprintf(log_entry, sizeof(log_entry), 
             "%s,%s,%.6f,%.6f,%.2f,%.2f,%.1f,%d,%d\n",
             data->date_str, data->time_str, data->latitude, data->longitude,
             data->altitude, data->speed, data->course, data->satellites, data->fix_quality);
    
    // Write to SD card
    char filename[32];
    snprintf(filename, sizeof(filename), "/sdcard/gps_track_%lu.csv", gps_log_count / 1000);
    
    FILE *file = fopen(filename, "a");
    if (file) {
        if (gps_log_count % 1000 == 0) {
            fprintf(file, "Date,Time,Latitude,Longitude,Altitude,Speed,Course,Satellites,FixQuality\n");
        }
        fprintf(file, "%s", log_entry);
        fclose(file);
        gps_log_count++;
    }
}

float GPS_CalculateDistance(float lat1, float lon1, float lat2, float lon2) {
    const float R = 6371000; // Earth's radius in meters
    float dlat = (lat2 - lat1) * M_PI / 180.0;
    float dlon = (lon2 - lon1) * M_PI / 180.0;
    float a = sin(dlat/2) * sin(dlat/2) + cos(lat1 * M_PI / 180.0) * cos(lat2 * M_PI / 180.0) * sin(dlon/2) * sin(dlon/2);
    float c = 2 * atan2(sqrt(a), sqrt(1-a));
    return R * c;
}

float GPS_CalculateBearing(float lat1, float lon1, float lat2, float lon2) {
    float dlon = (lon2 - lon1) * M_PI / 180.0;
    float lat1_rad = lat1 * M_PI / 180.0;
    float lat2_rad = lat2 * M_PI / 180.0;
    
    float y = sin(dlon) * cos(lat2_rad);
    float x = cos(lat1_rad) * sin(lat2_rad) - sin(lat1_rad) * cos(lat2_rad) * cos(dlon);
    
    float bearing = atan2(y, x) * 180.0 / M_PI;
    return fmod(bearing + 360.0, 360.0);
}
