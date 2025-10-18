#pragma once

#include "lvgl.h"
#include "GPS_BN280/GPS_BN280.h"
#include "BMP581/BMP581.h"
//#include "BLE_DataTransmit/BLE_DataTransmit.h"
#include "SD_Card/SD_MMC.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Navigation UI Configuration
#define NAV_UI_UPDATE_INTERVAL_MS 500
#define NAV_UI_MAX_WAYPOINTS 50
#define NAV_UI_MAX_TRACK_POINTS 1000

// Navigation Modes
typedef enum {
    NAV_MODE_GPS_TRACK,
    NAV_MODE_VARIO,
    NAV_MODE_ALTITUDE,
    NAV_MODE_SENSORS,
    NAV_MODE_SETTINGS,
    NAV_MODE_LOGGING
} nav_mode_t;

// Waypoint Structure
typedef struct {
    float latitude;
    float longitude;
    char name[32];
    bool active;
} waypoint_t;

// Track Point Structure
typedef struct {
    float latitude;
    float longitude;
    float altitude;
    uint32_t timestamp;
} track_point_t;

// Navigation Data Structure
typedef struct {
    gps_data_t gps;
    baro_data_t baro;
    waypoint_t waypoints[NAV_UI_MAX_WAYPOINTS];
    track_point_t track_points[NAV_UI_MAX_TRACK_POINTS];
    uint16_t waypoint_count;
    uint16_t track_point_count;
    uint16_t current_waypoint;
    bool logging_enabled;
    bool ble_transmission_enabled;
    nav_mode_t current_mode;
} nav_ui_data_t;

// UI Objects
typedef struct {
    lv_obj_t *main_screen;
    lv_obj_t *gps_screen;
    lv_obj_t *vario_screen;
    lv_obj_t *altitude_screen;
    lv_obj_t *sensors_screen;
    lv_obj_t *settings_screen;
    lv_obj_t *logging_screen;
    
    // Dashboard elements
    lv_obj_t *gps_status_label;
    lv_obj_t *gps_coords_label;
    lv_obj_t *gps_speed_label;
    lv_obj_t *gps_satellites_label;
    lv_obj_t *baro_pressure_label;
    lv_obj_t *baro_altitude_label;
    lv_obj_t *baro_temp_label;
    lv_obj_t *ble_status_label;
    lv_obj_t *sd_status_label;
    
    // GPS Track elements
    lv_obj_t *gps_map_container;
    lv_obj_t *waypoint_list;
    lv_obj_t *track_info_label;
    lv_obj_t *distance_label;
    lv_obj_t *bearing_label;
    
    // Variometer elements
    lv_obj_t *vario_needle;
    lv_obj_t *vario_scale;
    lv_obj_t *vario_value_label;
    lv_obj_t *vario_netto_label;
    lv_obj_t *vario_compensated_label;
    lv_obj_t *vario_wind_label;
    lv_obj_t *vario_gload_label;
    lv_obj_t *vario_thermal_label;
    
    // Altitude elements
    lv_obj_t *altitude_chart;
    lv_obj_t *altitude_label;
    lv_obj_t *climb_rate_label;
    lv_obj_t *pressure_label;
    
    // Sensors elements
    lv_obj_t *imu_data_label;
    lv_obj_t *battery_label;
    lv_obj_t *rtc_label;
    lv_obj_t *system_info_label;
    
    // Settings elements
    lv_obj_t *ble_toggle;
    lv_obj_t *logging_toggle;
    lv_obj_t *transmission_interval_slider;
    lv_obj_t *sea_level_pressure_input;
    lv_obj_t *backlight_slider;
    
    // Logging elements
    lv_obj_t *log_status_label;
    lv_obj_t *log_count_label;
    lv_obj_t *log_file_label;
    lv_obj_t *log_controls_container;
} nav_ui_objects_t;

// Function Prototypes
void Navigation_UI_Init(void);
void Navigation_UI_Create(void);
void Navigation_UI_Update(void);
void Navigation_UI_Cleanup(void);

// Tab Creation Functions
void Navigation_UI_CreateGPSTrack(lv_obj_t *parent);
void Navigation_UI_CreateVario(lv_obj_t *parent);
void Navigation_UI_CreateAltitude(lv_obj_t *parent);
void Navigation_UI_CreateSensors(lv_obj_t *parent);
void Navigation_UI_CreateSettings(lv_obj_t *parent);
void Navigation_UI_CreateLogging(lv_obj_t *parent);

// Update Functions
void Navigation_UI_UpdateGPSTrack(void);
void Navigation_UI_UpdateVario(void);
void Navigation_UI_UpdateAltitude(void);
void Navigation_UI_UpdateSensors(void);
void Navigation_UI_UpdateSettings(void);
void Navigation_UI_UpdateLogging(void);

// Event Handlers
void Navigation_UI_OnSwipe(lv_event_t *e);
void Navigation_UI_OnWaypointSelected(lv_event_t *e);
void Navigation_UI_OnSettingsChanged(lv_event_t *e);
void Navigation_UI_OnLoggingToggle(lv_event_t *e);

// Utility Functions
void Navigation_UI_AddWaypoint(float lat, float lon, const char *name);
void Navigation_UI_AddTrackPoint(float lat, float lon, float alt);
void Navigation_UI_ClearTrack(void);
void Navigation_UI_SaveTrackToSD(void);
void Navigation_UI_LoadTrackFromSD(void);
float Navigation_UI_CalculateDistance(float lat1, float lon1, float lat2, float lon2);
float Navigation_UI_CalculateBearing(float lat1, float lon1, float lat2, float lon2);

// Global Variables
extern nav_ui_data_t nav_data;
extern nav_ui_objects_t nav_ui;
