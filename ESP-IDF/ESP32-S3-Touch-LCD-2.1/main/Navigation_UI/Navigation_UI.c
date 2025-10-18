// Navigation_UI.c — centered chevron, fixed markers/ticks (local vs screen coords), smooth demo

#include "Navigation_UI.h"
#include "QMI8658/QMI8658.h"
#include "PCF85063/PCF85063.h"
//#include "BAT_Driver/BAT_Driver.h"
#include "LVGL_Driver/LVGL_Driver.h"
#include "lvgl.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include "esp_timer.h" // smooth timing

// ─────────────────────────────────────────────────────────────────────────────
// Forward declarations (private)
static void create_vario_widgets(lv_obj_t *parent);
static void create_vario_scale_markers(lv_obj_t *parent);
static void update_vario_display(void);
static float varioAngleDeg(float v);
static void drawRadialAt(lv_obj_t *parent, float aDeg, int thickness);

static void nav_update_timer_cb(lv_timer_t *timer);
static void create_gps_widgets(lv_obj_t *parent);
static void create_altitude_widgets(lv_obj_t *parent);
static void create_sensors_widgets(lv_obj_t *parent);
static void create_settings_widgets(lv_obj_t *parent);
static void create_logging_widgets(lv_obj_t *parent);
static void update_gps_display(void);
static void update_baro_display(void);
static void update_ble_display(void);
static void update_sd_display(void);
static void draw_gps_map(void);
static void update_altitude_chart(void);
static void set_bold_text(lv_obj_t *label);

// Public toggles
void Navigation_UI_VarioDemoEnable(bool enable);
bool Navigation_UI_VarioDemoIsEnabled(void);

// ─────────────────────────────────────────────────────────────────────────────
// Logging tag
static const char *TAG = "Navigation_UI";

// ─────────────────────────────────────────────────────────────────────────────
// Variometer angle calculation (non-linear mapping). 0 m/s → 270° (9 o'clock)
static float varioAngleDeg(float v) {
    const float VARIO_MAX = 10.0f;
    const float VARIO_GAM = 0.5f;  // inverse-ish gamma for faster near-zero
    if (v >  VARIO_MAX) v =  VARIO_MAX;
    if (v < -VARIO_MAX) v = -VARIO_MAX;
    const float s = (v >= 0) ? +1.0f : -1.0f;
    const float t = powf(fabsf(v) / VARIO_MAX, VARIO_GAM);
    const float d = 90.0f * t;
    return 270.0f + s * d;
}

// ─────────────────────────────────────────────────────────────────────────────
// Globals
nav_ui_data_t    nav_data = {0};
nav_ui_objects_t nav_ui   = {0};
static lv_timer_t *nav_update_timer = NULL;

static bool  s_vario_demo_enabled = false; // smooth sine demo enable
static float s_vario_filtered     = 0.0f;  // EMA smoothing for display

static lv_chart_series_t *s_altitude_series = NULL; // altitude chart series

// ─────────────────────────────────────────────────────────────────────────────
// Center/radius helpers
// SCREEN space (absolute) — for custom draw handlers (chevron polygon)
static inline void vario_get_center_screen(lv_coord_t *cx, lv_coord_t *cy) {
    lv_area_t a; lv_obj_get_coords(nav_ui.vario_scale, &a);
    *cx = (lv_coord_t)((a.x1 + a.x2) / 2);
    *cy = (lv_coord_t)((a.y1 + a.y2) / 2);
}

// LOCAL (parent-relative) — for placing LVGL child objects (labels, ticks, line “pixels”)
static inline void vario_get_center_local(lv_coord_t *cx, lv_coord_t *cy) {
    lv_coord_t x = lv_obj_get_x(nav_ui.vario_scale);
    lv_coord_t y = lv_obj_get_y(nav_ui.vario_scale);
    *cx = x + lv_obj_get_width(nav_ui.vario_scale)  / 2;
    *cy = y + lv_obj_get_height(nav_ui.vario_scale) / 2;
}

// Radii derived from the arc instance
static inline int vario_outer_radius(void) {
    return lv_obj_get_width(nav_ui.vario_scale) / 2;
}
static inline int vario_band_width(void) {
    int bw = lv_obj_get_style_arc_width(nav_ui.vario_scale, LV_PART_MAIN);
    return (bw > 0) ? bw : 80;
}
static inline int vario_inner_radius(void) {
    return vario_outer_radius() - vario_band_width();
}

// ─────────────────────────────────────────────────────────────────────────────
// Lightweight chevron (no canvas), drawn in LVGL draw pass
// Base anchored on inner edge; tip inside band; 0 m/s at 9 o'clock.
static lv_obj_t *s_vario_chevron     = NULL;
static float     s_chevron_angle_deg = 270.0f; // 0 m/s

// Geometry controls (tweak to taste)
#define CHEVRON_BASE_WIDTH_DEG 14.0f // base angular width (deg)
#define CHEVRON_DEPTH_PX       24    // tip distance outward from base (px)

static void chevron_draw_event(lv_event_t * e);

static lv_obj_t * chevron_create(lv_obj_t * parent)
{
    if (s_vario_chevron) return s_vario_chevron;

    s_vario_chevron = lv_obj_create(parent);
    lv_obj_remove_style_all(s_vario_chevron);
    lv_obj_set_size(s_vario_chevron, 480, 480);
    lv_obj_center(s_vario_chevron);
    lv_obj_add_flag(s_vario_chevron, LV_OBJ_FLAG_IGNORE_LAYOUT);
    lv_obj_add_flag(s_vario_chevron, LV_OBJ_FLAG_OVERFLOW_VISIBLE);
    lv_obj_clear_flag(s_vario_chevron, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_vario_chevron, chevron_draw_event, LV_EVENT_DRAW_MAIN, NULL);
    return s_vario_chevron;
}

static void chevron_update(float vario_value)
{
    s_chevron_angle_deg = varioAngleDeg(vario_value);

    // Sign -> color
    lv_color_t col = (vario_value >= 0) ? lv_color_hex(0x00FF00) : lv_color_hex(0xFF0000);
    lv_obj_set_style_bg_color(s_vario_chevron, col, 0);

    lv_obj_invalidate(s_vario_chevron);
}

static void chevron_draw_event(lv_event_t * e)
{
    lv_obj_t * obj = lv_event_get_target(e);
    lv_draw_ctx_t * draw_ctx = lv_event_get_draw_ctx(e);

    // Color set by chevron_update()
    lv_color_t col = lv_obj_get_style_bg_color(obj, 0);

    // Geometry from arc
    const int inner_r = vario_inner_radius();

    // SCREEN center for draw_ctx polygon
    lv_coord_t CX, CY;
    vario_get_center_screen(&CX, &CY);

    // Angles (subtract 90° to map 0°=3 o'clock to LVGL screen coords)
    const float mid_deg = s_chevron_angle_deg;
    const float half    = CHEVRON_BASE_WIDTH_DEG * 0.5f;
    const float a0      = (mid_deg - half - 90.0f) * (float)M_PI / 180.0f; // base left
    const float a1      = (mid_deg + half - 90.0f) * (float)M_PI / 180.0f; // base right
    const float amid    = (mid_deg - 90.0f)       * (float)M_PI / 180.0f;   // tip dir

    // Base at inner edge; tip inside band
    lv_point_t p0 = { .x = CX + (lv_coord_t)lroundf(inner_r * cosf(a0)),
                      .y = CY + (lv_coord_t)lroundf(inner_r * sinf(a0)) };
    lv_point_t p1 = { .x = CX + (lv_coord_t)lroundf(inner_r * cosf(a1)),
                      .y = CY + (lv_coord_t)lroundf(inner_r * sinf(a1)) };
    lv_point_t tip= { .x = CX + (lv_coord_t)lroundf((inner_r + CHEVRON_DEPTH_PX) * cosf(amid)),
                      .y = CY + (lv_coord_t)lroundf((inner_r + CHEVRON_DEPTH_PX) * sinf(amid)) };

    lv_point_t pts[3] = { p0, p1, tip };

    lv_draw_rect_dsc_t fill_dsc; lv_draw_rect_dsc_init(&fill_dsc);
    fill_dsc.bg_color   = col;
    fill_dsc.bg_opa     = LV_OPA_COVER;
    fill_dsc.border_opa = LV_OPA_TRANSP;

    // Needs LV_DRAW_COMPLEX=1 in lv_conf.h
    lv_draw_polygon(draw_ctx, &fill_dsc, pts, 3);
}

// ─────────────────────────────────────────────────────────────────────────────
// UI lifecycle
void Navigation_UI_Init(void) {
    ESP_LOGI(TAG, "Initializing Navigation UI...");

    memset(&nav_data, 0, sizeof(nav_ui_data_t));
    nav_data.current_mode = NAV_MODE_GPS_TRACK;  // Start with GPS tab
    nav_data.logging_enabled = false;
    nav_data.ble_transmission_enabled = false;

    memset(&nav_ui, 0, sizeof(nav_ui_objects_t));

    ESP_LOGI(TAG, "Navigation UI initialized");
}

void Navigation_UI_Create(void) {
    ESP_LOGI(TAG, "Creating Navigation UI...");

    // Main screen (circular)
    nav_ui.main_screen = lv_obj_create(NULL);
    lv_obj_set_size(nav_ui.main_screen, 480, 480);
    lv_obj_center(nav_ui.main_screen);
    lv_obj_set_style_radius(nav_ui.main_screen, 240, 0);
    lv_obj_set_style_clip_corner(nav_ui.main_screen, true, 0);

    // GPS
    nav_ui.gps_screen = lv_obj_create(nav_ui.main_screen);
    lv_obj_set_size(nav_ui.gps_screen, 480, 480);
    lv_obj_center(nav_ui.gps_screen);
    lv_obj_set_style_radius(nav_ui.gps_screen, 240, 0);
    lv_obj_set_style_clip_corner(nav_ui.gps_screen, true, 0);
    Navigation_UI_CreateGPSTrack(nav_ui.gps_screen);

    // Vario
    nav_ui.vario_screen = lv_obj_create(nav_ui.main_screen);
    lv_obj_set_size(nav_ui.vario_screen, 480, 480);
    lv_obj_center(nav_ui.vario_screen);
    lv_obj_set_style_radius(nav_ui.vario_screen, 240, 0);
    lv_obj_set_style_clip_corner(nav_ui.vario_screen, true, 0);
    Navigation_UI_CreateVario(nav_ui.vario_screen);

    // Altitude
    nav_ui.altitude_screen = lv_obj_create(nav_ui.main_screen);
    lv_obj_set_size(nav_ui.altitude_screen, 480, 480);
    lv_obj_center(nav_ui.altitude_screen);
    lv_obj_set_style_radius(nav_ui.altitude_screen, 240, 0);
    lv_obj_set_style_clip_corner(nav_ui.altitude_screen, true, 0);
    Navigation_UI_CreateAltitude(nav_ui.altitude_screen);

    // Sensors
    nav_ui.sensors_screen = lv_obj_create(nav_ui.main_screen);
    lv_obj_set_size(nav_ui.sensors_screen, 480, 480);
    lv_obj_center(nav_ui.sensors_screen);
    lv_obj_set_style_radius(nav_ui.sensors_screen, 240, 0);
    lv_obj_set_style_clip_corner(nav_ui.sensors_screen, true, 0);
    Navigation_UI_CreateSensors(nav_ui.sensors_screen);

    // Settings
    nav_ui.settings_screen = lv_obj_create(nav_ui.main_screen);
    lv_obj_set_size(nav_ui.settings_screen, 480, 480);
    lv_obj_center(nav_ui.settings_screen);
    lv_obj_set_style_radius(nav_ui.settings_screen, 240, 0);
    lv_obj_set_style_clip_corner(nav_ui.settings_screen, true, 0);
    Navigation_UI_CreateSettings(nav_ui.settings_screen);

    // Logging
    nav_ui.logging_screen = lv_obj_create(nav_ui.main_screen);
    lv_obj_set_size(nav_ui.logging_screen, 480, 480);
    lv_obj_center(nav_ui.logging_screen);
    lv_obj_set_style_radius(nav_ui.logging_screen, 240, 0);
    lv_obj_set_style_clip_corner(nav_ui.logging_screen, true, 0);
    Navigation_UI_CreateLogging(nav_ui.logging_screen);

    // Hide all but GPS initially
    lv_obj_add_flag(nav_ui.vario_screen,    LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(nav_ui.altitude_screen, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(nav_ui.sensors_screen,  LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(nav_ui.settings_screen, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(nav_ui.logging_screen,  LV_OBJ_FLAG_HIDDEN);

    // Swipe handling
    lv_obj_add_event_cb(nav_ui.main_screen, Navigation_UI_OnSwipe, LV_EVENT_GESTURE, NULL);
    lv_obj_clear_flag(nav_ui.main_screen, LV_OBJ_FLAG_GESTURE_BUBBLE);

    // Update timer (~30 FPS so animations look smooth)
    nav_update_timer = lv_timer_create(nav_update_timer_cb, 33 /*ms*/, NULL);

    // Load screen
    lv_scr_load(nav_ui.main_screen);

    // Enable demo sweep so you can see the chevron move
    Navigation_UI_VarioDemoEnable(true);

    ESP_LOGI(TAG, "Navigation UI created (6 swipeable screens)");
}

void Navigation_UI_CreateGPSTrack(lv_obj_t *parent) { create_gps_widgets(parent); }
void Navigation_UI_CreateVario(lv_obj_t *parent)    { create_vario_widgets(parent); }
void Navigation_UI_CreateAltitude(lv_obj_t *parent) { create_altitude_widgets(parent); }
void Navigation_UI_CreateSensors(lv_obj_t *parent)  { create_sensors_widgets(parent); }
void Navigation_UI_CreateSettings(lv_obj_t *parent) { create_settings_widgets(parent); }
void Navigation_UI_CreateLogging(lv_obj_t *parent)  { create_logging_widgets(parent); }

// ─────────────────────────────────────────────────────────────────────────────
// GPS screen widgets
static void create_gps_widgets(lv_obj_t *parent) {
    lv_obj_t *container = lv_obj_create(parent);
    lv_obj_set_size(container, 420, 420);
    lv_obj_center(container);
    lv_obj_set_style_pad_all(container, 20, 0);

    nav_ui.gps_status_label = lv_label_create(container);
    lv_label_set_text(nav_ui.gps_status_label, "No Fix");
    lv_obj_align(nav_ui.gps_status_label, LV_ALIGN_TOP_MID, 0, 5);
    lv_obj_set_style_text_color(nav_ui.gps_status_label, lv_color_hex(0xFF0000), 0);
    set_bold_text(nav_ui.gps_status_label);

    nav_ui.gps_coords_label = lv_label_create(container);
    lv_label_set_text(nav_ui.gps_coords_label, "Lat: --.------\nLon: --.------");
    lv_obj_align(nav_ui.gps_coords_label, LV_ALIGN_TOP_MID, 0, 30);
    set_bold_text(nav_ui.gps_coords_label);

    nav_ui.gps_speed_label = lv_label_create(container);
    lv_label_set_text(nav_ui.gps_speed_label, "Speed: -- km/h");
    lv_obj_align(nav_ui.gps_speed_label, LV_ALIGN_TOP_MID, 0, 60);
    set_bold_text(nav_ui.gps_speed_label);

    nav_ui.gps_satellites_label = lv_label_create(container);
    lv_label_set_text(nav_ui.gps_satellites_label, "Sats: --");
    lv_obj_align(nav_ui.gps_satellites_label, LV_ALIGN_TOP_MID, 0, 85);
    set_bold_text(nav_ui.gps_satellites_label);

    nav_ui.gps_map_container = lv_obj_create(container);
    lv_obj_set_size(nav_ui.gps_map_container, 350, 200);
    lv_obj_align(nav_ui.gps_map_container, LV_ALIGN_CENTER, 0, 20);
    lv_obj_set_style_radius(nav_ui.gps_map_container, 20, 0);
    lv_obj_set_style_border_width(nav_ui.gps_map_container, 2, 0);

    nav_ui.track_info_label = lv_label_create(container);
    lv_label_set_text(nav_ui.track_info_label, "Track Points: 0\nDistance: 0.0 km");
    lv_obj_align(nav_ui.track_info_label, LV_ALIGN_CENTER, 0, 140);
    set_bold_text(nav_ui.track_info_label);

    nav_ui.waypoint_list = lv_list_create(container);
    lv_obj_set_size(nav_ui.waypoint_list, 350, 40);
    lv_obj_align(nav_ui.waypoint_list, LV_ALIGN_BOTTOM_MID, 0, -70);

    nav_ui.distance_label = lv_label_create(container);
    lv_label_set_text(nav_ui.distance_label, "To Waypoint: -- km");
    lv_obj_align(nav_ui.distance_label, LV_ALIGN_BOTTOM_MID, 0, -40);
    set_bold_text(nav_ui.distance_label);

    nav_ui.bearing_label = lv_label_create(container);
    lv_label_set_text(nav_ui.bearing_label, "Bearing: --°");
    lv_obj_align(nav_ui.bearing_label, LV_ALIGN_BOTTOM_MID, 0, -15);
    set_bold_text(nav_ui.bearing_label);
}

// ─────────────────────────────────────────────────────────────────────────────
static void create_vario_widgets(lv_obj_t *parent) {
    // Black background
    lv_obj_set_style_bg_color(parent, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(parent, LV_OPA_COVER, 0);

    // 1) White band (arc) — create first
    nav_ui.vario_scale = lv_arc_create(parent);
    lv_obj_set_size(nav_ui.vario_scale, 480, 480);
    lv_obj_center(nav_ui.vario_scale);
    lv_arc_set_bg_angles(nav_ui.vario_scale, 90, 270);                // left semicircle
    lv_arc_set_angles(nav_ui.vario_scale, 90, 90);
    lv_obj_set_style_arc_width(nav_ui.vario_scale, 80, LV_PART_MAIN); // 80px band
    lv_obj_set_style_arc_width(nav_ui.vario_scale, 0,  LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(nav_ui.vario_scale, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_set_style_arc_rounded(nav_ui.vario_scale, true, LV_PART_MAIN);

    // Optional red line needle (child object)
    nav_ui.vario_needle = lv_line_create(parent);
    lv_obj_set_style_line_width(nav_ui.vario_needle, 4, 0);
    lv_obj_set_style_line_color(nav_ui.vario_needle, lv_color_hex(0xFF0000), 0);
    lv_obj_set_style_line_rounded(nav_ui.vario_needle, true, 0);

    // Center labels
    nav_ui.vario_value_label = lv_label_create(parent);
    lv_label_set_text(nav_ui.vario_value_label, "0.0 m/s");
    lv_obj_align(nav_ui.vario_value_label, LV_ALIGN_CENTER, 0, -60);
    lv_obj_set_style_text_font(nav_ui.vario_value_label, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(nav_ui.vario_value_label, lv_color_hex(0xFFFFFF), 0);

    nav_ui.vario_netto_label = lv_label_create(parent);
    lv_label_set_text(nav_ui.vario_netto_label, "Netto: 0.0");
    lv_obj_align(nav_ui.vario_netto_label, LV_ALIGN_CENTER, 0, -30);
    lv_obj_set_style_text_color(nav_ui.vario_netto_label, lv_color_hex(0xFFFFFF), 0);
    set_bold_text(nav_ui.vario_netto_label);

    nav_ui.vario_compensated_label = lv_label_create(parent);
    lv_label_set_text(nav_ui.vario_compensated_label, "Comp: 0.0");
    lv_obj_align(nav_ui.vario_compensated_label, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_style_text_color(nav_ui.vario_compensated_label, lv_color_hex(0xFFFFFF), 0);
    set_bold_text(nav_ui.vario_compensated_label);

    nav_ui.vario_wind_label = lv_label_create(parent);
    lv_label_set_text(nav_ui.vario_wind_label, "Wind: -- kts");
    lv_obj_align(nav_ui.vario_wind_label, LV_ALIGN_CENTER, 0, 30);
    lv_obj_set_style_text_color(nav_ui.vario_wind_label, lv_color_hex(0xFFFFFF), 0);
    set_bold_text(nav_ui.vario_wind_label);

    nav_ui.vario_gload_label = lv_label_create(parent);
    lv_label_set_text(nav_ui.vario_gload_label, "G: 1.0");
    lv_obj_align(nav_ui.vario_gload_label, LV_ALIGN_CENTER, 0, 60);
    lv_obj_set_style_text_color(nav_ui.vario_gload_label, lv_color_hex(0xFFFFFF), 0);
    set_bold_text(nav_ui.vario_gload_label);

    nav_ui.vario_thermal_label = lv_label_create(parent);
    lv_label_set_text(nav_ui.vario_thermal_label, "Thermal: --");
    lv_obj_align(nav_ui.vario_thermal_label, LV_ALIGN_CENTER, 0, 90);
    lv_obj_set_style_text_color(nav_ui.vario_thermal_label, lv_color_hex(0xFFFFFF), 0);
    set_bold_text(nav_ui.vario_thermal_label);

    // 2) Chevron host — create BEFORE markers so chevron sits below ticks/labels
    chevron_create(parent);
    // Make sure only the polygon draws (no filled rect background)
    lv_obj_set_style_bg_opa(s_vario_chevron, LV_OPA_TRANSP, 0);

    // 3) Scale markers/labels — create LAST so they are on top of chevron
    create_vario_scale_markers(parent);
}


// ─────────────────────────────────────────────────────────────────────────────
static void create_altitude_widgets(lv_obj_t *parent) {
    lv_obj_t *container = lv_obj_create(parent);
    lv_obj_set_size(container, 420, 420);
    lv_obj_center(container);
    lv_obj_set_style_pad_all(container, 20, 0);

    nav_ui.altitude_label = lv_label_create(container);
    lv_label_set_text(nav_ui.altitude_label, "Altitude: -- m");
    lv_obj_align(nav_ui.altitude_label, LV_ALIGN_TOP_MID, 0, 10);
    set_bold_text(nav_ui.altitude_label);

    nav_ui.altitude_chart = lv_chart_create(container);
    lv_obj_set_size(nav_ui.altitude_chart, 350, 250);
    lv_obj_align(nav_ui.altitude_chart, LV_ALIGN_CENTER, 0, 20);
    lv_obj_set_style_radius(nav_ui.altitude_chart, 20, 0);
    lv_chart_set_type(nav_ui.altitude_chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(nav_ui.altitude_chart, 50);
    lv_chart_set_range(nav_ui.altitude_chart, LV_CHART_AXIS_PRIMARY_Y, 0, 1000);
    s_altitude_series = lv_chart_add_series(nav_ui.altitude_chart, lv_color_hex(0xFFFFFF), LV_CHART_AXIS_PRIMARY_Y);

    nav_ui.climb_rate_label = lv_label_create(container);
    lv_label_set_text(nav_ui.climb_rate_label, "Climb Rate: -- m/s");
    lv_obj_align(nav_ui.climb_rate_label, LV_ALIGN_BOTTOM_MID, 0, -60);
    set_bold_text(nav_ui.climb_rate_label);

    nav_ui.pressure_label = lv_label_create(container);
    lv_label_set_text(nav_ui.pressure_label, "Pressure: ---- Pa");
    lv_obj_align(nav_ui.pressure_label, LV_ALIGN_BOTTOM_MID, 0, -30);
    set_bold_text(nav_ui.pressure_label);
}

static void create_sensors_widgets(lv_obj_t *parent) {
    lv_obj_t *container = lv_obj_create(parent);
    lv_obj_set_size(container, 420, 420);
    lv_obj_center(container);
    lv_obj_set_style_pad_all(container, 20, 0);

    lv_obj_t *imu_section = lv_obj_create(container);
    lv_obj_set_size(imu_section, 180, 85);
    lv_obj_set_style_radius(imu_section, 15, 0);
    lv_obj_set_style_pad_all(imu_section, 8, 0);
    lv_obj_align(imu_section, LV_ALIGN_TOP_MID, 0, 20);

    nav_ui.imu_data_label = lv_label_create(imu_section);
    lv_label_set_text(nav_ui.imu_data_label, "IMU Data:\nX: --\nY: --\nZ: --");
    lv_obj_align(nav_ui.imu_data_label, LV_ALIGN_CENTER, 0, 0);
    set_bold_text(nav_ui.imu_data_label);

    lv_obj_t *rtc_section = lv_obj_create(container);
    lv_obj_set_size(rtc_section, 200, 70);
    lv_obj_set_style_radius(rtc_section, 15, 0);
    lv_obj_set_style_pad_all(rtc_section, 8, 0);
    lv_obj_align(rtc_section, LV_ALIGN_CENTER, 0, 0);

    nav_ui.rtc_label = lv_label_create(rtc_section);
    lv_label_set_text(nav_ui.rtc_label, "Time: --:--:--\nDate: --/--/--");
    lv_obj_align(nav_ui.rtc_label, LV_ALIGN_CENTER, 0, 0);
    set_bold_text(nav_ui.rtc_label);

    lv_obj_t *battery_section = lv_obj_create(container);
    lv_obj_set_size(battery_section, 150, 60);
    lv_obj_set_style_radius(battery_section, 15, 0);
    lv_obj_set_style_pad_all(battery_section, 8, 0);
    lv_obj_align(battery_section, LV_ALIGN_BOTTOM_LEFT, 20, -40);

    nav_ui.battery_label = lv_label_create(battery_section);
    lv_label_set_text(nav_ui.battery_label, "Battery: -- V");
    lv_obj_align(nav_ui.battery_label, LV_ALIGN_CENTER, 0, 0);
    set_bold_text(nav_ui.battery_label);

    lv_obj_t *system_section = lv_obj_create(container);
    lv_obj_set_size(system_section, 180, 60);
    lv_obj_set_style_radius(system_section, 15, 0);
    lv_obj_set_style_pad_all(system_section, 8, 0);
    lv_obj_align(system_section, LV_ALIGN_BOTTOM_RIGHT, -20, -40);

    nav_ui.system_info_label = lv_label_create(system_section);
    lv_label_set_text(nav_ui.system_info_label, "System Info:\nFree Heap: --\nUptime: --");
    lv_obj_align(nav_ui.system_info_label, LV_ALIGN_CENTER, 0, 0);
    set_bold_text(nav_ui.system_info_label);
}

static void create_settings_widgets(lv_obj_t *parent) {
    lv_obj_t *container = lv_obj_create(parent);
    lv_obj_set_size(container, 420, 420);
    lv_obj_center(container);
    lv_obj_set_style_pad_all(container, 20, 0);

    lv_obj_t *ble_label = lv_label_create(container);
    lv_label_set_text(ble_label, "BLE Transmission:");
    lv_obj_align(ble_label, LV_ALIGN_TOP_MID, 0, 20);
    set_bold_text(ble_label);

    nav_ui.ble_toggle = lv_switch_create(container);
    lv_obj_align(nav_ui.ble_toggle, LV_ALIGN_TOP_MID, 0, 50);
    lv_obj_add_event_cb(nav_ui.ble_toggle, Navigation_UI_OnSettingsChanged, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t *log_label = lv_label_create(container);
    lv_label_set_text(log_label, "Data Logging:");
    lv_obj_align(log_label, LV_ALIGN_TOP_MID, 0, 90);
    set_bold_text(log_label);

    nav_ui.logging_toggle = lv_switch_create(container);
    lv_obj_align(nav_ui.logging_toggle, LV_ALIGN_TOP_MID, 0, 120);
    lv_obj_add_event_cb(nav_ui.logging_toggle, Navigation_UI_OnLoggingToggle, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t *interval_label = lv_label_create(container);
    lv_label_set_text(interval_label, "Transmission Interval (ms):");
    lv_obj_align(interval_label, LV_ALIGN_TOP_MID, 0, 160);
    set_bold_text(interval_label);

    nav_ui.transmission_interval_slider = lv_slider_create(container);
    lv_obj_set_size(nav_ui.transmission_interval_slider, 300, 20);
    lv_obj_align(nav_ui.transmission_interval_slider, LV_ALIGN_TOP_MID, 0, 190);
    lv_slider_set_range(nav_ui.transmission_interval_slider, 100, 10000);
    lv_slider_set_value(nav_ui.transmission_interval_slider, 1000, LV_ANIM_OFF);
    lv_obj_add_event_cb(nav_ui.transmission_interval_slider, Navigation_UI_OnSettingsChanged, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t *slp_label = lv_label_create(container);
    lv_label_set_text(slp_label, "Sea Level Pressure (Pa):");
    lv_obj_align(slp_label, LV_ALIGN_TOP_MID, 0, 230);
    set_bold_text(slp_label);

    nav_ui.sea_level_pressure_input = lv_textarea_create(container);
    lv_obj_set_size(nav_ui.sea_level_pressure_input, 200, 40);
    lv_obj_align(nav_ui.sea_level_pressure_input, LV_ALIGN_TOP_MID, 0, 260);
    lv_textarea_set_placeholder_text(nav_ui.sea_level_pressure_input, "101325");
    lv_textarea_set_one_line(nav_ui.sea_level_pressure_input, true);

    lv_obj_t *backlight_label = lv_label_create(container);
    lv_label_set_text(backlight_label, "Backlight:");
    lv_obj_align(backlight_label, LV_ALIGN_TOP_MID, 0, 320);
    set_bold_text(backlight_label);

    nav_ui.backlight_slider = lv_slider_create(container);
    lv_obj_set_size(nav_ui.backlight_slider, 300, 20);
    lv_obj_align(nav_ui.backlight_slider, LV_ALIGN_TOP_MID, 0, 350);
    lv_slider_set_range(nav_ui.backlight_slider, 5, 100);
    lv_slider_set_value(nav_ui.backlight_slider, 50, LV_ANIM_OFF);
    lv_obj_add_event_cb(nav_ui.backlight_slider, Navigation_UI_OnSettingsChanged, LV_EVENT_VALUE_CHANGED, NULL);
}

static void create_logging_widgets(lv_obj_t *parent) {
    lv_obj_t *container = lv_obj_create(parent);
    lv_obj_set_size(container, 420, 420);
    lv_obj_center(container);
    lv_obj_set_style_pad_all(container, 20, 0);

    nav_ui.log_status_label = lv_label_create(container);
    lv_label_set_text(nav_ui.log_status_label, "Logging Status: Stopped");
    lv_obj_align(nav_ui.log_status_label, LV_ALIGN_TOP_MID, 0, 20);
    set_bold_text(nav_ui.log_status_label);

    nav_ui.log_count_label = lv_label_create(container);
    lv_label_set_text(nav_ui.log_count_label, "GPS Logs: 0\nBaro Logs: 0");
    lv_obj_align(nav_ui.log_count_label, LV_ALIGN_TOP_MID, 0, 60);
    set_bold_text(nav_ui.log_count_label);

    nav_ui.log_file_label = lv_label_create(container);
    lv_label_set_text(nav_ui.log_file_label, "Current File: None");
    lv_obj_align(nav_ui.log_file_label, LV_ALIGN_TOP_MID, 0, 100);
    set_bold_text(nav_ui.log_file_label);

    nav_ui.log_controls_container = lv_obj_create(container);
    lv_obj_set_size(nav_ui.log_controls_container, 350, 80);
    lv_obj_align(nav_ui.log_controls_container, LV_ALIGN_BOTTOM_MID, 0, -40);

    lv_obj_t *start_btn = lv_btn_create(nav_ui.log_controls_container);
    lv_obj_set_size(start_btn, 80, 40);
    lv_obj_align(start_btn, LV_ALIGN_LEFT_MID, 20, 0);
    lv_obj_t *start_label = lv_label_create(start_btn);
    lv_label_set_text(start_label, "Start");
    lv_obj_center(start_label);

    lv_obj_t *stop_btn = lv_btn_create(nav_ui.log_controls_container);
    lv_obj_set_size(stop_btn, 80, 40);
    lv_obj_align(stop_btn, LV_ALIGN_CENTER, 0, 0);
    lv_obj_t *stop_label = lv_label_create(stop_btn);
    lv_label_set_text(stop_label, "Stop");
    lv_obj_center(stop_label);

    lv_obj_t *save_btn = lv_btn_create(nav_ui.log_controls_container);
    lv_obj_set_size(save_btn, 80, 40);
    lv_obj_align(save_btn, LV_ALIGN_RIGHT_MID, -20, 0);
    lv_obj_t *save_label = lv_label_create(save_btn);
    lv_label_set_text(save_label, "Save");
    lv_obj_center(save_label);
}

// ─────────────────────────────────────────────────────────────────────────────
// Update loop
static void nav_update_timer_cb(lv_timer_t *timer) { (void)timer; Navigation_UI_Update(); }

void Navigation_UI_Update(void) {
    GPS_GetData(&nav_data.gps);
    BMP581_ReadData(&nav_data.baro);

    switch (nav_data.current_mode) {
        case NAV_MODE_GPS_TRACK:  Navigation_UI_UpdateGPSTrack();  break;
        case NAV_MODE_VARIO:      Navigation_UI_UpdateVario();     break;
        case NAV_MODE_ALTITUDE:   Navigation_UI_UpdateAltitude();  break;
        case NAV_MODE_SENSORS:    Navigation_UI_UpdateSensors();   break;
        case NAV_MODE_SETTINGS:   Navigation_UI_UpdateSettings();  break;
        case NAV_MODE_LOGGING:    Navigation_UI_UpdateLogging();   break;
    }
}

void Navigation_UI_UpdateGPSTrack(void) {
    update_gps_display();

    char track_info[128];
    snprintf(track_info, sizeof(track_info), "Track Points: %d\nDistance: %.2f km",
             nav_data.track_point_count, 0.0);
    lv_label_set_text(nav_ui.track_info_label, track_info);

    if (nav_data.waypoint_count > 0 && nav_data.gps.valid) {
        float distance = Navigation_UI_CalculateDistance(
            nav_data.gps.latitude, nav_data.gps.longitude,
            nav_data.waypoints[nav_data.current_waypoint].latitude,
            nav_data.waypoints[nav_data.current_waypoint].longitude);

        float bearing = Navigation_UI_CalculateBearing(
            nav_data.gps.latitude, nav_data.gps.longitude,
            nav_data.waypoints[nav_data.current_waypoint].latitude,
            nav_data.waypoints[nav_data.current_waypoint].longitude);

        char waypoint_info[64];
        snprintf(waypoint_info, sizeof(waypoint_info), "To Waypoint: %.2f km", distance / 1000.0);
        lv_label_set_text(nav_ui.distance_label, waypoint_info);
        snprintf(waypoint_info, sizeof(waypoint_info), "Bearing: %.0f°", bearing);
        lv_label_set_text(nav_ui.bearing_label, waypoint_info);
    }

    if (nav_data.gps.valid) {
        Navigation_UI_AddTrackPoint(nav_data.gps.latitude, nav_data.gps.longitude, nav_data.gps.altitude);
    }

    draw_gps_map();
}

void Navigation_UI_UpdateVario(void) {
    GPS_GetData(&nav_data.gps);
    BMP581_ReadData(&nav_data.baro);
    update_vario_display();
}

void Navigation_UI_UpdateAltitude(void) {
    BMP581_ReadData(&nav_data.baro);
    ESP_LOGI(TAG, "BMP581 Data: valid=%d, pressure=%.1f, altitude=%.1f, temp=%.1f",
             nav_data.baro.valid, nav_data.baro.pressure, nav_data.baro.altitude, nav_data.baro.temperature);
    update_baro_display();
    update_altitude_chart();
}

void Navigation_UI_UpdateSensors(void) {
    char imu_text[128];
    snprintf(imu_text, sizeof(imu_text), "IMU Data:\nX: %.2f\nY: %.2f\nZ: %.2f", Accel.x, Accel.y, Accel.z);
    lv_label_set_text(nav_ui.imu_data_label, imu_text);

    char bat_text[32];
    snprintf(bat_text, sizeof(bat_text), "Battery: %.2f V", 9.0);
    lv_label_set_text(nav_ui.battery_label, bat_text);

    char rtc_text[64];
    snprintf(rtc_text, sizeof(rtc_text), "Time: %02d:%02d:%02d\nDate: %02d/%02d/%02d",
             datetime.hour, datetime.minute, datetime.second,
             datetime.day, datetime.month, datetime.year);
    lv_label_set_text(nav_ui.rtc_label, rtc_text);

    char sys_text[128];
    snprintf(sys_text, sizeof(sys_text), "System Info:\nFree Heap: %u\nUptime: %u s",
             (unsigned int)esp_get_free_heap_size(),
             (unsigned int)(xTaskGetTickCount() * portTICK_PERIOD_MS / 1000));
    lv_label_set_text(nav_ui.system_info_label, sys_text);
}

void Navigation_UI_UpdateSettings(void) {
    // handled via events
}

void Navigation_UI_UpdateLogging(void) {
    char status_text[64];
    snprintf(status_text, sizeof(status_text), "Logging Status: %s",
             nav_data.logging_enabled ? "Running" : "Stopped");
    lv_label_set_text(nav_ui.log_status_label, status_text);

    char count_text[64];
    snprintf(count_text, sizeof(count_text), "GPS Logs: %u\nBaro Logs: %u",
             (unsigned int)gps_log_count, (unsigned int)bmp581_log_count);
    lv_label_set_text(nav_ui.log_count_label, count_text);
}

// ─────────────────────────────────────────────────────────────────────────────
// Gestures & settings
void Navigation_UI_OnSwipe(lv_event_t *e) {
    lv_dir_t dir = lv_indev_get_gesture_dir(lv_indev_get_act());

    // hide current
    switch (nav_data.current_mode) {
        case NAV_MODE_GPS_TRACK:  lv_obj_add_flag(nav_ui.gps_screen,     LV_OBJ_FLAG_HIDDEN); break;
        case NAV_MODE_VARIO:      lv_obj_add_flag(nav_ui.vario_screen,   LV_OBJ_FLAG_HIDDEN); break;
        case NAV_MODE_ALTITUDE:   lv_obj_add_flag(nav_ui.altitude_screen,LV_OBJ_FLAG_HIDDEN); break;
        case NAV_MODE_SENSORS:    lv_obj_add_flag(nav_ui.sensors_screen, LV_OBJ_FLAG_HIDDEN); break;
        case NAV_MODE_SETTINGS:   lv_obj_add_flag(nav_ui.settings_screen,LV_OBJ_FLAG_HIDDEN); break;
        case NAV_MODE_LOGGING:    lv_obj_add_flag(nav_ui.logging_screen, LV_OBJ_FLAG_HIDDEN); break;
    }

    if (dir == LV_DIR_LEFT)  nav_data.current_mode = (nav_mode_t)((nav_data.current_mode + 1) % 6);
    if (dir == LV_DIR_RIGHT) nav_data.current_mode = (nav_mode_t)((nav_data.current_mode + 5) % 6);

    // show next
    switch (nav_data.current_mode) {
        case NAV_MODE_GPS_TRACK:  lv_obj_clear_flag(nav_ui.gps_screen,     LV_OBJ_FLAG_HIDDEN); break;
        case NAV_MODE_VARIO:      lv_obj_clear_flag(nav_ui.vario_screen,   LV_OBJ_FLAG_HIDDEN); break;
        case NAV_MODE_ALTITUDE:   lv_obj_clear_flag(nav_ui.altitude_screen,LV_OBJ_FLAG_HIDDEN); break;
        case NAV_MODE_SENSORS:    lv_obj_clear_flag(nav_ui.sensors_screen, LV_OBJ_FLAG_HIDDEN); break;
        case NAV_MODE_SETTINGS:   lv_obj_clear_flag(nav_ui.settings_screen,LV_OBJ_FLAG_HIDDEN); break;
        case NAV_MODE_LOGGING:    lv_obj_clear_flag(nav_ui.logging_screen, LV_OBJ_FLAG_HIDDEN); break;
    }

    ESP_LOGI(TAG, "Swipe detected, switched to mode: %d", nav_data.current_mode);
}

void Navigation_UI_OnWaypointSelected(lv_event_t *e) {
    (void)e;
}

void Navigation_UI_OnSettingsChanged(lv_event_t *e) {
    lv_obj_t *target = lv_event_get_target(e);

    if (target == nav_ui.ble_toggle) {
        nav_data.ble_transmission_enabled = lv_obj_get_state(target) & LV_STATE_CHECKED;
        if (nav_data.ble_transmission_enabled) ESP_LOGI(TAG, "BLE advertising would start");
        else                                   ESP_LOGI(TAG, "BLE advertising would stop");
    } else if (target == nav_ui.transmission_interval_slider) {
        // uint32_t interval = lv_slider_get_value(target);
        // BLE_DataTransmit_SetTransmissionInterval(interval);
    } else if (target == nav_ui.backlight_slider) {
        uint8_t backlight = lv_slider_get_value(target);
        ESP_LOGI(TAG, "Backlight adjusted to: %d (not implemented)", backlight);
    }
}

void Navigation_UI_OnLoggingToggle(lv_event_t *e) {
    (void)e;
    nav_data.logging_enabled = lv_obj_get_state(nav_ui.logging_toggle) & LV_STATE_CHECKED;
    if (nav_data.logging_enabled) { GPS_StartLogging();  BMP581_StartLogging(); }
    else                          { GPS_StopLogging();   BMP581_StopLogging();  }
}

// ─────────────────────────────────────────────────────────────────────────────
// Track & misc
void Navigation_UI_AddWaypoint(float lat, float lon, const char *name) {
    if (nav_data.waypoint_count >= NAV_UI_MAX_WAYPOINTS) return;

    waypoint_t *wp = &nav_data.waypoints[nav_data.waypoint_count];
    wp->latitude = lat;
    wp->longitude = lon;
    strncpy(wp->name, name, sizeof(wp->name) - 1);
    wp->name[sizeof(wp->name) - 1] = '\0';
    wp->active = true;

    nav_data.waypoint_count++;

    lv_obj_t *btn = lv_list_add_btn(nav_ui.waypoint_list, LV_SYMBOL_GPS, name);
    lv_obj_add_event_cb(btn, Navigation_UI_OnWaypointSelected, LV_EVENT_CLICKED, NULL);
}

void Navigation_UI_AddTrackPoint(float lat, float lon, float alt) {
    if (nav_data.track_point_count >= NAV_UI_MAX_TRACK_POINTS) {
        memmove(&nav_data.track_points[0], &nav_data.track_points[1],
                (NAV_UI_MAX_TRACK_POINTS - 1) * sizeof(track_point_t));
        nav_data.track_point_count--;
    }

    track_point_t *tp = &nav_data.track_points[nav_data.track_point_count];
    tp->latitude  = lat;
    tp->longitude = lon;
    tp->altitude  = alt;
    tp->timestamp = xTaskGetTickCount() * portTICK_PERIOD_MS;

    nav_data.track_point_count++;
}

void Navigation_UI_ClearTrack(void) {
    nav_data.track_point_count = 0;
    lv_obj_clean(nav_ui.waypoint_list);
}

void Navigation_UI_SaveTrackToSD(void) {
    char filename[64];
    snprintf(filename, sizeof(filename), "/sdcard/track_%u.csv",
             (unsigned int)xTaskGetTickCount());

    FILE *file = fopen(filename, "w");
    if (file) {
        fprintf(file, "Latitude,Longitude,Altitude,Timestamp\n");
        for (int i = 0; i < nav_data.track_point_count; i++) {
            fprintf(file, "%.6f,%.6f,%.2f,%u\n",
                nav_data.track_points[i].latitude,
                nav_data.track_points[i].longitude,
                nav_data.track_points[i].altitude,
                (unsigned int)nav_data.track_points[i].timestamp);
        }
        fclose(file);
    }
}

void Navigation_UI_LoadTrackFromSD(void) {
    // TODO
}

float Navigation_UI_CalculateDistance(float lat1, float lon1, float lat2, float lon2) {
    return GPS_CalculateDistance(lat1, lon1, lat2, lon2);
}

float Navigation_UI_CalculateBearing(float lat1, float lon1, float lat2, float lon2) {
    return GPS_CalculateBearing(lat1, lon1, lat2, lon2);
}

void Navigation_UI_Cleanup(void) {
    if (nav_update_timer) {
        lv_timer_del(nav_update_timer);
        nav_update_timer = NULL;
    }
    if (nav_ui.main_screen) {
        lv_obj_del(nav_ui.main_screen);
        nav_ui.main_screen = NULL;
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Private helpers
static void update_gps_display(void) {
    ESP_LOGI("NAV_UI", "GPS: valid=%d sats=%d lat=%.6f lon=%.6f v=%.1f",
             nav_data.gps.valid, nav_data.gps.satellites,
             nav_data.gps.latitude, nav_data.gps.longitude, nav_data.gps.speed);

    if (nav_data.gps.valid) {
        lv_label_set_text(nav_ui.gps_status_label, "GPS Fix");
        lv_obj_set_style_text_color(nav_ui.gps_status_label, lv_color_hex(0x00FF00), 0);

        char coords[64];
        snprintf(coords, sizeof(coords), "Lat: %.6f\nLon: %.6f",
                 nav_data.gps.latitude, nav_data.gps.longitude);
        lv_label_set_text(nav_ui.gps_coords_label, coords);

        char speed[32];
        snprintf(speed, sizeof(speed), "Speed: %.1f km/h", nav_data.gps.speed);
        lv_label_set_text(nav_ui.gps_speed_label, speed);

        char sats[16];
        snprintf(sats, sizeof(sats), "Sats: %d", nav_data.gps.satellites);
        lv_label_set_text(nav_ui.gps_satellites_label, sats);
    } else {
        lv_label_set_text(nav_ui.gps_status_label, "No Fix");
        lv_obj_set_style_text_color(nav_ui.gps_status_label, lv_color_hex(0xFF0000), 0);
        lv_label_set_text(nav_ui.gps_coords_label, "Lat: --.------\nLon: --.------");
        lv_label_set_text(nav_ui.gps_speed_label, "Speed: -- km/h");
        lv_label_set_text(nav_ui.gps_satellites_label, "Sats: --");
    }
}

static void update_baro_display(void) {
    static float last_altitude = 0;
    static uint32_t last_time = 0;
    static float climb_rate = 0.0;

    if (nav_data.baro.valid) {
        char pressure[32];
        snprintf(pressure, sizeof(pressure), "Pressure: %.0f Pa", nav_data.baro.pressure);
        lv_label_set_text(nav_ui.pressure_label, pressure);

        char altitude[32];
        snprintf(altitude, sizeof(altitude), "Altitude: %.1f m", nav_data.baro.altitude);
        lv_label_set_text(nav_ui.altitude_label, altitude);

        uint32_t current_time = xTaskGetTickCount() * portTICK_PERIOD_MS;
        if (last_time > 0) {
            float time_diff = (current_time - last_time) / 1000.0f;
            if (time_diff > 0) {
                climb_rate = (nav_data.baro.altitude - last_altitude) / time_diff;
            }
        }
        last_altitude = nav_data.baro.altitude;
        last_time = current_time;

        char climb_rate_text[32];
        snprintf(climb_rate_text, sizeof(climb_rate_text), "Climb Rate: %.1f m/s", climb_rate);
        lv_label_set_text(nav_ui.climb_rate_label, climb_rate_text);
    } else {
        lv_label_set_text(nav_ui.pressure_label, "Pressure: ---- Pa");
        lv_label_set_text(nav_ui.altitude_label, "Altitude: -- m");
        lv_label_set_text(nav_ui.climb_rate_label, "Climb Rate: -- m/s");
    }
}

static void update_ble_display(void) { lv_label_set_text(nav_ui.ble_status_label, "BLE: Disabled"); }
static void update_sd_display(void)  { lv_label_set_text(nav_ui.sd_status_label, "SD: Ready"); }

static void draw_gps_map(void) {
    // TODO: draw track/waypoints in nav_ui.gps_map_container
}

static void update_altitude_chart(void) {
    if (nav_data.baro.valid && s_altitude_series && nav_ui.altitude_chart) {
        lv_chart_set_next_value(nav_ui.altitude_chart, s_altitude_series, (int32_t)nav_data.baro.altitude);
    }
}

static void set_bold_text(lv_obj_t *label) {
    lv_obj_set_style_text_font(label, &lv_font_montserrat_16, 0);
}

// ─────────────────────────────────────────────────────────────────────────────
// Vario display & chevron update
static void update_vario_display(void) {
    // Compute a crude vario from pressure change (fallback until real estimator)
    static float last_pressure = 0.0f;
    static uint32_t last_time_ms = 0;
    float vario_value = 0.0f;

    const uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    float dt = (last_time_ms > 0) ? (now_ms - last_time_ms) / 1000.0f : 0.0f;

    if (last_time_ms > 0 && nav_data.baro.valid && dt > 0.0f) {
        float pressure_diff = nav_data.baro.pressure - last_pressure;
        // ~12 Pa per meter (ISA-ish)
        vario_value = -pressure_diff / (12.0f * dt);
    }
    last_pressure = nav_data.baro.pressure;
    last_time_ms  = now_ms;

    // Smooth demo using high-res timer (independent of UI timer cadence)
    if (s_vario_demo_enabled) {
        const float MAX_V  = 5.0f;             // ± m/s
        const float PERIOD = 10.0f;            // seconds per full cycle
        const float OMEGA  = 2.0f * (float)M_PI / PERIOD;
        float t = (float)esp_timer_get_time() * 1e-6f; // seconds
        vario_value = MAX_V * sinf(OMEGA * t);
    }

    // EMA smoothing for display
    const float ALPHA = 0.35f; // snappier feel
    s_vario_filtered += ALPHA * (vario_value - s_vario_filtered);

    // Value text
    char vario_text[32];
    snprintf(vario_text, sizeof(vario_text), "%.1f m/s", vario_value);
    lv_label_set_text(nav_ui.vario_value_label, vario_text);

    // Arc sweep highlight (optional)
    int16_t needle_angle = (int16_t)(270 + vario_value * 18.0f); // -5..+5 → 180..360
    if (needle_angle < 180) needle_angle = 180;
    if (needle_angle > 360) needle_angle = 360;
    lv_arc_set_angles(nav_ui.vario_scale, 270, needle_angle);

    // Red line needle using LOCAL center
    lv_coord_t center_x, center_y;
    vario_get_center_local(&center_x, &center_y);
    static lv_point_t needle_points[2];
    const int16_t needle_len = 80;
    const float ang_rad = (needle_angle - 90) * (float)M_PI / 180.0f;
    needle_points[0].x = center_x;
    needle_points[0].y = center_y;
    needle_points[1].x = center_x + (int16_t)(needle_len * cosf(ang_rad));
    needle_points[1].y = center_y + (int16_t)(needle_len * sinf(ang_rad));
    lv_line_set_points(nav_ui.vario_needle, needle_points, 2);

    // Other labels
    char netto_text[32]; snprintf(netto_text, sizeof(netto_text), "Netto: %.1f", vario_value);
    lv_label_set_text(nav_ui.vario_netto_label, netto_text);
    char comp_text[32];  snprintf(comp_text,  sizeof(comp_text),  "Comp: %.1f", vario_value);
    lv_label_set_text(nav_ui.vario_compensated_label, comp_text);

    char wind_text[32];
    if (nav_data.gps.valid) snprintf(wind_text, sizeof(wind_text), "Wind: %.0f kts", 0.0);
    else                    snprintf(wind_text, sizeof(wind_text), "Wind: -- kts");
    lv_label_set_text(nav_ui.vario_wind_label, wind_text);

    char gload_text[32]; snprintf(gload_text, sizeof(gload_text), "G: 1.0");
    lv_label_set_text(nav_ui.vario_gload_label, gload_text);

    char thermal_text[32];
    if (vario_value > 1.0f)       snprintf(thermal_text, sizeof(thermal_text), "Thermal: Strong");
    else if (vario_value > 0.5f)  snprintf(thermal_text, sizeof(thermal_text), "Thermal: Weak");
    else                          snprintf(thermal_text, sizeof(thermal_text), "Thermal: --");
    lv_label_set_text(nav_ui.vario_thermal_label, thermal_text);

    // Update chevron (no canvas)
    chevron_update(s_vario_filtered);
}

// --- ORIGINAL MARKER AND TICK DRAWING (restored geometry) ---
static void create_vario_scale_markers(lv_obj_t *parent) {
    // CORRECTED center: 10px right, 20px low from (240, 240)
    const int center_x = 230; // 240 - 10
    const int center_y = 220; // 240 - 20
    const int band_radius = 200; // Move numbers to smaller radius to create gap from markers

    // Create labels for major values: 0, ±2, ±4, ±6, ±8, ±10
    int major_values[] = {0, 2, 4, 6, 8, 10};

    for (int i = 0; i < 6; i++) {
        int value = major_values[i];

        // Positive labels
        if (value > 0) {
            lv_obj_t *pos_label = lv_label_create(parent);
            char label_text[16];
            snprintf(label_text, sizeof(label_text), "+%d", value);
            lv_label_set_text(pos_label, label_text);
            lv_obj_set_style_text_color(pos_label, lv_color_hex(0x000000), 0); // black text on white band
            lv_obj_set_style_text_font(pos_label, &lv_font_montserrat_24, 0);

            float angle_deg = varioAngleDeg((float)value);
            float angle_rad = (angle_deg - 90.0f) * (float)M_PI / 180.0f;
            int x = center_x + (int)(band_radius * cosf(angle_rad));
            int y = center_y + (int)(band_radius * sinf(angle_rad));
            lv_obj_set_pos(pos_label, x - 8, y - 8);
        }

        // Negative labels
        lv_obj_t *neg_label = lv_label_create(parent);
        char label_text[16];
        snprintf(label_text, sizeof(label_text), "%d", -value);
        lv_label_set_text(neg_label, label_text);
        lv_obj_set_style_text_color(neg_label, lv_color_hex(0x000000), 0);
        lv_obj_set_style_text_font(neg_label, &lv_font_montserrat_24, 0);

        float angle_deg = varioAngleDeg((float)(-value));
        float angle_rad = (angle_deg - 90.0f) * (float)M_PI / 180.0f;
        int x = center_x + (int)(band_radius * cosf(angle_rad));
        int y = center_y + (int)(band_radius * sinf(angle_rad));
        lv_obj_set_pos(neg_label, x - 8, y - 8);
    }

    // Minor tick marks
    int minor_values[] = {1, 3, 5, 7, 9};
    for (int i = 0; i < 5; i++) {
        int value = minor_values[i];
        drawRadialAt(parent, varioAngleDeg((float)value), 3);
        drawRadialAt(parent, varioAngleDeg((float)(-value)), 3);
    }

    // Major tick marks
    for (int i = 0; i < 6; i++) {
        int value = major_values[i];
        if (value > 0)
            drawRadialAt(parent, varioAngleDeg((float)value), 5);
        drawRadialAt(parent, varioAngleDeg((float)(-value)), 5);
    }

    // Central 0 marker
    drawRadialAt(parent, varioAngleDeg(0.0f), 6);
}

static void drawRadialAt(lv_obj_t *parent, float aDeg, int thickness) {
    // Use same coordinates as labels
    const int center_x = 230;
    const int center_y = 220;
    const int rOuter = 240; // outer edge of white band (start point)

    // Adjust inner radius based on tick size
    int rInner = (thickness >= 5) ? 220 : 230;

    float angle_rad = (aDeg - 90.0f) * (float)M_PI / 180.0f;
    float ux = cosf(angle_rad);
    float uy = sinf(angle_rad);

    int half = (thickness > 1) ? thickness / 2 : 1;

    for (int r = rInner; r <= rOuter; ++r) {
        int x = center_x + (int)lroundf(ux * r);
        int y = center_y + (int)lroundf(uy * r);

        lv_obj_t *pixel = lv_obj_create(parent);
        lv_obj_set_size(pixel, thickness, thickness);
        lv_obj_set_pos(pixel, x - half, y - half);
        lv_obj_set_style_bg_color(pixel, lv_color_hex(0x000000), 0); // black tick
        lv_obj_set_style_bg_opa(pixel, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(pixel, 0, 0);
        lv_obj_set_style_border_width(pixel, 0, 0);
        lv_obj_set_style_pad_all(pixel, 0, 0);
    }
}



// ─────────────────────────────────────────────────────────────────────────────
// Demo toggles
void Navigation_UI_VarioDemoEnable(bool enable) {
    s_vario_demo_enabled = enable;
}

bool Navigation_UI_VarioDemoIsEnabled(void) { return s_vario_demo_enabled; }
