/*
 * Tunable light settings: stored in flash, editable over BLE.
 */
#pragma once

#include <stdint.h>

/* Integer units so they're easy to type into a generic BLE app. */
struct light_settings {
	uint8_t brightness;   /* 1..255 */
	uint16_t accel_min;   /* 0.1 m/s^2; maps to blue (240 deg) */
	uint16_t accel_max;   /* 0.1 m/s^2; maps to red (0 deg) */
	uint8_t smoothing;    /* low-pass alpha in %, 1..100 (lower = smoother) */
	uint16_t hue_offset;  /* LED2 hue relative to LED1, degrees 0..359 */
};

/* Read by the LED code; written only by the BLE handlers (aligned 8/16-bit
 * fields, so each one updates atomically).
 */
extern struct light_settings light_settings;

/* Load saved settings from flash (keeps the defaults if none are saved). */
int light_settings_load(void);

/* Start BLE advertising as CONFIG_BT_DEVICE_NAME with the settings service. */
int ble_start(void);

/* Publish the filtered acceleration magnitude (m/s^2) to subscribed phones. */
void ble_report_accel(float filtered_mag);

/* Publish the peak-capture stats (peak.h) to subscribed phones. */
void ble_report_peak(void);

/* Build ID ("YYYY-MM-DD HH:MM:SS <git rev>"), shown on serial and readable
 * over BLE. Generated on every build (build_id.cmake, src/build_id.c).
 */
extern const char fw_build_id[];

/* Hold the LEDs at one color (main loop stops repainting), or release them. */
void leds_hold(uint8_t r, uint8_t g, uint8_t b);
void leds_release(void);

/* BLE firmware updates (dfu.c). */
void dfu_init(void);
void dfu_confirm(void);
