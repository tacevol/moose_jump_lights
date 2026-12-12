/*
 * Peak acceleration capture: how hard are jumps and landings, and does the
 * IMU's +/-16 g range clip them? Fed by the 1 kHz sampler in main.c.
 */
#pragma once

#include <stdint.h>

#define G_MS2 9.80665f

/* LSM6DS3TR-C at +/-16 g saturates at 32767 * 0.488 mg = 15.99 g. */
#define PEAK_CLIP_MS2 (15.8f * G_MS2)

struct peak_stats {
	float max_mag;            /* largest |a| seen, m/s^2 */
	float max_axis;           /* largest single-axis |a|, m/s^2 */
	uint32_t samples;         /* samples since reset */
	uint32_t clipped_samples; /* samples with any axis at full scale */
	uint16_t events_8g;       /* separate excursions of |a| above 8 g */
	uint16_t events_12g;      /* ... above 12 g */
	uint16_t events_clipped;  /* ... that hit the +/-16 g limit on an axis */
	uint32_t elapsed_ms;      /* time since reset */
};

/* Stats accumulate across power cycles until reset (saved to flash). */
void peak_load(void);       /* at boot, after settings_subsys_init() */
void peak_update(float ax, float ay, float az); /* sampler thread */
void peak_get(struct peak_stats *out);
void peak_reset(void);      /* clears and saves */
void peak_maybe_save(void); /* call regularly from a thread that may block */
void peak_save(void);       /* e.g. before power-off */
