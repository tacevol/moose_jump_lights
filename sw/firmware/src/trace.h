/*
 * Rolling acceleration recording ("trace") for flagged events: the last
 * ~4 minutes at 100 Hz, in RAM (lost at power-off). The tuner page reads the
 * part around each flag over BLE. Each 10 ms record is the 1 kHz sample with
 * the largest |a| in that 10 ms, so short spikes keep their full height.
 */
#pragma once

#include <stdint.h>

#define TRACE_SLOT_MS 10    /* one record per 10 ms of uptime */
#define TRACE_LEN     24576 /* records: 245.76 s */
#define TRACE_SCALE   100   /* stored as int16 in 0.01 m/s^2 */

/* Record numbers ("slots") are uptime / TRACE_SLOT_MS. */
struct trace_info {
	uint32_t now_ms;      /* uptime when read */
	uint32_t oldest_slot; /* oldest record still held */
	uint32_t newest_slot; /* newest record */
	uint32_t count;       /* records held (0 = none yet) */
};

void trace_push(float ax, float ay, float az); /* sampler thread, every sample */
void trace_get_info(struct trace_info *out);
/* Copies records [slot, slot + n) into out (x, y, z per record). Returns the
 * number copied (stops at the newest record); 0 if slot isn't held.
 */
uint32_t trace_read(uint32_t slot, uint32_t n, int16_t (*out)[3]);
