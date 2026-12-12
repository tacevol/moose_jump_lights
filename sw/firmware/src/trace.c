#include <zephyr/kernel.h>
#include <zephyr/spinlock.h>
#include <math.h>

#include "trace.h"

static int16_t ring[TRACE_LEN][3];
static struct k_spinlock lock;
static uint32_t first_slot, newest_slot;
static bool have;

/* Sampler thread only: the 10 ms window being collected. */
static uint32_t cur_slot;
static bool cur_valid;
static float best_m2;
static int16_t best[3];

static int16_t to_i16(float v)
{
	float s = v * TRACE_SCALE;

	if (s > INT16_MAX) {
		return INT16_MAX;
	}
	if (s < INT16_MIN) {
		return INT16_MIN;
	}
	return (int16_t)lrintf(s);
}

static void commit(uint32_t slot)
{
	k_spinlock_key_t key = k_spin_lock(&lock);

	ring[slot % TRACE_LEN][0] = best[0];
	ring[slot % TRACE_LEN][1] = best[1];
	ring[slot % TRACE_LEN][2] = best[2];
	newest_slot = slot;
	if (!have) {
		first_slot = slot;
		have = true;
	}
	k_spin_unlock(&lock, key);
}

void trace_push(float ax, float ay, float az)
{
	uint32_t slot = k_uptime_get_32() / TRACE_SLOT_MS;
	float m2 = ax * ax + ay * ay + az * az;

	if (cur_valid && slot != cur_slot) {
		/* Close the window; if samples stalled, repeat it over the gap so
		 * record numbers always match uptime.
		 */
		uint32_t gap = slot - cur_slot;

		if (gap > TRACE_LEN) {
			gap = TRACE_LEN;
		}
		for (uint32_t i = 0; i < gap; i++) {
			commit(slot - gap + i);
		}
		best_m2 = -1.0f;
	}
	if (!cur_valid) {
		cur_valid = true;
		best_m2 = -1.0f;
	}
	cur_slot = slot;
	if (m2 > best_m2) {
		best_m2 = m2;
		best[0] = to_i16(ax);
		best[1] = to_i16(ay);
		best[2] = to_i16(az);
	}
}

static uint32_t oldest_locked(void)
{
	uint32_t held = newest_slot - first_slot + 1;

	return held > TRACE_LEN ? newest_slot - TRACE_LEN + 1 : first_slot;
}

void trace_get_info(struct trace_info *out)
{
	k_spinlock_key_t key = k_spin_lock(&lock);

	out->now_ms = k_uptime_get_32();
	out->newest_slot = newest_slot;
	out->oldest_slot = have ? oldest_locked() : 0;
	out->count = have ? newest_slot - out->oldest_slot + 1 : 0;
	k_spin_unlock(&lock, key);
}

uint32_t trace_read(uint32_t slot, uint32_t n, int16_t (*out)[3])
{
	uint32_t copied = 0;
	k_spinlock_key_t key = k_spin_lock(&lock);

	/* Leave a margin at the old end: the sampler is overwriting it. */
	if (have && (int32_t)(slot - oldest_locked()) >= 8 &&
	    (int32_t)(newest_slot - slot) >= 0) {
		uint32_t avail = newest_slot - slot + 1;

		copied = n < avail ? n : avail;
		for (uint32_t i = 0; i < copied; i++) {
			out[i][0] = ring[(slot + i) % TRACE_LEN][0];
			out[i][1] = ring[(slot + i) % TRACE_LEN][1];
			out[i][2] = ring[(slot + i) % TRACE_LEN][2];
		}
	}
	k_spin_unlock(&lock, key);
	return copied;
}
