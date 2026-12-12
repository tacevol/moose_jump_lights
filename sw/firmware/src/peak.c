/*
 * Peak acceleration capture. Stats accumulate across power cycles (saved to
 * flash) until they are reset from the phone, so a session can be read back
 * later: walk up to the dog and connect, or plug in USB.
 */

#include <math.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/printk.h>

#include "peak.h"

#define SAVE_MIN_INTERVAL_MS  5000  /* after a new peak or event */
#define SAVE_IDLE_INTERVAL_MS 60000 /* otherwise, to keep sample/time totals */
#define SAVED_VERSION 1

static struct k_spinlock lock;
static struct peak_stats stats;
static uint32_t elapsed_base_ms; /* time accumulated before this boot/reset */
static int64_t start_ms;
static uint32_t generation;      /* bumps on a new peak or event */

/* An event starts when the level is crossed and ends once the signal drops
 * below 75% of it, so one landing (which rings for a few ms) counts once.
 */
struct event_counter {
	float level;
	bool in_event;
};

static struct event_counter ev_8g = { 8.0f * G_MS2 };
static struct event_counter ev_12g = { 12.0f * G_MS2 };
static struct event_counter ev_clip = { PEAK_CLIP_MS2 };

static bool crossed(struct event_counter *ev, float v)
{
	if (!ev->in_event && v >= ev->level) {
		ev->in_event = true;
		return true;
	}
	if (ev->in_event && v < 0.75f * ev->level) {
		ev->in_event = false;
	}
	return false;
}

void peak_update(float ax, float ay, float az)
{
	float mag = sqrtf(ax * ax + ay * ay + az * az);
	float axis = fmaxf(fabsf(ax), fmaxf(fabsf(ay), fabsf(az)));
	k_spinlock_key_t key = k_spin_lock(&lock);
	bool changed = false;

	stats.samples++;
	if (mag > stats.max_mag) {
		stats.max_mag = mag;
		changed = true;
	}
	if (axis > stats.max_axis) {
		stats.max_axis = axis;
		changed = true;
	}
	if (axis >= PEAK_CLIP_MS2) {
		stats.clipped_samples++;
	}
	if (crossed(&ev_8g, mag)) {
		stats.events_8g++;
		changed = true;
	}
	if (crossed(&ev_12g, mag)) {
		stats.events_12g++;
		changed = true;
	}
	if (crossed(&ev_clip, axis)) {
		stats.events_clipped++;
		changed = true;
	}
	if (changed) {
		generation++;
	}
	k_spin_unlock(&lock, key);
}

static void snapshot(struct peak_stats *out)
{
	*out = stats;
	out->elapsed_ms = elapsed_base_ms + (uint32_t)(k_uptime_get() - start_ms);
}

void peak_get(struct peak_stats *out)
{
	k_spinlock_key_t key = k_spin_lock(&lock);

	snapshot(out);
	k_spin_unlock(&lock, key);
}

/* ---------- Flash ---------- */

struct peak_saved {
	uint8_t version;
	struct peak_stats stats;
};

static uint32_t saved_generation;
static int64_t last_save_ms;

static int peak_set_cb(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg)
{
	struct peak_saved saved;

	if (strcmp(key, "stats") != 0) {
		return -ENOENT;
	}
	if (len != sizeof(saved) || read_cb(cb_arg, &saved, len) != len ||
	    saved.version != SAVED_VERSION) {
		return 0; /* ignore old or damaged data */
	}
	stats = saved.stats;
	elapsed_base_ms = saved.stats.elapsed_ms;
	return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(peak, "peak", NULL, peak_set_cb, NULL, NULL);

void peak_load(void)
{
	settings_load_subtree("peak");
	start_ms = k_uptime_get();
	last_save_ms = start_ms;
	saved_generation = generation;
}

void peak_save(void)
{
	struct peak_saved saved = { .version = SAVED_VERSION };
	k_spinlock_key_t key = k_spin_lock(&lock);

	snapshot(&saved.stats);
	saved_generation = generation;
	k_spin_unlock(&lock, key);

	int err = settings_save_one("peak/stats", &saved, sizeof(saved));

	if (err) {
		printk("Saving peak stats failed: %d\n", err);
	}
	last_save_ms = k_uptime_get();
}

void peak_maybe_save(void)
{
	int64_t since = k_uptime_get() - last_save_ms;

	if ((generation != saved_generation && since >= SAVE_MIN_INTERVAL_MS) ||
	    since >= SAVE_IDLE_INTERVAL_MS) {
		peak_save();
	}
}

void peak_reset(void)
{
	k_spinlock_key_t key = k_spin_lock(&lock);

	stats = (struct peak_stats){ 0 };
	ev_8g.in_event = ev_12g.in_event = ev_clip.in_event = false;
	elapsed_base_ms = 0;
	start_ms = k_uptime_get();
	generation++;
	k_spin_unlock(&lock, key);
	peak_save();
}
