/*
 * BLE settings service and flash storage for the light settings.
 *
 * One read/write characteristic per setting, each with a User Description
 * (its name) and a Presentation Format (its units), so a generic BLE app such
 * as nRF Connect for Mobile shows them by name. Values are little-endian
 * unsigned integers. Writes outside the allowed range are rejected; accepted
 * writes take effect immediately and are saved to flash.
 */

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>

#include "light_settings.h"
#include "peak.h"
#include "trace.h"

/* Defaults = v1 LED mode 3 */
struct light_settings light_settings = {
	.brightness = 255,
	.accel_min = 50,   /* 5.0 m/s^2 */
	.accel_max = 200,  /* 20.0 m/s^2 */
	.smoothing = 10,   /* alpha 0.10 */
	.hue_offset = 180,
};

/* ---------- Setting descriptions ---------- */

struct setting {
	const char *key; /* flash key, under "light/" */
	void *ptr;
	uint8_t size;    /* 1 or 2 bytes */
	uint16_t min;
	uint16_t max;
};

enum {
	SET_BRIGHTNESS,
	SET_ACCEL_MIN,
	SET_ACCEL_MAX,
	SET_SMOOTHING,
	SET_HUE_OFFSET,
	SET_COUNT,
};

static const struct setting settings_table[SET_COUNT] = {
	[SET_BRIGHTNESS] = { "brightness", &light_settings.brightness, 1, 1, 255 },
	[SET_ACCEL_MIN] = { "accel_min", &light_settings.accel_min, 2, 0, 1599 },
	[SET_ACCEL_MAX] = { "accel_max", &light_settings.accel_max, 2, 1, 1600 },
	[SET_SMOOTHING] = { "smoothing", &light_settings.smoothing, 1, 1, 100 },
	[SET_HUE_OFFSET] = { "hue_offset", &light_settings.hue_offset, 2, 0, 359 },
};

static uint16_t setting_get(const struct setting *s)
{
	return s->size == 1 ? *(uint8_t *)s->ptr : *(uint16_t *)s->ptr;
}

static void setting_put(const struct setting *s, uint16_t v)
{
	if (s->size == 1) {
		*(uint8_t *)s->ptr = (uint8_t)v;
	} else {
		*(uint16_t *)s->ptr = v;
	}
}

/* ---------- Flash storage (Zephyr settings, NVS backend) ---------- */

static int settings_set_cb(const char *key, size_t len,
			   settings_read_cb read_cb, void *cb_arg)
{
	for (int i = 0; i < SET_COUNT; i++) {
		const struct setting *s = &settings_table[i];
		const char *next;

		if (!settings_name_steq(key, s->key, &next) || next) {
			continue;
		}
		if (len != s->size) {
			return -EINVAL;
		}

		uint8_t raw[2] = { 0 };

		if (read_cb(cb_arg, raw, len) != len) {
			return -EIO;
		}

		uint16_t v = s->size == 1 ? raw[0] : sys_get_le16(raw);

		if (v >= s->min && v <= s->max) {
			setting_put(s, v);
		}
		return 0;
	}
	return -ENOENT;
}

SETTINGS_STATIC_HANDLER_DEFINE(light, "light", NULL, settings_set_cb, NULL, NULL);

static void setting_save(const struct setting *s)
{
	char key[32];
	uint8_t raw[2];

	snprintk(key, sizeof(key), "light/%s", s->key);
	sys_put_le16(setting_get(s), raw); /* 1-byte settings use raw[0] only */

	int err = settings_save_one(key, raw, s->size);

	if (err) {
		printk("Saving %s failed: %d\n", key, err);
	}
}

int light_settings_load(void)
{
	int err = settings_subsys_init();

	if (err) {
		printk("Settings init failed: %d\n", err);
		return err;
	}
	err = settings_load_subtree("light");

	/* A bad pair in flash must not invert the color mapping. */
	if (light_settings.accel_min >= light_settings.accel_max) {
		light_settings.accel_min = 50;
		light_settings.accel_max = 200;
	}
	return err;
}

/* ---------- GATT service ---------- */

/* 6d6f6f73 = "moos" */
#define MOOSE_UUID(n) BT_UUID_128_ENCODE(0x6d6f6f73, 0x6500, 0x4c69, 0x9874, 0x5f5f00000000 + (n))

#define UUID_SERVICE    BT_UUID_DECLARE_128(MOOSE_UUID(0))
#define UUID_BRIGHTNESS BT_UUID_DECLARE_128(MOOSE_UUID(1))
#define UUID_ACCEL_MIN  BT_UUID_DECLARE_128(MOOSE_UUID(2))
#define UUID_ACCEL_MAX  BT_UUID_DECLARE_128(MOOSE_UUID(3))
#define UUID_SMOOTHING  BT_UUID_DECLARE_128(MOOSE_UUID(4))
#define UUID_HUE_OFFSET BT_UUID_DECLARE_128(MOOSE_UUID(5))
#define UUID_LIVE_ACCEL BT_UUID_DECLARE_128(MOOSE_UUID(6))
#define UUID_PEAK       BT_UUID_DECLARE_128(MOOSE_UUID(7))
#define UUID_PEAK_RESET BT_UUID_DECLARE_128(MOOSE_UUID(8))
/* MOOSE_UUID(9) was "enter AdaDFU update mode"; retired (updates use SMP). */
#define UUID_BUILD      BT_UUID_DECLARE_128(MOOSE_UUID(10))
#define UUID_TRACE_INFO BT_UUID_DECLARE_128(MOOSE_UUID(11))
#define UUID_TRACE_DATA BT_UUID_DECLARE_128(MOOSE_UUID(12))

/* Presentation formats (Bluetooth Assigned Numbers: formats and units) */
#define FMT_UINT8      0x04
#define FMT_UINT16     0x06
#define UNIT_NONE      0x2700
#define UNIT_MS2       0x2713 /* metres per second squared */
#define UNIT_DEGREE    0x2763 /* plane angle, degree */
#define UNIT_PERCENT   0x27AD
#define NS_BT_SIG      0x01

static const struct bt_gatt_cpf cpf_level = { FMT_UINT8, 0, UNIT_NONE, NS_BT_SIG, 0 };
static const struct bt_gatt_cpf cpf_accel = { FMT_UINT16, -1, UNIT_MS2, NS_BT_SIG, 0 };
static const struct bt_gatt_cpf cpf_percent = { FMT_UINT8, 0, UNIT_PERCENT, NS_BT_SIG, 0 };
static const struct bt_gatt_cpf cpf_degree = { FMT_UINT16, 0, UNIT_DEGREE, NS_BT_SIG, 0 };

static ssize_t read_setting(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			    void *buf, uint16_t len, uint16_t offset)
{
	const struct setting *s = attr->user_data;
	uint8_t raw[2];

	sys_put_le16(setting_get(s), raw); /* 1-byte settings use raw[0] only */
	return bt_gatt_attr_read(conn, attr, buf, len, offset, raw, s->size);
}

static ssize_t write_setting(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			     const void *buf, uint16_t len, uint16_t offset,
			     uint8_t flags)
{
	const struct setting *s = attr->user_data;

	if (offset != 0) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_OFFSET);
	}
	if (len != s->size) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
	}

	uint16_t v = s->size == 1 ? *(const uint8_t *)buf : sys_get_le16(buf);

	if (v < s->min || v > s->max) {
		return BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
	}
	/* Keep min < max so the color mapping never inverts or divides by 0. */
	if ((s == &settings_table[SET_ACCEL_MIN] && v >= light_settings.accel_max) ||
	    (s == &settings_table[SET_ACCEL_MAX] && v <= light_settings.accel_min)) {
		return BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
	}

	setting_put(s, v);
	setting_save(s);
	printk("BLE: %s = %u\n", s->key, v);
	return len;
}

static uint16_t live_accel; /* 0.1 m/s^2 */
static bool live_accel_subscribed;

static ssize_t read_live_accel(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			       void *buf, uint16_t len, uint16_t offset)
{
	uint8_t raw[2];

	sys_put_le16(live_accel, raw);
	return bt_gatt_attr_read(conn, attr, buf, len, offset, raw, sizeof(raw));
}

static void live_accel_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	live_accel_subscribed = (value == BT_GATT_CCC_NOTIFY);
}

/* Peak stats, 20 bytes little-endian (fits one notification at the default
 * MTU): u16 max |a| (0.1 m/s^2), u16 max axis (0.1 m/s^2), u32 samples,
 * u32 clipped samples, u16 events >8 g, u16 events >12 g,
 * u16 events at the 16 g limit, u16 seconds since reset.
 */
#define PEAK_LEN 20

static void peak_encode(uint8_t out[PEAK_LEN])
{
	struct peak_stats p;

	peak_get(&p);
	sys_put_le16((uint16_t)MIN(p.max_mag * 10.0f + 0.5f, 65535.0f), &out[0]);
	sys_put_le16((uint16_t)MIN(p.max_axis * 10.0f + 0.5f, 65535.0f), &out[2]);
	sys_put_le32(p.samples, &out[4]);
	sys_put_le32(p.clipped_samples, &out[8]);
	sys_put_le16(p.events_8g, &out[12]);
	sys_put_le16(p.events_12g, &out[14]);
	sys_put_le16(p.events_clipped, &out[16]);
	sys_put_le16((uint16_t)MIN(p.elapsed_ms / 1000, 65535U), &out[18]);
}

static bool peak_subscribed;

static ssize_t read_peak(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			 void *buf, uint16_t len, uint16_t offset)
{
	uint8_t raw[PEAK_LEN];

	peak_encode(raw);
	return bt_gatt_attr_read(conn, attr, buf, len, offset, raw, sizeof(raw));
}

static void peak_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	peak_subscribed = (value == BT_GATT_CCC_NOTIFY);
}

static ssize_t write_peak_reset(struct bt_conn *conn, const struct bt_gatt_attr *attr,
				const void *buf, uint16_t len, uint16_t offset,
				uint8_t flags)
{
	peak_reset();
	printk("BLE: peak stats reset\n");
	return len;
}

static ssize_t read_build(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			  void *buf, uint16_t len, uint16_t offset)
{
	return bt_gatt_attr_read(conn, attr, buf, len, offset, fw_build_id,
				 strlen(fw_build_id));
}

#define SETTING_CHRC(_uuid, _idx, _name, _cpf)                                   \
	BT_GATT_CHARACTERISTIC(_uuid, BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE,        \
			       BT_GATT_PERM_READ | BT_GATT_PERM_WRITE,               \
			       read_setting, write_setting,                          \
			       (void *)&settings_table[_idx]),                       \
	BT_GATT_CUD(_name, BT_GATT_PERM_READ),                                       \
	BT_GATT_CPF(_cpf)

/* ---------- Recording (trace.c) ----------
 * 11 (read): u32 now_ms, u32 oldest_slot, u32 newest_slot, u32 count; a slot
 *    is 10 ms of uptime. The page aligns its clock to now_ms.
 * 12 (write u32 start_slot + u16 count; notify): the lights send the records
 *    as notifications, each u32 first_slot + n x (i16 x, y, z in 0.01 m/s^2),
 *    then u32 0xFFFFFFFF to end. A new request cancels the one in progress.
 */
static ssize_t read_trace_info(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			       void *buf, uint16_t len, uint16_t offset)
{
	struct trace_info ti;
	uint8_t raw[16];

	trace_get_info(&ti);
	sys_put_le32(ti.now_ms, raw);
	sys_put_le32(ti.oldest_slot, raw + 4);
	sys_put_le32(ti.newest_slot, raw + 8);
	sys_put_le32(ti.count, raw + 12);
	return bt_gatt_attr_read(conn, attr, buf, len, offset, raw, sizeof(raw));
}

static struct k_spinlock trace_req_lock;
static uint32_t trace_req_slot, trace_req_count;
static struct bt_conn *trace_req_conn;
static atomic_t trace_req_gen;
static K_SEM_DEFINE(trace_req_sem, 0, 1);
static bool trace_subscribed;
static const struct bt_gatt_attr *trace_data_attr;

static void trace_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	trace_subscribed = (value == BT_GATT_CCC_NOTIFY);
}

static ssize_t write_trace_req(struct bt_conn *conn, const struct bt_gatt_attr *attr,
			       const void *buf, uint16_t len, uint16_t offset, uint8_t flags)
{
	if (offset != 0 || len != 6) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
	}
	k_spinlock_key_t key = k_spin_lock(&trace_req_lock);

	trace_req_slot = sys_get_le32(buf);
	trace_req_count = sys_get_le16((const uint8_t *)buf + 4);
	if (trace_req_conn) {
		bt_conn_unref(trace_req_conn);
	}
	trace_req_conn = bt_conn_ref(conn);
	atomic_inc(&trace_req_gen);
	k_spin_unlock(&trace_req_lock, key);
	k_sem_give(&trace_req_sem);
	return len;
}

#define TRACE_PER_NOTIFY_MAX 40

static int trace_notify(struct bt_conn *conn, const void *data, uint16_t len)
{
	for (int tries = 0; tries < 1000; tries++) {
		int err = bt_gatt_notify(conn, trace_data_attr, data, len);

		if (err != -ENOMEM) {
			return err;
		}
		k_msleep(2); /* TX buffers full: wait for the link */
	}
	return -ETIMEDOUT;
}

static void trace_tx(void *p1, void *p2, void *p3)
{
	static int16_t recs[TRACE_PER_NOTIFY_MAX][3];
	static uint8_t pkt[4 + TRACE_PER_NOTIFY_MAX * 6];

	while (1) {
		k_sem_take(&trace_req_sem, K_FOREVER);

		k_spinlock_key_t key = k_spin_lock(&trace_req_lock);
		uint32_t slot = trace_req_slot;
		uint32_t left = trace_req_count;
		atomic_val_t gen = atomic_get(&trace_req_gen);
		/* Take over the request's connection reference; it is released
		 * below. (A reference held past the disconnect keeps the
		 * connection object from being recycled, and advertising only
		 * restarts once it is.)
		 */
		struct bt_conn *conn = trace_req_conn;

		trace_req_conn = NULL;

		k_spin_unlock(&trace_req_lock, key);
		if (!conn) {
			continue;
		}

		uint16_t mtu = bt_gatt_get_mtu(conn);
		uint32_t per = mtu > 13 ? (mtu - 3 - 4) / 6 : 1;
		int err = 0;

		per = MIN(per, TRACE_PER_NOTIFY_MAX);
		while (left && trace_subscribed && atomic_get(&trace_req_gen) == gen) {
			uint32_t n = trace_read(slot, MIN(per, left), recs);

			if (n == 0) {
				break;
			}
			sys_put_le32(slot, pkt);
			for (uint32_t i = 0; i < n; i++) {
				sys_put_le16((uint16_t)recs[i][0], pkt + 4 + i * 6);
				sys_put_le16((uint16_t)recs[i][1], pkt + 6 + i * 6);
				sys_put_le16((uint16_t)recs[i][2], pkt + 8 + i * 6);
			}
			err = trace_notify(conn, pkt, 4 + n * 6);
			if (err) {
				break;
			}
			slot += n;
			left -= n;
		}
		if (!err && trace_subscribed && atomic_get(&trace_req_gen) == gen) {
			sys_put_le32(0xFFFFFFFF, pkt);
			(void)trace_notify(conn, pkt, 4);
		}
		bt_conn_unref(conn);
	}
}

K_THREAD_DEFINE(trace_tx_thread, 1024, trace_tx, NULL, NULL, NULL, 8, 0, 0);

BT_GATT_SERVICE_DEFINE(moose_svc,
	BT_GATT_PRIMARY_SERVICE(UUID_SERVICE),
	SETTING_CHRC(UUID_BRIGHTNESS, SET_BRIGHTNESS, "Brightness (1-255)", &cpf_level),
	SETTING_CHRC(UUID_ACCEL_MIN, SET_ACCEL_MIN, "Accel min, blue (0.1 m/s2)", &cpf_accel),
	SETTING_CHRC(UUID_ACCEL_MAX, SET_ACCEL_MAX, "Accel max, red (0.1 m/s2)", &cpf_accel),
	SETTING_CHRC(UUID_SMOOTHING, SET_SMOOTHING, "Smoothing alpha (1-100 %)", &cpf_percent),
	SETTING_CHRC(UUID_HUE_OFFSET, SET_HUE_OFFSET, "LED2 hue offset (deg)", &cpf_degree),
	BT_GATT_CHARACTERISTIC(UUID_LIVE_ACCEL, BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_READ, read_live_accel, NULL, NULL),
	BT_GATT_CCC(live_accel_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
	BT_GATT_CUD("Live accel, filtered (0.1 m/s2)", BT_GATT_PERM_READ),
	BT_GATT_CPF(&cpf_accel),
	BT_GATT_CHARACTERISTIC(UUID_PEAK, BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_READ, read_peak, NULL, NULL),
	BT_GATT_CCC(peak_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
	BT_GATT_CUD("Peak stats (see README)", BT_GATT_PERM_READ),
	BT_GATT_CHARACTERISTIC(UUID_PEAK_RESET, BT_GATT_CHRC_WRITE,
			       BT_GATT_PERM_WRITE, NULL, write_peak_reset, NULL),
	BT_GATT_CUD("Reset peak stats (write any byte)", BT_GATT_PERM_READ),
	BT_GATT_CHARACTERISTIC(UUID_BUILD, BT_GATT_CHRC_READ,
			       BT_GATT_PERM_READ, read_build, NULL, NULL),
	BT_GATT_CUD("Firmware build", BT_GATT_PERM_READ),
	BT_GATT_CHARACTERISTIC(UUID_TRACE_INFO, BT_GATT_CHRC_READ,
			       BT_GATT_PERM_READ, read_trace_info, NULL, NULL),
	BT_GATT_CUD("Recording info", BT_GATT_PERM_READ),
	BT_GATT_CHARACTERISTIC(UUID_TRACE_DATA, BT_GATT_CHRC_WRITE | BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_WRITE, NULL, write_trace_req, NULL),
	BT_GATT_CCC(trace_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
	BT_GATT_CUD("Recording data (write u32 slot + u16 count)", BT_GATT_PERM_READ),
);

static const struct bt_gatt_attr *live_accel_attr;
static const struct bt_gatt_attr *peak_attr;

void ble_report_peak(void)
{
	if (peak_subscribed && peak_attr) {
		uint8_t raw[PEAK_LEN];

		peak_encode(raw);
		(void)bt_gatt_notify(NULL, peak_attr, raw, sizeof(raw));
	}
}

void ble_report_accel(float filtered_mag)
{
	float v = filtered_mag * 10.0f + 0.5f;

	live_accel = (uint16_t)CLAMP(v, 0.0f, 65535.0f);
	if (live_accel_subscribed && live_accel_attr) {
		uint8_t raw[2];

		sys_put_le16(live_accel, raw);
		(void)bt_gatt_notify(NULL, live_accel_attr, raw, sizeof(raw));
	}
}

/* ---------- Advertising and connections ---------- */

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME,
		sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static const struct bt_data sd[] = {
	BT_DATA_BYTES(BT_DATA_UUID128_ALL, MOOSE_UUID(0)),
};

/* ~0.5 s interval: quick to find from a phone, light on the battery. */
#define ADV_PARAMS BT_LE_ADV_PARAM(BT_LE_ADV_OPT_CONN, 0x0320, 0x0390, NULL)

static void adv_start(struct k_work *work)
{
	int err = bt_le_adv_start(ADV_PARAMS, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));

	if (err && err != -EALREADY) {
		printk("BLE: advertising failed: %d\n", err);
	}
}

static K_WORK_DEFINE(adv_work, adv_start);

static void on_connected(struct bt_conn *conn, uint8_t err)
{
	if (!err) {
		printk("BLE: connected\n");
	}
}

static void on_disconnected(struct bt_conn *conn, uint8_t reason)
{
	printk("BLE: disconnected (0x%02x)\n", reason);
	live_accel_subscribed = false;
	peak_subscribed = false;
	trace_subscribed = false;

	/* Drop a download request that hasn't started yet (it holds a reference). */
	k_spinlock_key_t key = k_spin_lock(&trace_req_lock);
	struct bt_conn *pending = trace_req_conn;

	trace_req_conn = NULL;
	atomic_inc(&trace_req_gen);
	k_spin_unlock(&trace_req_lock, key);
	if (pending) {
		bt_conn_unref(pending);
	}
}

/* The connection object is free again: advertise for the next one. */
static void on_recycled(void)
{
	k_work_submit(&adv_work);
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = on_connected,
	.disconnected = on_disconnected,
	.recycled = on_recycled,
};

int ble_start(void)
{
	int err = bt_enable(NULL);

	if (err) {
		printk("BLE: enable failed: %d\n", err);
		return err;
	}

	live_accel_attr = bt_gatt_find_by_uuid(moose_svc.attrs, moose_svc.attr_count,
					       UUID_LIVE_ACCEL);
	peak_attr = bt_gatt_find_by_uuid(moose_svc.attrs, moose_svc.attr_count, UUID_PEAK);
	trace_data_attr = bt_gatt_find_by_uuid(moose_svc.attrs, moose_svc.attr_count,
					       UUID_TRACE_DATA);
	k_work_submit(&adv_work);
	return 0;
}
