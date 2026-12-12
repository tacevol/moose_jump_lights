/*
 * Moose jump lights, v2 firmware (Zephyr / nRF Connect SDK).
 *
 * - Samples the onboard IMU at ~1 kHz (+/-16 g) in its own thread, recording
 *   peak acceleration (peak.c); the lights update at 100 Hz from it.
 * - Drives two WS2812B LEDs with v1's "LED mode 3": low-pass filtered
 *   acceleration magnitude mapped to hue (blue at rest -> red at high
 *   effort), LED2 shown 180 degrees from LED1 (complementary).
 * - Soft power: hold S1 for 0.5 s to enter System OFF; press S1 to wake.
 *   LEDs come on immediately at boot, so a wake press gets instant feedback.
 * - BLE: settings tunable from a phone and saved to flash (ble_settings.c).
 */

#include <math.h>
#include <string.h>

#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/led_strip.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/poweroff.h>
#include <zephyr/sys/reboot.h>
#include <hal/nrf_power.h>
#include <helpers/nrfx_ram_ctrl.h>
#include <zephyr/sys/printk.h>

#include "light_settings.h"
#include "peak.h"

#define SAMPLE_PERIOD_MS 10   /* light update rate: ~100 Hz, same as v1 */
#define IMU_ODR_HZ       1666 /* sensor output rate */
#define SAMPLER_PERIOD_US 1000 /* read the sensor at ~1 kHz for peaks */
#define PEAK_REPORT_EVERY 100 /* peak stats to the phone every N loops (1 s) */
#define LONG_PRESS_MS    500  /* hold S1 this long to power off */
#define PRINT_EVERY      50   /* print a reading every N samples (0.5 s) */
#define BLE_REPORT_EVERY 10   /* live accel to the phone every N samples (0.1 s) */

#define STRIP_NODE DT_ALIAS(led_strip)
#define NUM_LEDS   DT_PROP(STRIP_NODE, chain_length)

static const struct device *const strip = DEVICE_DT_GET(STRIP_NODE);
static const struct device *const imu = DEVICE_DT_GET_ONE(st_lsm6dsl);
static const struct gpio_dt_spec button = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static const struct device *const console = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

static struct led_rgb pixels[NUM_LEDS];

/* Full-saturation HSV -> RGB. hue in degrees, value 0..255. */
static struct led_rgb hue_to_rgb(float hue, uint8_t value)
{
	hue = fmodf(hue, 360.0f);
	if (hue < 0.0f) {
		hue += 360.0f;
	}

	float x = 1.0f - fabsf(fmodf(hue / 60.0f, 2.0f) - 1.0f);
	float r = 0.0f, g = 0.0f, b = 0.0f;

	switch ((int)(hue / 60.0f)) {
	case 0: r = 1.0f; g = x; break;
	case 1: r = x; g = 1.0f; break;
	case 2: g = 1.0f; b = x; break;
	case 3: g = x; b = 1.0f; break;
	case 4: r = x; b = 1.0f; break;
	default: r = 1.0f; b = x; break;
	}

	return (struct led_rgb){
		.r = (uint8_t)(r * value),
		.g = (uint8_t)(g * value),
		.b = (uint8_t)(b * value),
	};
}

/* Set before rebooting or powering off so the main loop stops repainting:
 * WS2812s keep showing their last color for as long as they have power.
 */
static atomic_t leds_frozen;

static void leds_fill(uint8_t r, uint8_t g, uint8_t b)
{
	for (int i = 0; i < NUM_LEDS; i++) {
		pixels[i] = (struct led_rgb){ .r = r, .g = g, .b = b };
	}
	led_strip_update_rgb(strip, pixels, NUM_LEDS);
}

static void leds_off(void)
{
	leds_fill(0, 0, 0);
}

/* v1 "LED mode 3", parameters from light_settings. Returns the filtered
 * magnitude.
 */
static float leds_update(float accel_mag)
{
	static float filtered = 9.81f;

	/* Copy once: BLE writes can change the settings at any time. */
	struct light_settings cfg = light_settings;
	float alpha = cfg.smoothing / 100.0f;
	float mag_min = cfg.accel_min / 10.0f;
	float mag_max = cfg.accel_max / 10.0f;

	filtered = alpha * accel_mag + (1.0f - alpha) * filtered;

	float t = 0.0f;

	if (mag_max > mag_min) {
		t = CLAMP((filtered - mag_min) / (mag_max - mag_min), 0.0f, 1.0f);
	}

	float hue = 240.0f - 240.0f * t;

	if (atomic_get(&leds_frozen)) {
		return filtered;
	}
	pixels[0] = hue_to_rgb(hue, cfg.brightness);
	pixels[1] = hue_to_rgb(hue + cfg.hue_offset, cfg.brightness);
	led_strip_update_rgb(strip, pixels, NUM_LEDS);
	return filtered;
}

#define IMU_BOOT_MS 50 /* LSM6DS3TR-C turn-on time is up to 35 ms */

static int imu_setup(void)
{
	/* Driver init is deferred (see the board overlay) until the IMU has
	 * had time to boot after its power switch turned on.
	 */
	k_msleep(IMU_BOOT_MS);

	int err = device_init(imu);

	if (err && err != -EALREADY) {
		printk("IMU init failed: %d\n", err);
		return err;
	}

	struct sensor_value odr = { .val1 = IMU_ODR_HZ };
	struct sensor_value fs;

	sensor_g_to_ms2(16, &fs);

	if (sensor_attr_set(imu, SENSOR_CHAN_ACCEL_XYZ,
			    SENSOR_ATTR_SAMPLING_FREQUENCY, &odr) < 0) {
		printk("IMU: could not set ODR\n");
	}
	if (sensor_attr_set(imu, SENSOR_CHAN_ACCEL_XYZ,
			    SENSOR_ATTR_FULL_SCALE, &fs) < 0) {
		printk("IMU: could not set full scale\n");
	}
	return 0;
}

static int imu_read(float *ax, float *ay, float *az)
{
	struct sensor_value a[3];
	int err = sensor_sample_fetch_chan(imu, SENSOR_CHAN_ACCEL_XYZ);

	if (err == 0) {
		err = sensor_channel_get(imu, SENSOR_CHAN_ACCEL_XYZ, a);
	}
	if (err) {
		return err;
	}

	*ax = sensor_value_to_float(&a[0]);
	*ay = sensor_value_to_float(&a[1]);
	*az = sensor_value_to_float(&a[2]);
	return 0;
}

/* ---------- 1 kHz sampler: peaks + latest sample for the lights ---------- */

#define SAMPLER_PRIORITY 5 /* above main (CONFIG_MAIN_THREAD_PRIORITY=7) */

K_THREAD_STACK_DEFINE(sampler_stack, 1536);
static struct k_thread sampler_thread;
static struct k_spinlock latest_lock;
static float latest[3];
static bool latest_valid;
static int sampler_err;

static void sampler(void *p1, void *p2, void *p3)
{
	struct k_timer tick;

	k_timer_init(&tick, NULL, NULL);
	k_timer_start(&tick, K_USEC(SAMPLER_PERIOD_US), K_USEC(SAMPLER_PERIOD_US));

	while (1) {
		float a[3];

		k_timer_status_sync(&tick);
		sampler_err = imu_read(&a[0], &a[1], &a[2]);
		if (sampler_err) {
			continue;
		}
		peak_update(a[0], a[1], a[2]);

		k_spinlock_key_t key = k_spin_lock(&latest_lock);

		memcpy(latest, a, sizeof(latest));
		latest_valid = true;
		k_spin_unlock(&latest_lock, key);
	}
}

static bool latest_get(float a[3])
{
	k_spinlock_key_t key = k_spin_lock(&latest_lock);
	bool valid = latest_valid;

	memcpy(a, latest, sizeof(latest));
	k_spin_unlock(&latest_lock, key);
	return valid;
}

static void print_peak(void)
{
	struct peak_stats p;

	peak_get(&p);
	printk("Peak: |a| %.1f g, axis %.1f g; events >8 g: %u, >12 g: %u, "
	       "hit 16 g limit: %u (%u samples); %u samples in %u s (%u Hz)\n",
	       (double)(p.max_mag / G_MS2), (double)(p.max_axis / G_MS2),
	       p.events_8g, p.events_12g, p.events_clipped, p.clipped_samples,
	       p.samples, p.elapsed_ms / 1000,
	       p.elapsed_ms ? (unsigned int)(p.samples * 1000ULL / p.elapsed_ms) : 0);
}

static void wait_for_release(void)
{
	while (gpio_pin_get_dt(&button) > 0) {
		k_msleep(10);
	}
	k_msleep(50); /* debounce */
}

static int64_t leds_on_ms; /* uptime when the LEDs first lit, for the banner */

/* Boot never waits for a terminal (that would delay the LEDs on battery).
 * Instead, print the status banner whenever a terminal opens the port (DTR).
 */
static void print_banner_on_connect(void)
{
	static uint32_t last_dtr;
	uint32_t dtr = 0;

	uart_line_ctrl_get(console, UART_LINE_CTRL_DTR, &dtr);
	if (dtr && !last_dtr) {
		struct light_settings cfg = light_settings;

		printk("\n=== Moose lights (build %s) ===\n"
		       "LEDs on %lld ms after boot. Hold S1 %d ms to power off; "
		       "send BOOTLOADER for the bootloader.\n"
		       "BLE name \"%s\". Settings: brightness %u, accel %u..%u (0.1 m/s^2), "
		       "smoothing %u%%, hue offset %u deg\n",
		       fw_build_id, leds_on_ms, LONG_PRESS_MS, CONFIG_BT_DEVICE_NAME,
		       cfg.brightness, cfg.accel_min, cfg.accel_max,
		       cfg.smoothing, cfg.hue_offset);
		print_peak();
	}
	last_dtr = dtr;
}

/* Serial commands (a whole word + newline, so stray bytes from hosts probing
 * new serial ports, e.g. ModemManager's AT commands, can't trigger them):
 *   BOOTLOADER  reboot into the UF2 bootloader (the XIAO-SENSE drive)
 *   OTADFU      reboot into the bootloader's BLE update mode
 */
#define UF2_BOOTLOADER_MAGIC 0x57
#define OTA_DFU_MAGIC        0xA8 /* Adafruit bootloader DFU_MAGIC_OTA_RESET */

/*
 * After a BLE update the Adafruit bootloader jumps straight into the app
 * without a reset, leaving the chip as its SoftDevice left it, and Zephyr
 * hangs during startup. So before entering BLE update mode, leave a marker in
 * GPREGRET2 (kept across resets, never touched by the bootloader); the first
 * boot that sees it clears it and does one clean reset.
 */
#define OTA_PENDING_MARKER 0x5A

static int clean_boot_after_ota(void)
{
	if (nrf_power_gpregret_get(NRF_POWER, 1) == OTA_PENDING_MARKER) {
		nrf_power_gpregret_set(NRF_POWER, 1, 0);
		NVIC_SystemReset();
	}
	return 0;
}

SYS_INIT(clean_boot_after_ota, EARLY, 0);

void reboot_to_bootloader(uint8_t magic)
{
	printk("Rebooting into the bootloader (%s)\n",
	       magic == OTA_DFU_MAGIC ? "BLE update mode" : "UF2 drive");
	atomic_set(&leds_frozen, 1);
	k_msleep(20); /* let an in-progress repaint finish */
	if (magic == OTA_DFU_MAGIC) {
		/* The LEDs hold this through the update: dim white = update mode. */
		leds_fill(24, 24, 24);
	} else {
		leds_off();
	}
	peak_save();
	k_msleep(100);
	if (magic == OTA_DFU_MAGIC) {
		nrf_power_gpregret_set(NRF_POWER, 1, OTA_PENDING_MARKER);
	}
	nrf_power_gpregret_set(NRF_POWER, 0, magic);
	sys_reboot(SYS_REBOOT_COLD);
}

static void check_console_command(void)
{
	static char line[16];
	static size_t len;
	unsigned char c;

	while (uart_poll_in(console, &c) == 0) {
		if (c == '\r' || c == '\n') {
			line[len] = '\0';
			if (strcmp(line, "BOOTLOADER") == 0) {
				reboot_to_bootloader(UF2_BOOTLOADER_MAGIC);
			} else if (strcmp(line, "OTADFU") == 0) {
				reboot_to_bootloader(OTA_DFU_MAGIC);
			}
			len = 0;
		} else if (len < sizeof(line) - 1) {
			line[len++] = c;
		} else {
			len = 0; /* too long: not a command */
		}
	}
}

#if defined(CONFIG_BOARD_XIAO_BLE)
/*
 * The XIAO's Adafruit UF2 bootloader (0.6.1) waits 500 ms on every boot,
 * including a wake from System OFF, to detect a reset double-tap. It skips the
 * wait when this magic is in RAM (src/main.c, DFU_DBL_RESET_APP), so leave it
 * there and retain that RAM section through System OFF (~30 nA).
 *
 * Zephyr's sys_poweroff() turns off all RAM retention first, so enter System
 * OFF directly. Double-tap still works: the bootloader clears the magic.
 */
#define UF2_DBL_RESET_MEM ((volatile uint32_t *)0x20007F7C)
#define UF2_DBL_RESET_APP 0x4ee5677eU

static FUNC_NORETURN void system_off_fast_wake(void)
{
	(void)irq_lock();
	*UF2_DBL_RESET_MEM = UF2_DBL_RESET_APP;
	nrfx_ram_ctrl_retention_enable_set((void const *)UF2_DBL_RESET_MEM,
					   sizeof(uint32_t), true);
	nrf_power_system_off(NRF_POWER);
	for (;;) {
	}
}
#endif

static void power_off(void)
{
	printk("Powering off (press S1 to wake)\n");
	atomic_set(&leds_frozen, 1);
	k_msleep(20);
	leds_off();
	peak_save();

	/* SENSE wakes on the level, so arm it only once S1 is released. */
	wait_for_release();
	gpio_pin_interrupt_configure_dt(&button, GPIO_INT_LEVEL_ACTIVE);

	/* TODO(v2 board): drive LED data low, then open the LED load switch
	 * (P0.28), and power down the IMU or set wake-on-motion.
	 */
#if defined(CONFIG_BOARD_XIAO_BLE)
	system_off_fast_wake();
#else
	sys_poweroff();
#endif
}

/* Debug aid: read the IMU's WHO_AM_I directly, bypassing the driver. */
static void imu_probe(void)
{
	const struct device *bus = DEVICE_DT_GET(DT_BUS(DT_NODELABEL(lsm6ds3tr_c)));
	uint8_t id = 0;
	int err = i2c_reg_read_byte(bus, DT_REG_ADDR(DT_NODELABEL(lsm6ds3tr_c)),
				    0x0F, &id);

	printk("  raw I2C probe: err=%d WHO_AM_I=0x%02x (expect 0x6a)\n", err, id);
}

/* Boot messages are lost if no terminal is open yet, so repeat fatal ones.
 * Still listens for BOOTLOADER so a stuck board can be reflashed without a double-tap.
 */
static void fatal(const char *msg, bool probe_imu)
{
	while (1) {
		printk("FATAL: %s\n", msg);
		if (probe_imu) {
			imu_probe();
		}
		for (int i = 0; i < 100; i++) {
			check_console_command();
			k_msleep(10);
		}
	}
}

int main(void)
{
	if (!device_is_ready(strip)) {
		fatal("LED strip (SPI) not ready", false);
	}
	if (!gpio_is_ready_dt(&button)) {
		fatal("button GPIO not ready", false);
	}
	gpio_pin_configure_dt(&button, GPIO_INPUT);

	/* Light up first, at the resting color, so a wake press gets instant
	 * feedback; the IMU and BLE start after that.
	 */
	light_settings_load();
	leds_update(SENSOR_G / 1000000.0f);
	leds_on_ms = k_uptime_get();

	if (imu_setup() < 0) {
		fatal("IMU not ready", true);
	}
	peak_load();
	k_thread_create(&sampler_thread, sampler_stack,
			K_THREAD_STACK_SIZEOF(sampler_stack), sampler,
			NULL, NULL, NULL, SAMPLER_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&sampler_thread, "imu_sampler");
	ble_start();

	/* The press that woke us (or a press held through boot) must be
	 * released before a long press can power off again.
	 */
	bool armed = false;
	uint32_t held_ms = 0;
	uint32_t n = 0;

	while (1) {
		float a[3];

		if (!latest_get(a)) {
			if (++n % PRINT_EVERY == 0) {
				printk("No IMU samples yet (last error %d)\n", sampler_err);
			}
		} else {
			float mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
			float filtered = leds_update(mag);

			++n;
			if (n % BLE_REPORT_EVERY == 0) {
				ble_report_accel(filtered);
			}
			if (n % PEAK_REPORT_EVERY == 0) {
				ble_report_peak();
			}
			if (n % PRINT_EVERY == 0) {
				printk("a = %7.2f %7.2f %7.2f  |a| = %6.2f m/s^2\n",
				       (double)a[0], (double)a[1], (double)a[2],
				       (double)mag);
			}
			if (n % (PRINT_EVERY * 10) == 0) {
				print_peak();
			}
		}

		if (gpio_pin_get_dt(&button) > 0) {
			held_ms += SAMPLE_PERIOD_MS;
			if (armed && held_ms >= LONG_PRESS_MS) {
				power_off();
			}
		} else {
			armed = true;
			held_ms = 0;
		}

		peak_maybe_save();
		print_banner_on_connect();
		check_console_command();
		k_msleep(SAMPLE_PERIOD_MS);
	}
	return 0;
}
