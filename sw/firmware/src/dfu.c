/*
 * BLE firmware updates (MCUmgr SMP, from the tuner page) with MCUboot.
 *
 * - An update is received into slot 1 while the lights keep running. Only a
 *   complete image with a valid signature gets installed; a failed transfer
 *   changes nothing.
 * - Installing: the page asks for a reset, MCUboot swaps the new image in
 *   (the LEDs hold dim white meanwhile) and starts it as a test.
 * - The new build confirms itself once it has started (dfu_confirm(), called
 *   from main after the IMU and BLE are up). If it never gets that far, the
 *   next reset swaps the previous build back in.
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/mgmt/mcumgr/mgmt/callbacks.h>

#include "light_settings.h"
#include "peak.h"

#define UPDATE_R 24 /* dim white = update in progress */
#define UPDATE_G 24
#define UPDATE_B 24

static enum mgmt_cb_return on_mgmt_event(uint32_t event, enum mgmt_cb_return prev_status,
					 int32_t *rc, uint16_t *group, bool *abort_more,
					 void *data, size_t data_size)
{
	switch (event) {
	case MGMT_EVT_OP_IMG_MGMT_DFU_STARTED:
		printk("Update: receiving\n");
		leds_hold(UPDATE_R, UPDATE_G, UPDATE_B);
		break;
	case MGMT_EVT_OP_IMG_MGMT_DFU_STOPPED:
		printk("Update: stopped\n");
		leds_release();
		break;
	case MGMT_EVT_OP_IMG_MGMT_DFU_PENDING:
		printk("Update: received, installs on reset\n");
		break;
	case MGMT_EVT_OP_OS_MGMT_RESET:
		printk("Update: resetting to install\n");
		leds_hold(UPDATE_R, UPDATE_G, UPDATE_B);
		peak_save();
		break;
	default:
		break;
	}
	return MGMT_CB_OK;
}

static struct mgmt_callback img_cb = {
	.callback = on_mgmt_event,
	.event_id = MGMT_EVT_OP_IMG_MGMT_DFU_STARTED | MGMT_EVT_OP_IMG_MGMT_DFU_STOPPED |
		    MGMT_EVT_OP_IMG_MGMT_DFU_PENDING,
};

static struct mgmt_callback reset_cb = {
	.callback = on_mgmt_event,
	.event_id = MGMT_EVT_OP_OS_MGMT_RESET,
};

void dfu_init(void)
{
	mgmt_callback_register(&img_cb);
	mgmt_callback_register(&reset_cb);
}

void dfu_confirm(void)
{
	if (boot_is_img_confirmed()) {
		return;
	}
	int err = boot_write_img_confirmed();

	printk("Update: new build %s (%d)\n", err ? "NOT confirmed" : "confirmed", err);
}
