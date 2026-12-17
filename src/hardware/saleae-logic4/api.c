/*
 * This file is part of the libsigrok project.
 *
 * Copyright (C) 2026 Simen Svale Skogsrud
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <config.h>
#include <glib.h>
#include <libusb.h>
#include <string.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"
#include "protocol.h"

static const uint32_t scanopts[] = {
	SR_CONF_CONN,
};

static const uint32_t drvopts[] = {
	SR_CONF_LOGIC_ANALYZER,
};

static const uint32_t devopts[] = {
	SR_CONF_CONTINUOUS,
	SR_CONF_CONN | SR_CONF_GET,
	SR_CONF_LIMIT_SAMPLES | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_LIMIT_MSEC | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_SAMPLERATE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_TRIGGER_MATCH | SR_CONF_LIST,
	SR_CONF_CAPTURE_RATIO | SR_CONF_GET | SR_CONF_SET,
};

static const int32_t trigger_matches[] = {
	SR_TRIGGER_ZERO,
	SR_TRIGGER_ONE,
	SR_TRIGGER_RISING,
	SR_TRIGGER_FALLING,
	SR_TRIGGER_EDGE,
};

static const char *channel_names_logic[] = {
	"D0", "D1", "D2", "D3",
};

static const char *channel_names_analog[] = {
	"A0",
};

/*
 * All rates are exact integer divisors of the 48 MHz FX2 GPIF clock
 * (div = 48 MHz / rate, valid firmware range 3..255).
 * Logic 2 exposes 1, 3, 6, and 12 MHz; mixed analog mode runs at 6 MHz.
 */
static const uint64_t samplerates[] = {
	SR_KHZ(200),
	SR_KHZ(250),
	SR_KHZ(500),
	SR_MHZ(1),
	SR_MHZ(2),
	SR_MHZ(3),
	SR_MHZ(4),
	SR_MHZ(6),
	SR_MHZ(8),
	SR_MHZ(12),
};

static GSList *scan(struct sr_dev_driver *di, GSList *options)
{
	struct drv_context *drvc;
	struct dev_context *devc;
	struct sr_dev_inst *sdi;
	struct sr_usb_dev_inst *usb;
	struct sr_channel *ch;
	struct sr_channel_group *cg;
	struct sr_config *src;
	GSList *l, *devices, *conn_devices;
	struct libusb_device_descriptor des;
	libusb_device **devlist;
	unsigned int i, j;
	const char *conn;
	char connection_id[64];
	int ret;

	drvc = di->context;

	conn = NULL;
	for (l = options; l; l = l->next) {
		src = l->data;
		switch (src->key) {
		case SR_CONF_CONN:
			conn = g_variant_get_string(src->data, NULL);
			break;
		}
	}
	if (conn)
		conn_devices = sr_usb_find(drvc->sr_ctx->libusb_ctx, conn);
	else
		conn_devices = NULL;

	devices = NULL;
	if (libusb_get_device_list(drvc->sr_ctx->libusb_ctx, &devlist) < 0) {
		g_slist_free_full(conn_devices,
			(GDestroyNotify)sr_usb_dev_inst_free);
		return NULL;
	}

	for (i = 0; devlist[i]; i++) {
		if (conn) {
			for (l = conn_devices; l; l = l->next) {
				usb = l->data;
				if (usb->bus ==
				    libusb_get_bus_number(devlist[i]) &&
				    usb->address ==
				    libusb_get_device_address(devlist[i]))
					break;
			}
			if (!l)
				continue;
		}

		if (libusb_get_device_descriptor(devlist[i], &des) != 0)
			continue;

		if (des.idVendor != LOGIC4_VID || des.idProduct != LOGIC4_PID)
			continue;

		if (usb_get_port_path(devlist[i], connection_id,
		    sizeof(connection_id)) < 0)
			continue;

		sdi = g_malloc0(sizeof(struct sr_dev_inst));
		sdi->status = SR_ST_INITIALIZING;
		sdi->vendor = g_strdup("Saleae");
		sdi->model = g_strdup("Logic 4");
		sdi->connection_id = g_strdup(connection_id);
		sdi->inst_type = SR_INST_USB;

		/*
		 * Logic channels in a "Logic" channel group, enabled by
		 * default.
		 */
		cg = sr_channel_group_new(sdi, "Logic", NULL);
		for (j = 0; j < ARRAY_SIZE(channel_names_logic); j++) {
			ch = sr_channel_new(sdi, j, SR_CHANNEL_LOGIC, TRUE,
				channel_names_logic[j]);
			cg->channels = g_slist_append(cg->channels, ch);
		}

		/*
		 * Analog channel A0 (shares physical pin with D0). Disabled by
		 * default so digital captures run at any supported samplerate
		 * without forcing 6 MHz mixed mode.
		 */
		for (j = 0; j < ARRAY_SIZE(channel_names_analog); j++) {
			ch = sr_channel_new(sdi,
				ARRAY_SIZE(channel_names_logic) + j,
				SR_CHANNEL_ANALOG, FALSE,
				channel_names_analog[j]);
			cg = sr_channel_group_new(sdi,
				channel_names_analog[j], NULL);
			cg->channels = g_slist_append(NULL, ch);
		}

		devc = g_malloc0(sizeof(struct dev_context));
		sr_sw_limits_init(&devc->limits);
		devc->cur_samplerate = SR_MHZ(1);
		sdi->priv = devc;
		devices = g_slist_append(devices, sdi);

		if (logic4_check_conf_profile(devlist[i])) {
			sr_dbg("Found a configured Saleae Logic 4 device.");
			sdi->status = SR_ST_INACTIVE;
			sdi->conn = sr_usb_dev_inst_new(
				libusb_get_bus_number(devlist[i]),
				libusb_get_device_address(devlist[i]), NULL);
		} else {
			ret = ezusb_upload_firmware(drvc->sr_ctx, devlist[i],
				USB_CONFIGURATION, FX2_FIRMWARE);
			if (ret == SR_OK) {
				devc->fw_updated = g_get_monotonic_time();
			} else {
				sr_err("Firmware upload failed, name %s.",
					FX2_FIRMWARE);
			}
			sdi->conn = sr_usb_dev_inst_new(
				libusb_get_bus_number(devlist[i]), 0xff, NULL);
		}
	}

	libusb_free_device_list(devlist, 1);
	g_slist_free_full(conn_devices, (GDestroyNotify)sr_usb_dev_inst_free);

	return std_scan_complete(di, devices);
}

static void clear_helper(struct dev_context *devc)
{
	g_slist_free(devc->enabled_analog_channels);
	devc->enabled_analog_channels = NULL;
}

static int dev_clear(const struct sr_dev_driver *di)
{
	return std_dev_clear_with_callback(di,
		(std_dev_clear_callback)clear_helper);
}

static int logic4_dev_open(struct sr_dev_inst *sdi)
{
	struct sr_dev_driver *di;
	struct drv_context *drvc;
	struct sr_usb_dev_inst *usb;
	struct libusb_device_descriptor des;
	libusb_device **devlist;
	int ret, i, device_count;
	char connection_id[64];

	di = sdi->driver;
	drvc = di->context;
	usb = sdi->conn;
	ret = SR_ERR;

	device_count = libusb_get_device_list(drvc->sr_ctx->libusb_ctx,
		&devlist);
	if (device_count < 0) {
		sr_err("Failed to get device list: %s.",
			libusb_error_name(device_count));
		return SR_ERR;
	}

	for (i = 0; i < device_count; i++) {
		if (libusb_get_device_descriptor(devlist[i], &des) != 0)
			continue;

		if (des.idVendor != LOGIC4_VID || des.idProduct != LOGIC4_PID)
			continue;

		if (sdi->status == SR_ST_INITIALIZING ||
		    sdi->status == SR_ST_INACTIVE) {
			if (usb_get_port_path(devlist[i], connection_id,
			    sizeof(connection_id)) < 0)
				continue;
			if (strcmp(sdi->connection_id, connection_id) != 0)
				continue;
		}

		/* Ensure the device has re-enumerated with Logic 4 firmware. */
		if (!logic4_check_conf_profile(devlist[i]))
			continue;

		ret = libusb_open(devlist[i], &usb->devhdl);
		if (ret != 0) {
			sr_err("Failed to open device: %s.",
				libusb_error_name(ret));
			ret = SR_ERR;
			break;
		}

		if (usb->address == 0xff)
			usb->address = libusb_get_device_address(devlist[i]);

		ret = libusb_claim_interface(usb->devhdl, USB_INTERFACE);
		if (ret == LIBUSB_ERROR_BUSY) {
			sr_err("Unable to claim USB interface. Another "
				"program or driver has already claimed it.");
			ret = SR_ERR;
			break;
		} else if (ret == LIBUSB_ERROR_NO_DEVICE) {
			sr_err("Device has been disconnected.");
			ret = SR_ERR;
			break;
		} else if (ret != 0) {
			sr_err("Unable to claim interface: %s.",
				libusb_error_name(ret));
			ret = SR_ERR;
			break;
		}

		ret = logic4_init_device(sdi);
		if (ret != SR_OK) {
			sr_err("Failed to initialise Saleae Logic 4.");
			break;
		}

		sr_info("Opened device on %d.%d (logical) / %s (physical), "
			"interface %d.", usb->bus, usb->address,
			sdi->connection_id, USB_INTERFACE);

		ret = SR_OK;
		break;
	}

	libusb_free_device_list(devlist, 1);

	if (ret != SR_OK) {
		if (usb->devhdl) {
			libusb_release_interface(usb->devhdl, USB_INTERFACE);
			libusb_close(usb->devhdl);
			usb->devhdl = NULL;
		}
		return SR_ERR;
	}

	return SR_OK;
}

static int logic4_reload_firmware(struct sr_dev_inst *sdi)
{
	struct sr_dev_driver *di;
	struct drv_context *drvc;
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;
	struct libusb_device_descriptor des;
	libusb_device **devlist;
	int i, device_count, ret;
	char connection_id[64];

	di = sdi->driver;
	drvc = di->context;
	devc = sdi->priv;
	usb = sdi->conn;
	ret = SR_ERR;

	device_count = libusb_get_device_list(drvc->sr_ctx->libusb_ctx,
		&devlist);
	if (device_count < 0)
		return SR_ERR;

	for (i = 0; i < device_count; i++) {
		if (libusb_get_device_descriptor(devlist[i], &des) != 0)
			continue;
		if (des.idVendor != LOGIC4_VID || des.idProduct != LOGIC4_PID)
			continue;
		if (usb_get_port_path(devlist[i], connection_id,
		    sizeof(connection_id)) < 0)
			continue;
		if (strcmp(sdi->connection_id, connection_id) != 0)
			continue;

		ret = ezusb_upload_firmware(drvc->sr_ctx, devlist[i],
			USB_CONFIGURATION, FX2_FIRMWARE);
		if (ret == SR_OK) {
			devc->fw_updated = g_get_monotonic_time();
			usb->address = 0xff;
		}
		break;
	}

	libusb_free_device_list(devlist, 1);

	return ret;
}

static int wait_for_renumeration(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	int ret;
	int64_t timediff_us, timediff_ms;

	devc = sdi->priv;
	ret = SR_ERR;

	sr_info("Waiting for device to reset.");
	g_usleep(300 * 1000);
	timediff_ms = 0;
	while (timediff_ms < MAX_RENUM_DELAY_MS) {
		ret = logic4_dev_open(sdi);
		if (ret == SR_OK)
			break;
		g_usleep(100 * 1000);

		timediff_us = g_get_monotonic_time() - devc->fw_updated;
		timediff_ms = timediff_us / 1000;
		sr_spew("Waited %" PRIi64 "ms.", timediff_ms);
	}
	if (ret != SR_OK) {
		sr_err("Device failed to renumerate.");
		return SR_ERR;
	}
	sr_info("Device came back after %" PRIi64 "ms.", timediff_ms);
	devc->fw_updated = 0;

	return SR_OK;
}

static int dev_open(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	int ret;

	devc = sdi->priv;

	if (devc->fw_updated > 0) {
		ret = wait_for_renumeration(sdi);
	} else {
		sr_info("Firmware upload was not needed.");
		ret = logic4_dev_open(sdi);
		if (ret != SR_OK) {
			sr_warn("Device did not respond; reloading FX2 "
				"firmware to recover.");
			if (logic4_reload_firmware(sdi) == SR_OK)
				ret = wait_for_renumeration(sdi);
		}
	}

	if (ret != SR_OK) {
		sr_err("Unable to open device.");
		return SR_ERR;
	}

	if (devc->cur_samplerate == 0)
		devc->cur_samplerate = SR_MHZ(1);

	return SR_OK;
}

static int dev_close(struct sr_dev_inst *sdi)
{
	struct sr_usb_dev_inst *usb;

	usb = sdi->conn;
	if (!usb->devhdl)
		return SR_ERR_BUG;

	sr_info("Closing device on %d.%d (logical) / %s (physical), "
		"interface %d.", usb->bus, usb->address,
		sdi->connection_id, USB_INTERFACE);
	libusb_release_interface(usb->devhdl, USB_INTERFACE);
	libusb_close(usb->devhdl);
	usb->devhdl = NULL;

	return SR_OK;
}

static int config_get(uint32_t key, GVariant **data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	struct sr_usb_dev_inst *usb;

	(void)cg;

	if (!sdi)
		return SR_ERR_ARG;

	devc = sdi->priv;

	switch (key) {
	case SR_CONF_CONN:
		if (!sdi->conn)
			return SR_ERR_ARG;
		usb = sdi->conn;
		if (usb->address == 0xff)
			return SR_ERR;
		*data = g_variant_new_printf("%d.%d", usb->bus, usb->address);
		break;
	case SR_CONF_SAMPLERATE:
		*data = g_variant_new_uint64(devc->cur_samplerate);
		break;
	case SR_CONF_CAPTURE_RATIO:
		*data = g_variant_new_uint64(devc->capture_ratio);
		break;
	case SR_CONF_LIMIT_SAMPLES:
	case SR_CONF_LIMIT_MSEC:
		return sr_sw_limits_config_get(&devc->limits, key, data);
	default:
		return SR_ERR_NA;
	}

	return SR_OK;
}

static int config_set(uint32_t key, GVariant *data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	uint64_t ratio;
	int idx;

	(void)cg;

	if (!sdi)
		return SR_ERR_ARG;

	devc = sdi->priv;

	switch (key) {
	case SR_CONF_SAMPLERATE:
		idx = std_u64_idx(data, ARRAY_AND_SIZE(samplerates));
		if (idx < 0)
			return SR_ERR_ARG;
		devc->cur_samplerate = samplerates[idx];
		break;
	case SR_CONF_CAPTURE_RATIO:
		ratio = g_variant_get_uint64(data);
		if (ratio > 100)
			return SR_ERR_ARG;
		devc->capture_ratio = ratio;
		break;
	case SR_CONF_LIMIT_SAMPLES:
	case SR_CONF_LIMIT_MSEC:
		return sr_sw_limits_config_set(&devc->limits, key, data);
	default:
		return SR_ERR_NA;
	}

	return SR_OK;
}

static int config_list(uint32_t key, GVariant **data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	if (cg)
		return SR_ERR_NA;

	switch (key) {
	case SR_CONF_SCAN_OPTIONS:
	case SR_CONF_DEVICE_OPTIONS:
		return STD_CONFIG_LIST(key, data, sdi, cg,
			scanopts, drvopts, devopts);
	case SR_CONF_SAMPLERATE:
		*data = std_gvar_samplerates(ARRAY_AND_SIZE(samplerates));
		break;
	case SR_CONF_TRIGGER_MATCH:
		*data = std_gvar_array_i32(ARRAY_AND_SIZE(trigger_matches));
		break;
	default:
		return SR_ERR_NA;
	}

	return SR_OK;
}

static int configure_channels(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	const GSList *l;
	struct sr_channel *ch;

	devc = sdi->priv;

	g_slist_free(devc->enabled_analog_channels);
	devc->enabled_analog_channels = NULL;
	devc->logic_enabled = FALSE;
	devc->analog_enabled = FALSE;

	for (l = sdi->channels; l; l = l->next) {
		ch = l->data;
		if (!ch->enabled)
			continue;
		if (ch->type == SR_CHANNEL_LOGIC) {
			devc->logic_enabled = TRUE;
		} else if (ch->type == SR_CHANNEL_ANALOG) {
			devc->analog_enabled = TRUE;
			devc->enabled_analog_channels = g_slist_append(
				devc->enabled_analog_channels, ch);
		}
	}

	if (!devc->logic_enabled && !devc->analog_enabled) {
		sr_err("At least one channel must be enabled.");
		return SR_ERR_ARG;
	}

	return SR_OK;
}

static int dev_acquisition_start(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_trigger *trigger;
	uint8_t div;
	int ret;

	devc = sdi->priv;

	ret = configure_channels(sdi);
	if (ret != SR_OK)
		return ret;

	trigger = sr_session_trigger_get(sdi->session);
	if (trigger && !devc->logic_enabled) {
		sr_err("Triggers require at least one enabled logic channel.");
		return SR_ERR_ARG;
	}

	if (devc->analog_enabled) {
		if (devc->cur_samplerate != LOGIC4_ANALOG_RATE) {
			sr_err("Analog channel A0 requires %" PRIu64 " Hz "
				"samplerate (current: %" PRIu64 " Hz).",
				(uint64_t)LOGIC4_ANALOG_RATE,
				devc->cur_samplerate);
			return SR_ERR_ARG;
		}
		div = 0;
	} else {
		if (devc->cur_samplerate == 0 ||
		    (LOGIC4_BASE_CLOCK % devc->cur_samplerate) != 0) {
			sr_err("Unsupported samplerate %" PRIu64 " Hz.",
				devc->cur_samplerate);
			return SR_ERR_ARG;
		}
		div = (uint8_t)(LOGIC4_BASE_CLOCK / devc->cur_samplerate);
		if (div < 3) {
			sr_err("Unsupported samplerate %" PRIu64 " Hz.",
				devc->cur_samplerate);
			return SR_ERR_ARG;
		}
	}

	return logic4_start_acquisition(sdi, div);
}

static int dev_acquisition_stop(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	int ret;

	devc = sdi->priv;
	devc->acq_aborted = TRUE;
	devc->stop_pending = FALSE;

	ret = SR_OK;
	if (!devc->device_stopped) {
		devc->device_stopped = TRUE;
		ret = logic4_stop_acquisition(sdi);
	}

	logic4_abort_acquisition(devc);

	return ret;
}

static struct sr_dev_driver saleae_logic4_driver_info = {
	.name = "saleae-logic4",
	.longname = "Saleae Logic 4",
	.api_version = 1,
	.init = std_init,
	.cleanup = std_cleanup,
	.scan = scan,
	.dev_list = std_dev_list,
	.dev_clear = dev_clear,
	.config_get = config_get,
	.config_set = config_set,
	.config_list = config_list,
	.dev_open = dev_open,
	.dev_close = dev_close,
	.dev_acquisition_start = dev_acquisition_start,
	.dev_acquisition_stop = dev_acquisition_stop,
	.context = NULL,
};
SR_REGISTER_DEV_DRIVER(saleae_logic4_driver_info);
