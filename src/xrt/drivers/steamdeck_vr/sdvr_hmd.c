// Copyright 2026, DCZhiRong
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Steam Deck as a cardboard/Labo style VR headset.
 *
 * The Deck's own screen is the display, split in two behind a pair of
 * magnifier lenses, and the IMU inside its built-in controller drives 3DoF
 * head tracking. Monado is expected to run on the Deck itself.
 *
 * Every physical measurement can be overridden with environment variables,
 * see the STEAMDECK_VR_* options below.
 *
 * @author DCZhiRong
 * @ingroup drv_steamdeck_vr
 */

#include "sdvr_interface.h"
#include "sdvr_distortion.h"
#include "sdvr_gyro_cal.h"

#include "xrt/xrt_defines.h"
#include "xrt/xrt_device.h"
#include "xrt/xrt_prober.h"

#include "os/os_threading.h"
#include "os/os_time.h"

#include "hid/h_hid.h"

#include "math/m_api.h"
#include "math/m_imu_3dof.h"
#include "math/m_mathinclude.h"
#include "math/m_predict.h"
#include "math/m_vec3.h"

#include "util/u_debug.h"
#include "util/u_device.h"
#include "util/u_distortion_mesh.h"
#include "util/u_logging.h"
#include "util/u_misc.h"
#include "util/u_trace_marker.h"
#include "util/u_var.h"

#ifdef XRT_OS_LINUX
#include "util/u_linux.h"
#endif

#include <dirent.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>


/*
 *
 * Constants.
 *
 */

//! The controller's gamepad HID interface (0 and 1 are the emulated mouse and keyboard).
#define SDVR_HID_INTERFACE 2

//! Every Deck input report is 64 bytes long.
#define SDVR_REPORT_SIZE 64

//! data[2] of a full controller state report.
#define SDVR_REPORT_TYPE_DECK_STATE 0x09

// Byte offsets into the state report (same layout as hid-steam.c and SDL).
#define SDVR_OFFSET_PACKET_NUM 4
#define SDVR_OFFSET_ACCEL 24
#define SDVR_OFFSET_GYRO 30

//! Right stick click (R3): byte 11, bit 2 of the report (BTN_THUMBR in hid-steam, STEAMDECK_LBUTTON_R3 in SDL).
#define SDVR_R3_BYTE 11
#define SDVR_R3_MASK 0x04

//! Accelerometer: +-2 g over a signed 16 bit range.
#define SDVR_ACCEL_SCALE (2.0f * 9.80665f / 32768.0f)

//! Gyroscope: +-2000 deg/s over a signed 16 bit range.
#define SDVR_GYRO_SCALE (2000.0f / 32768.0f * ((float)M_PI / 180.0f))

#define SDVR_READ_TIMEOUT_MS 100

// Feature report that changes controller settings (ID_SET_SETTINGS_VALUES in SDL and hid-steam).
#define SDVR_ID_SET_SETTINGS_VALUES 0x87
#define SDVR_SETTING_IMU_MODE 0x30
#define SDVR_IMU_MODE_SEND_RAW_ACCEL 0x08
#define SDVR_IMU_MODE_SEND_RAW_GYRO 0x10

/*!
 * About 0.2 s of reports. Sensor noise moves a working gyro by a few counts
 * all the time, so this many all-zero reports in a row means it is off.
 */
#define SDVR_ZERO_GYRO_SAMPLES 50

//! Wait at least this long between commands to switch the gyro on.
#define SDVR_IMU_ENABLE_INTERVAL_NS (1000 * 1000 * 1000LL)

//! After this many switch-ons in one session, explain that something keeps switching it off.
#define SDVR_IMU_ENABLE_NAG_COUNT 5

//! How often to log IMU statistics at debug level.
#define SDVR_STATS_PERIOD_NS (2 * 1000 * 1000 * 1000LL)

// The panel is 1280x800 on both models, the desktop/gamescope presents it landscape.
#define SDVR_PANEL_W_PIXELS 1280
#define SDVR_PANEL_H_PIXELS 800


/*
 *
 * Options.
 *
 */

DEBUG_GET_ONCE_LOG_OPTION(sdvr_log, "STEAMDECK_VR_LOG", U_LOGGING_INFO)

//! Path of a hidraw node to use instead of probing, e.g. /dev/hidraw2.
DEBUG_GET_ONCE_OPTION(sdvr_hidraw, "STEAMDECK_VR_HIDRAW", NULL)

//! How the IMU axes map onto head axes (X right, Y up, Z back), e.g. "x,y,z" or "-x,z,y".
DEBUG_GET_ONCE_OPTION(sdvr_imu_axes, "STEAMDECK_VR_IMU_AXES", "x,y,z")

//! 0 to pick from the Deck model: 60 Hz on LCD, 90 Hz on OLED.
DEBUG_GET_ONCE_FLOAT_OPTION(sdvr_refresh_hz, "STEAMDECK_VR_REFRESH_HZ", 0.0f)

//! 0 to pick from the Deck model.
DEBUG_GET_ONCE_FLOAT_OPTION(sdvr_screen_w_mm, "STEAMDECK_VR_SCREEN_W_MM", 0.0f)
DEBUG_GET_ONCE_FLOAT_OPTION(sdvr_screen_h_mm, "STEAMDECK_VR_SCREEN_H_MM", 0.0f)

//! Distance between the optical centres of the lenses.
DEBUG_GET_ONCE_FLOAT_OPTION(sdvr_lens_sep_mm, "STEAMDECK_VR_LENS_SEPARATION_MM", 63.0f)

/*!
 * Screen to lens distance. For a 50 mm focal length lens the screen must be
 * a bit closer than 50 mm: at 47 mm the virtual image sits about 0.8 m away,
 * at 48 mm about 1.2 m. Measure your headset and set this.
 */
DEBUG_GET_ONCE_FLOAT_OPTION(sdvr_screen_to_lens_mm, "STEAMDECK_VR_SCREEN_TO_LENS_MM", 47.0f)

//! Positive if the lens centres are above the screen's centre line.
DEBUG_GET_ONCE_FLOAT_OPTION(sdvr_lens_v_offset_mm, "STEAMDECK_VR_LENS_VERTICAL_OFFSET_MM", 0.0f)

//! Radial distortion, the defaults are Google Cardboard v1's (similar simple biconvex lenses).
DEBUG_GET_ONCE_FLOAT_OPTION(sdvr_k1, "STEAMDECK_VR_K1", 0.441f)
DEBUG_GET_ONCE_FLOAT_OPTION(sdvr_k2, "STEAMDECK_VR_K2", 0.156f)
DEBUG_GET_ONCE_FLOAT_OPTION(sdvr_k3, "STEAMDECK_VR_K3", 0.0f)

//! Chromatic aberration, extra magnification of red/blue relative to green (e.g. -0.01 / 0.015).
DEBUG_GET_ONCE_FLOAT_OPTION(sdvr_ca_red, "STEAMDECK_VR_CA_RED", 0.0f)
DEBUG_GET_ONCE_FLOAT_OPTION(sdvr_ca_blue, "STEAMDECK_VR_CA_BLUE", 0.0f)

//! Largest half field of view to render in any direction.
DEBUG_GET_ONCE_FLOAT_OPTION(sdvr_max_half_fov_deg, "STEAMDECK_VR_MAX_HALF_FOV_DEG", 55.0f)


/*
 *
 * Structs.
 *
 */

struct sdvr_axis_map
{
	int src[3];
	float sign[3];
};

struct sdvr_hmd
{
	struct xrt_device base;
	enum u_logging_level log_level;

	struct h_hid_device *hid;
	struct os_thread_helper imu_thread;

	struct sdvr_axis_map axes;
	struct sdvr_distortion dist;

	//! Only touched by the IMU thread.
	struct sdvr_gyro_cal gyro_cal;
	bool r3_was_down;

	struct
	{
		struct os_mutex mutex;
		bool mutex_initialized;

		struct m_imu_3dof i3dof;
		bool i3dof_initialized;

		//! Fused orientation with the recenter offset applied.
		struct xrt_space_relation relation;
		int64_t last_update_ns;

		//! Pre-multiplied onto the fused orientation, removes yaw on recenter.
		struct xrt_quat recenter;
		bool recenter_requested;
	} fusion;

	// Debug/diagnostic state, written by the IMU thread.
	struct xrt_vec3 last_accel;
	struct xrt_vec3 last_gyro;
	uint32_t last_packet_num;
	uint32_t dropped_packets;
	uint64_t sample_count;
	bool checked_upright;

	//! Consecutive reports whose raw gyro was exactly zero.
	uint32_t zero_gyro_samples;
	//! Times the gyro was found off and the switch-on command sent.
	uint32_t imu_enable_count;
	int64_t last_imu_enable_ns;
	//! The gyro is currently switched off (as far as we know).
	bool gyro_off;

	int64_t stats_start_ns;
	float stats_max_rate;

	struct u_var_button recenter_btn;
};


/*
 *
 * Helpers.
 *
 */

#define SDVR_TRACE(d, ...) U_LOG_XDEV_IFL_T(&(d)->base, (d)->log_level, __VA_ARGS__)
#define SDVR_DEBUG(d, ...) U_LOG_XDEV_IFL_D(&(d)->base, (d)->log_level, __VA_ARGS__)
#define SDVR_INFO(d, ...) U_LOG_XDEV_IFL_I(&(d)->base, (d)->log_level, __VA_ARGS__)
#define SDVR_WARN(d, ...) U_LOG_XDEV_IFL_W(&(d)->base, (d)->log_level, __VA_ARGS__)
#define SDVR_ERROR(d, ...) U_LOG_XDEV_IFL_E(&(d)->base, (d)->log_level, __VA_ARGS__)

static inline struct sdvr_hmd *
sdvr_hmd(struct xrt_device *xdev)
{
	return (struct sdvr_hmd *)xdev;
}

static inline int16_t
read_i16(const uint8_t *p)
{
	return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t
read_u32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static bool
is_deck_state_report(const uint8_t *data, int size)
{
	return size == SDVR_REPORT_SIZE && data[0] == 0x01 && data[1] == 0x00 && data[2] == SDVR_REPORT_TYPE_DECK_STATE;
}

/*!
 * Parse "x,y,z" style axis strings, each entry names the IMU axis (optionally
 * negated) that becomes head X, Y and Z respectively.
 */
static bool
parse_axis_map(const char *str, struct sdvr_axis_map *out)
{
	struct sdvr_axis_map map = {0};
	bool used[3] = {false, false, false};
	int axis = 0;
	float sign = 1.0f;

	for (const char *c = str; *c != '\0'; c++) {
		switch (*c) {
		case ' ':
		case ',': continue;
		case '-': sign = -1.0f; continue;
		case '+': sign = 1.0f; continue;
		case 'x':
		case 'X':
		case 'y':
		case 'Y':
		case 'z':
		case 'Z': {
			if (axis >= 3) {
				return false;
			}
			int src = (*c | 0x20) - 'x';
			if (used[src]) {
				return false;
			}
			used[src] = true;
			map.src[axis] = src;
			map.sign[axis] = sign;
			axis++;
			sign = 1.0f;
			continue;
		}
		default: return false;
		}
	}

	if (axis != 3) {
		return false;
	}

	*out = map;
	return true;
}

static struct xrt_vec3
apply_axis_map(const struct sdvr_axis_map *map, const float raw[3])
{
	return (struct xrt_vec3){
	    .x = map->sign[0] * raw[map->src[0]],
	    .y = map->sign[1] * raw[map->src[1]],
	    .z = map->sign[2] * raw[map->src[2]],
	};
}

enum sdvr_deck_model
{
	SDVR_DECK_LCD,
	SDVR_DECK_OLED,
};

static enum sdvr_deck_model
detect_deck_model(void)
{
	char name[64] = {0};
	FILE *f = fopen("/sys/class/dmi/id/product_name", "r");
	if (f != NULL) {
		if (fgets(name, sizeof(name), f) == NULL) {
			name[0] = '\0';
		}
		fclose(f);
	}

	// "Jupiter" is the LCD model, "Galileo" the OLED one.
	if (strncmp(name, "Galileo", 7) == 0) {
		return SDVR_DECK_OLED;
	}
	return SDVR_DECK_LCD;
}

//! Width and height of a 16:10 panel from its diagonal.
static void
panel_size_from_diagonal(float diagonal_inch, float *out_w_m, float *out_h_m)
{
	const float diag_m = diagonal_inch * 0.0254f;
	const float aspect_diag = sqrtf(16.0f * 16.0f + 10.0f * 10.0f);
	*out_w_m = diag_m * 16.0f / aspect_diag;
	*out_h_m = diag_m * 10.0f / aspect_diag;
}


/*
 *
 * HID opening.
 *
 */

//! Make sure the device actually sends Deck state reports, the IMU is in those.
static bool
hid_delivers_deck_reports(struct h_hid_device *hid)
{
	uint8_t data[SDVR_REPORT_SIZE];

	// Reports arrive at ~250 Hz, so this is plenty and doesn't hang on a silent device.
	for (int i = 0; i < 25; i++) {
		int ret = h_hid_read(hid, data, sizeof(data), 20);
		if (ret < 0) {
			return false;
		}
		if (is_deck_state_report(data, ret)) {
			return true;
		}
	}

	return false;
}

static bool
open_and_check_hidraw(struct sdvr_hmd *d, const char *path)
{
	struct h_hid_device *hid = NULL;

	if (h_hid_open_hidraw(path, &hid) != 0 || hid == NULL) {
		SDVR_DEBUG(d, "Could not open '%s'", path);
		return false;
	}

	if (!hid_delivers_deck_reports(hid)) {
		SDVR_DEBUG(d, "'%s' does not send Steam Deck controller reports", path);
		h_hid_destroy(hid);
		return false;
	}

	SDVR_INFO(d, "Reading the IMU from '%s'", path);
	d->hid = hid;
	return true;
}

/*!
 * Fallback: when Steam is running, hid-steam hands it a separate (virtual)
 * hidraw node that the prober may not attribute to interface 2, so look for
 * every hidraw node with the Deck controller's ids and take the one that
 * delivers state reports.
 */
static bool
scan_hidraw_nodes(struct sdvr_hmd *d)
{
	char needle[32];
	snprintf(needle, sizeof(needle), ":%08X:%08X", SDVR_VALVE_VID, SDVR_STEAM_DECK_PID);

	DIR *dir = opendir("/sys/class/hidraw");
	if (dir == NULL) {
		return false;
	}

	bool found = false;
	struct dirent *entry;
	while (!found && (entry = readdir(dir)) != NULL) {
		if (strncmp(entry->d_name, "hidraw", 6) != 0) {
			continue;
		}

		char path[512];
		snprintf(path, sizeof(path), "/sys/class/hidraw/%s/device/uevent", entry->d_name);

		FILE *f = fopen(path, "r");
		if (f == NULL) {
			continue;
		}

		bool matches = false;
		char line[256];
		while (fgets(line, sizeof(line), f) != NULL) {
			if (strncmp(line, "HID_ID=", 7) == 0 && strstr(line, needle) != NULL) {
				matches = true;
				break;
			}
		}
		fclose(f);

		if (!matches) {
			continue;
		}

		snprintf(path, sizeof(path), "/dev/%s", entry->d_name);
		found = open_and_check_hidraw(d, path);
	}
	closedir(dir);

	return found;
}

static bool
open_imu(struct sdvr_hmd *d, struct xrt_prober *xp, struct xrt_prober_device *xpdev)
{
	const char *override = debug_get_option_sdvr_hidraw();
	if (override != NULL) {
		return open_and_check_hidraw(d, override);
	}

	struct h_hid_device *hid = NULL;
	if (xrt_prober_open_hid_interface(xp, xpdev, SDVR_HID_INTERFACE, &hid) == 0 && hid != NULL) {
		if (hid_delivers_deck_reports(hid)) {
			d->hid = hid;
			return true;
		}
		h_hid_destroy(hid);
	}

	SDVR_DEBUG(d, "Prober's interface %d gave no IMU reports, scanning hidraw nodes", SDVR_HID_INTERFACE);
	return scan_hidraw_nodes(d);
}


/*
 *
 * Fusion.
 *
 */

static void
recenter_locked(struct sdvr_hmd *d)
{
	// Yaw of the raw fused orientation, from where the forward vector points.
	struct xrt_vec3 fwd = {0.0f, 0.0f, -1.0f};
	struct xrt_vec3 fwd_ws;
	math_quat_rotate_vec3(&d->fusion.i3dof.rot, &fwd, &fwd_ws);

	if (fabsf(fwd_ws.x) < 1e-4f && fabsf(fwd_ws.z) < 1e-4f) {
		// Looking straight up or down, yaw is undefined.
		return;
	}

	const float yaw = atan2f(-fwd_ws.x, -fwd_ws.z);
	const struct xrt_vec3 up = {0.0f, 1.0f, 0.0f};
	math_quat_from_angle_vector(-yaw, &up, &d->fusion.recenter);
}

static void
recenter_cb(void *ptr)
{
	struct sdvr_hmd *d = ptr;
	os_mutex_lock(&d->fusion.mutex);
	d->fusion.recenter_requested = true;
	os_mutex_unlock(&d->fusion.mutex);
}

static void
check_upright(struct sdvr_hmd *d, const struct xrt_vec3 *accel)
{
	// Wait for ~0.5 s of samples so start-up noise is gone.
	if (d->checked_upright || d->sample_count < 125) {
		return;
	}
	d->checked_upright = true;

	const float len = m_vec3_len(*accel);
	SDVR_INFO(d, "Accelerometer at start: (%.2f, %.2f, %.2f) m/s^2", accel->x, accel->y, accel->z);

	if (len < 5.0f || accel->y < 0.7f * len) {
		SDVR_WARN(d,
		          "Gravity does not point down the head's Y axis. That is fine if you are not wearing the "
		          "headset upright right now, otherwise set STEAMDECK_VR_IMU_AXES (currently '%s').",
		          debug_get_option_sdvr_imu_axes());
	}
}

/*!
 * Ask the controller to send raw accelerometer and gyro data. The Deck
 * normally does this by default, but a Steam setting can switch the gyro off.
 */
static bool
enable_imu(struct sdvr_hmd *d)
{
	// Report id 0, then the command, the payload length and one (setting, u16 value) triple.
	uint8_t buf[SDVR_REPORT_SIZE + 1] = {0};
	const uint16_t mode = SDVR_IMU_MODE_SEND_RAW_ACCEL | SDVR_IMU_MODE_SEND_RAW_GYRO;
	buf[1] = SDVR_ID_SET_SETTINGS_VALUES;
	buf[2] = 3;
	buf[3] = SDVR_SETTING_IMU_MODE;
	buf[4] = (uint8_t)(mode & 0xff);
	buf[5] = (uint8_t)(mode >> 8);

	int ret = h_hid_set_feature(d->hid, buf, sizeof(buf));
	if (ret < 0) {
		SDVR_ERROR(d, "Could not send the IMU enable command to the controller (%d)", ret);
		return false;
	}
	return true;
}

/*!
 * Spot a gyro that only sends zeros and switch it back on. Steam can switch
 * it off at any time, for example when it applies a game's controller layout,
 * so keep watching for the whole session.
 */
static void
check_gyro_alive(struct sdvr_hmd *d, const float raw_gyro[3], int64_t now_ns)
{
	if (raw_gyro[0] != 0.0f || raw_gyro[1] != 0.0f || raw_gyro[2] != 0.0f) {
		if (d->gyro_off) {
			SDVR_INFO(d, "Gyro data is arriving again");
			d->gyro_off = false;
		}
		d->zero_gyro_samples = 0;
		return;
	}

	d->zero_gyro_samples++;
	if (d->zero_gyro_samples < SDVR_ZERO_GYRO_SAMPLES) {
		return;
	}
	if (d->imu_enable_count > 0 && now_ns - d->last_imu_enable_ns < SDVR_IMU_ENABLE_INTERVAL_NS) {
		return;
	}

	if (!d->gyro_off) {
		SDVR_WARN(d, "The controller stopped sending gyro data, switching the gyro back on");
	} else {
		SDVR_WARN(d, "The gyro is still off, trying again");
	}
	d->gyro_off = true;
	d->imu_enable_count++;
	d->last_imu_enable_ns = now_ns;
	enable_imu(d);

	if (d->imu_enable_count == SDVR_IMU_ENABLE_NAG_COUNT) {
		SDVR_WARN(d,
		          "Something keeps switching the gyro off, most likely Steam applying a controller layout "
		          "without gyro. Give the layout a gyro setting (any gyro behavior) so Steam keeps it on.");
	}
}

//! Log what the IMU reports every few seconds, at debug level.
static void
log_imu_stats(struct sdvr_hmd *d, const struct xrt_vec3 *accel, const struct xrt_vec3 *gyro, int64_t now_ns)
{
	const float rate = m_vec3_len(*gyro);
	if (rate > d->stats_max_rate) {
		d->stats_max_rate = rate;
	}

	if (d->stats_start_ns == 0) {
		d->stats_start_ns = now_ns;
		return;
	}
	if (now_ns - d->stats_start_ns < SDVR_STATS_PERIOD_NS) {
		return;
	}

	const float to_deg = 180.0f / (float)M_PI;
	SDVR_DEBUG(d, "IMU: accel (%.2f, %.2f, %.2f) |%.2f| m/s^2, gyro (%.2f, %.2f, %.2f) deg/s, fastest %.1f deg/s, "
	           "%u dropped",
	           accel->x, accel->y, accel->z, m_vec3_len(*accel), gyro->x * to_deg, gyro->y * to_deg,
	           gyro->z * to_deg, d->stats_max_rate * to_deg, d->dropped_packets);
	d->stats_start_ns = now_ns;
	d->stats_max_rate = 0.0f;
}

static void
handle_report(struct sdvr_hmd *d, const uint8_t *data, int64_t now_ns)
{
	const float raw_accel[3] = {
	    read_i16(data + SDVR_OFFSET_ACCEL + 0) * SDVR_ACCEL_SCALE,
	    read_i16(data + SDVR_OFFSET_ACCEL + 2) * SDVR_ACCEL_SCALE,
	    read_i16(data + SDVR_OFFSET_ACCEL + 4) * SDVR_ACCEL_SCALE,
	};
	const float raw_gyro[3] = {
	    read_i16(data + SDVR_OFFSET_GYRO + 0) * SDVR_GYRO_SCALE,
	    read_i16(data + SDVR_OFFSET_GYRO + 2) * SDVR_GYRO_SCALE,
	    read_i16(data + SDVR_OFFSET_GYRO + 4) * SDVR_GYRO_SCALE,
	};

	const struct xrt_vec3 accel = apply_axis_map(&d->axes, raw_accel);
	const struct xrt_vec3 gyro = apply_axis_map(&d->axes, raw_gyro);

	check_gyro_alive(d, raw_gyro, now_ns);
	log_imu_stats(d, &accel, &gyro, now_ns);

	const uint32_t packet_num = read_u32(data + SDVR_OFFSET_PACKET_NUM);
	if (d->sample_count > 0 && packet_num != d->last_packet_num + 1) {
		d->dropped_packets += packet_num - d->last_packet_num - 1;
	}
	d->last_packet_num = packet_num;
	d->sample_count++;

	os_mutex_lock(&d->fusion.mutex);

	d->last_accel = accel;
	d->last_gyro = gyro;

	// Pressing R3 (clicking the right stick) recenters.
	const bool r3_down = (data[SDVR_R3_BYTE] & SDVR_R3_MASK) != 0;
	if (r3_down && !d->r3_was_down) {
		d->fusion.recenter_requested = true;
	}
	d->r3_was_down = r3_down;

	// Learn the gyro bias whenever the headset is still, m_imu_3dof subtracts it.
	if (sdvr_gyro_cal_update(&d->gyro_cal, now_ns, &gyro, &accel)) {
		d->fusion.i3dof.gyro_bias.value = d->gyro_cal.bias;

		const float to_deg = 180.0f / (float)M_PI;
		if (d->gyro_cal.updates == 1) {
			SDVR_INFO(d, "Gyro calibrated, bias (%.3f, %.3f, %.3f) deg/s", d->gyro_cal.bias.x * to_deg,
			          d->gyro_cal.bias.y * to_deg, d->gyro_cal.bias.z * to_deg);
		} else {
			SDVR_DEBUG(d, "Gyro bias refined to (%.3f, %.3f, %.3f) deg/s", d->gyro_cal.bias.x * to_deg,
			           d->gyro_cal.bias.y * to_deg, d->gyro_cal.bias.z * to_deg);
		}
	}

	m_imu_3dof_update(&d->fusion.i3dof, (uint64_t)now_ns, &accel, &gyro);

	if (d->fusion.recenter_requested) {
		SDVR_INFO(d, "Recentering yaw");
		recenter_locked(d);
		d->fusion.recenter_requested = false;
	}

	struct xrt_quat rot;
	math_quat_rotate(&d->fusion.recenter, &d->fusion.i3dof.rot, &rot);

	// Gyro is in the head frame, the relation wants world space.
	const struct xrt_vec3 gyro_unbiased = m_vec3_sub(gyro, d->gyro_cal.bias);
	struct xrt_vec3 angular_velocity_ws;
	math_quat_rotate_vec3(&rot, &gyro_unbiased, &angular_velocity_ws);

	d->fusion.relation.pose.orientation = rot;
	d->fusion.relation.angular_velocity = angular_velocity_ws;
	d->fusion.relation.relation_flags = (enum xrt_space_relation_flags)(
	    XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT |
	    XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT);
	d->fusion.last_update_ns = now_ns;

	os_mutex_unlock(&d->fusion.mutex);

	check_upright(d, &accel);
}

static void *
sdvr_imu_thread(void *ptr)
{
	struct sdvr_hmd *d = ptr;
	const char *thread_name = "Steam Deck VR IMU";

	U_TRACE_SET_THREAD_NAME(thread_name);
	os_thread_name_self(thread_name);

#ifdef XRT_OS_LINUX
	// Higher priority so the compositor's load doesn't make us miss samples.
	u_linux_try_to_set_realtime_priority_on_thread(U_LOGGING_INFO, thread_name);
#endif

	uint8_t data[SDVR_REPORT_SIZE];

	os_thread_helper_lock(&d->imu_thread);
	while (os_thread_helper_is_running_locked(&d->imu_thread)) {
		os_thread_helper_unlock(&d->imu_thread);

		int ret = h_hid_read(d->hid, data, sizeof(data), SDVR_READ_TIMEOUT_MS);
		int64_t now_ns = os_monotonic_get_ns();

		if (ret < 0) {
			SDVR_ERROR(d, "Failed to read from the controller (%d), head tracking stopped", ret);
			return NULL;
		}
		if (ret == 0) {
			SDVR_WARN(d, "No controller report for %d ms", SDVR_READ_TIMEOUT_MS);
		} else if (is_deck_state_report(data, ret)) {
			handle_report(d, data, now_ns);
		}

		os_thread_helper_lock(&d->imu_thread);
	}
	os_thread_helper_unlock(&d->imu_thread);

	return NULL;
}


/*
 *
 * xrt_device functions.
 *
 */

static xrt_result_t
sdvr_get_tracked_pose(struct xrt_device *xdev,
                      enum xrt_input_name name,
                      int64_t at_timestamp_ns,
                      struct xrt_space_relation *out_relation)
{
	struct sdvr_hmd *d = sdvr_hmd(xdev);

	if (name != XRT_INPUT_GENERIC_HEAD_POSE) {
		U_LOG_XDEV_UNSUPPORTED_INPUT(&d->base, d->log_level, name);
		return XRT_ERROR_INPUT_UNSUPPORTED;
	}

	os_mutex_lock(&d->fusion.mutex);
	struct xrt_space_relation last = d->fusion.relation;
	int64_t last_ns = d->fusion.last_update_ns;
	os_mutex_unlock(&d->fusion.mutex);

	if (at_timestamp_ns > last_ns && last_ns != 0) {
		double dt = time_ns_to_s(at_timestamp_ns - last_ns);
		// Don't extrapolate wildly if samples stopped coming.
		if (dt > 0.1) {
			dt = 0.1;
		}
		m_predict_relation(&last, dt, out_relation);
	} else {
		*out_relation = last;
	}

	return XRT_SUCCESS;
}

static xrt_result_t
sdvr_compute_distortion(struct xrt_device *xdev, uint32_t view, float u, float v, struct xrt_uv_triplet *out_result)
{
	struct sdvr_hmd *d = sdvr_hmd(xdev);
	sdvr_distortion_compute(&d->dist, view, u, v, out_result);
	return XRT_SUCCESS;
}

static void
sdvr_destroy(struct xrt_device *xdev)
{
	// Handles partially constructed devices too.
	struct sdvr_hmd *d = sdvr_hmd(xdev);

	if (d->imu_thread.initialized) {
		os_thread_helper_destroy(&d->imu_thread);
	}

	u_var_remove_root(d);

	if (d->hid != NULL) {
		h_hid_destroy(d->hid);
		d->hid = NULL;
	}

	if (d->fusion.i3dof_initialized) {
		m_imu_3dof_close(&d->fusion.i3dof);
	}
	if (d->fusion.mutex_initialized) {
		os_mutex_destroy(&d->fusion.mutex);
	}

	u_device_free(&d->base);
}


/*
 *
 * Setup.
 *
 */

static void
setup_display(struct sdvr_hmd *d, enum sdvr_deck_model model)
{
	struct xrt_hmd_parts *hmd = d->base.hmd;

	float refresh_hz = debug_get_float_option_sdvr_refresh_hz();
	if (refresh_hz <= 0.0f) {
		refresh_hz = (model == SDVR_DECK_OLED) ? 90.0f : 60.0f;
	}

	float screen_w_m, screen_h_m;
	panel_size_from_diagonal(model == SDVR_DECK_OLED ? 7.4f : 7.0f, &screen_w_m, &screen_h_m);
	if (debug_get_float_option_sdvr_screen_w_mm() > 0.0f) {
		screen_w_m = debug_get_float_option_sdvr_screen_w_mm() / 1000.0f;
	}
	if (debug_get_float_option_sdvr_screen_h_mm() > 0.0f) {
		screen_h_m = debug_get_float_option_sdvr_screen_h_mm() / 1000.0f;
	}

	const struct sdvr_lens_params params = {
	    .screen_w_m = screen_w_m,
	    .screen_h_m = screen_h_m,
	    .lens_separation_m = debug_get_float_option_sdvr_lens_sep_mm() / 1000.0f,
	    .screen_to_lens_m = debug_get_float_option_sdvr_screen_to_lens_mm() / 1000.0f,
	    .lens_vertical_offset_m = debug_get_float_option_sdvr_lens_v_offset_mm() / 1000.0f,
	    .k = {debug_get_float_option_sdvr_k1(), debug_get_float_option_sdvr_k2(), debug_get_float_option_sdvr_k3()},
	    .ca_red = debug_get_float_option_sdvr_ca_red(),
	    .ca_blue = debug_get_float_option_sdvr_ca_blue(),
	    .max_half_fov_rad = debug_get_float_option_sdvr_max_half_fov_deg() * ((float)M_PI / 180.0f),
	};
	sdvr_distortion_init(&d->dist, &params);

	hmd->screens[0].w_pixels = SDVR_PANEL_W_PIXELS;
	hmd->screens[0].h_pixels = SDVR_PANEL_H_PIXELS;
	hmd->screens[0].nominal_frame_interval_ns = time_s_to_ns(1.0f / refresh_hz);

	const uint32_t view_w = SDVR_PANEL_W_PIXELS / 2;
	for (uint32_t i = 0; i < 2; i++) {
		hmd->views[i].display.w_pixels = view_w;
		hmd->views[i].display.h_pixels = SDVR_PANEL_H_PIXELS;
		hmd->views[i].viewport.x_pixels = i * view_w;
		hmd->views[i].viewport.y_pixels = 0;
		hmd->views[i].viewport.w_pixels = view_w;
		hmd->views[i].viewport.h_pixels = SDVR_PANEL_H_PIXELS;
		hmd->views[i].rot = u_device_rotation_ident;
		hmd->distortion.fov[i] = d->dist.eyes[i].fov;
	}

	size_t idx = 0;
	hmd->blend_modes[idx++] = XRT_BLEND_MODE_OPAQUE;
	hmd->blend_mode_count = idx;

	d->base.compute_distortion = sdvr_compute_distortion;
	hmd->distortion.models = XRT_DISTORTION_MODEL_COMPUTE;
	hmd->distortion.preferred = XRT_DISTORTION_MODEL_COMPUTE;
	u_distortion_mesh_fill_in_compute(&d->base);

	const float rad_to_deg = 180.0f / (float)M_PI;
	SDVR_INFO(d, "%s Deck, %.0f Hz, screen %.1f x %.1f mm", model == SDVR_DECK_OLED ? "OLED" : "LCD", refresh_hz,
	          screen_w_m * 1000.0f, screen_h_m * 1000.0f);
	SDVR_INFO(d, "Lenses: %.1f mm apart, %.1f mm from screen, k = (%.3f, %.3f, %.3f)",
	          params.lens_separation_m * 1000.0f, params.screen_to_lens_m * 1000.0f, params.k[0], params.k[1],
	          params.k[2]);
	for (uint32_t i = 0; i < 2; i++) {
		const struct xrt_fov *fov = &d->dist.eyes[i].fov;
		SDVR_INFO(d, "%s eye fov: left %.1f, right %.1f, up %.1f, down %.1f deg", i == 0 ? "Left" : "Right",
		          fov->angle_left * rad_to_deg, fov->angle_right * rad_to_deg, fov->angle_up * rad_to_deg,
		          fov->angle_down * rad_to_deg);
	}
}

static void
setup_vars(struct sdvr_hmd *d)
{
	u_var_add_root(d, "Steam Deck VR", true);
	u_var_add_log_level(d, &d->log_level, "log_level");

	d->recenter_btn.cb = recenter_cb;
	d->recenter_btn.ptr = d;
	u_var_add_button(d, &d->recenter_btn, "Recenter yaw (or click R3)");
	u_var_add_ro_vec3_f32(d, &d->gyro_cal.bias, "gyro bias (rad/s)");
	u_var_add_ro_u32(d, &d->gyro_cal.updates, "gyro bias updates");

	u_var_add_pose(d, &d->fusion.relation.pose, "pose");
	u_var_add_ro_vec3_f32(d, &d->last_accel, "accel (m/s^2)");
	u_var_add_ro_vec3_f32(d, &d->last_gyro, "gyro (rad/s)");
	u_var_add_ro_u64(d, &d->sample_count, "samples");
	u_var_add_ro_u32(d, &d->dropped_packets, "dropped packets");
	m_imu_3dof_add_vars(&d->fusion.i3dof, d, "fusion.");
}

static struct xrt_device *
sdvr_create(struct xrt_prober *xp, struct xrt_prober_device *xpdev)
{
	enum u_device_alloc_flags flags =
	    (enum u_device_alloc_flags)(U_DEVICE_ALLOC_HMD | U_DEVICE_ALLOC_TRACKING_NONE);

	struct sdvr_hmd *d = U_DEVICE_ALLOCATE(struct sdvr_hmd, flags, 1, 0);
	if (d == NULL) {
		return NULL;
	}
	d->log_level = debug_get_log_option_sdvr_log();

	enum sdvr_deck_model model = detect_deck_model();

	snprintf(d->base.str, XRT_DEVICE_NAME_LEN, "Steam Deck VR (%s)", model == SDVR_DECK_OLED ? "OLED" : "LCD");
	snprintf(d->base.serial, XRT_DEVICE_NAME_LEN, "steamdeck-vr");

	d->base.name = XRT_DEVICE_GENERIC_HMD;
	d->base.device_type = XRT_DEVICE_TYPE_HMD;
	d->base.inputs[0].name = XRT_INPUT_GENERIC_HEAD_POSE;
	d->base.supported.orientation_tracking = true;
	d->base.supported.position_tracking = false;

	d->base.update_inputs = u_device_noop_update_inputs;
	d->base.get_tracked_pose = sdvr_get_tracked_pose;
	d->base.get_view_poses = u_device_get_view_poses;
	d->base.destroy = sdvr_destroy;

	if (!parse_axis_map(debug_get_option_sdvr_imu_axes(), &d->axes)) {
		SDVR_ERROR(d, "Invalid STEAMDECK_VR_IMU_AXES '%s', expected something like 'x,y,z' or '-x,z,y'",
		           debug_get_option_sdvr_imu_axes());
		goto error;
	}

	if (os_mutex_init(&d->fusion.mutex) != 0) {
		SDVR_ERROR(d, "Failed to init mutex");
		goto error;
	}
	d->fusion.mutex_initialized = true;

	m_imu_3dof_init(&d->fusion.i3dof, M_IMU_3DOF_USE_GRAVITY_DUR_300MS);
	d->fusion.i3dof_initialized = true;
	d->fusion.relation = (struct xrt_space_relation)XRT_SPACE_RELATION_ZERO;
	d->fusion.recenter = (struct xrt_quat)XRT_QUAT_IDENTITY;
	sdvr_gyro_cal_init(&d->gyro_cal);

	setup_display(d, model);

	if (!open_imu(d, xp, xpdev)) {
		SDVR_ERROR(d,
		           "Could not read the Steam Deck controller's IMU. Check you can read /dev/hidraw* "
		           "(udev rules), or point STEAMDECK_VR_HIDRAW at the right node.");
		goto error;
	}

	if (os_thread_helper_init(&d->imu_thread) != 0) {
		SDVR_ERROR(d, "Failed to init the IMU thread");
		goto error;
	}

	setup_vars(d);

	if (os_thread_helper_start(&d->imu_thread, sdvr_imu_thread, d) != 0) {
		SDVR_ERROR(d, "Failed to start the IMU thread");
		goto error;
	}

	SDVR_INFO(d,
	          "Created %s. Keep the headset still for a second or two to calibrate the gyro; click R3 to recenter.",
	          d->base.str);
	return &d->base;

error:
	sdvr_destroy(&d->base);
	return NULL;
}

int
sdvr_found(struct xrt_prober *xp,
           struct xrt_prober_device **devices,
           size_t device_count,
           size_t index,
           cJSON *attached_data,
           struct xrt_device **out_xdev)
{
	struct xrt_device *xdev = sdvr_create(xp, devices[index]);
	if (xdev == NULL) {
		return 0;
	}

	out_xdev[0] = xdev;
	return 1;
}
