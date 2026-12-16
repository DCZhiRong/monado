// Copyright 2026, DCZhiRong
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Automatic gyro bias calibration from periods of stillness.
 * @author DCZhiRong
 * @ingroup drv_steamdeck_vr
 */

#include "sdvr_gyro_cal.h"

#include "math/m_mathinclude.h"
#include "math/m_vec3.h"

#include <string.h>


//! How long the device must stay still for one estimate.
#define WINDOW_NS (1000 * 1000 * 1000LL)

//! Fewest samples a window needs (the Deck sends ~250 per second).
#define WINDOW_MIN_SAMPLES 100

//! Any sample spinning faster than this (after removing the bias) ends the window, ~5.7 deg/s.
#define MAX_RATE_RAD_S 0.1f

/*!
 * The accelerometer must read gravity within this much, m/s^2. Generous,
 * because the Deck's accelerometer can read several percent off (one read
 * 10.45 lying still); the gyro checks below are what detect movement.
 */
#define GRAVITY 9.80665f
#define MAX_ACCEL_ERROR 1.5f

//! Per-axis standard deviation of the gyro over the window, ~0.23 deg/s; sensor noise is well below this.
#define MAX_STDDEV_RAD_S 0.004f

//! After the first estimate, a window disagreeing by more than this (~1.1 deg/s) is a slow turn, not bias.
#define MAX_CHANGE_RAD_S 0.02f

//! How much each later window moves the estimate.
#define BLEND 0.2f


static void
reset_window(struct sdvr_gyro_cal *cal, int64_t timestamp_ns)
{
	cal->window_start_ns = timestamp_ns;
	cal->window_count = 0;
	cal->sum = (struct xrt_vec3)XRT_VEC3_ZERO;
	cal->sum_sq = (struct xrt_vec3)XRT_VEC3_ZERO;
}

void
sdvr_gyro_cal_init(struct sdvr_gyro_cal *cal)
{
	memset(cal, 0, sizeof(*cal));
	reset_window(cal, 0);
}

bool
sdvr_gyro_cal_update(struct sdvr_gyro_cal *cal,
                     int64_t timestamp_ns,
                     const struct xrt_vec3 *gyro,
                     const struct xrt_vec3 *accel)
{
	if (cal->window_count == 0) {
		reset_window(cal, timestamp_ns);
	}

	// Moving, or being accelerated: start over.
	const struct xrt_vec3 unbiased = m_vec3_sub(*gyro, cal->bias);
	const bool spinning = m_vec3_len(unbiased) > MAX_RATE_RAD_S;
	const bool accelerating = fabsf(m_vec3_len(*accel) - GRAVITY) > MAX_ACCEL_ERROR;
	if (spinning || accelerating) {
		reset_window(cal, timestamp_ns);
		return false;
	}

	cal->window_count++;
	cal->sum = m_vec3_add(cal->sum, *gyro);
	cal->sum_sq.x += gyro->x * gyro->x;
	cal->sum_sq.y += gyro->y * gyro->y;
	cal->sum_sq.z += gyro->z * gyro->z;

	if (timestamp_ns - cal->window_start_ns < WINDOW_NS || cal->window_count < WINDOW_MIN_SAMPLES) {
		return false;
	}

	// Window complete: work out whether it was still enough.
	const float n = (float)cal->window_count;
	const struct xrt_vec3 mean = m_vec3_mul_scalar(cal->sum, 1.0f / n);
	const float var[3] = {
	    cal->sum_sq.x / n - mean.x * mean.x,
	    cal->sum_sq.y / n - mean.y * mean.y,
	    cal->sum_sq.z / n - mean.z * mean.z,
	};

	reset_window(cal, timestamp_ns);

	for (int i = 0; i < 3; i++) {
		if (var[i] > MAX_STDDEV_RAD_S * MAX_STDDEV_RAD_S) {
			return false;
		}
	}

	if (!cal->calibrated) {
		cal->bias = mean;
		cal->calibrated = true;
		cal->updates = 1;
		return true;
	}

	const struct xrt_vec3 change = m_vec3_sub(mean, cal->bias);
	if (m_vec3_len(change) > MAX_CHANGE_RAD_S) {
		return false;
	}

	cal->bias = m_vec3_add(cal->bias, m_vec3_mul_scalar(change, BLEND));
	cal->updates++;
	return true;
}
