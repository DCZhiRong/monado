// Copyright 2026, DCZhiRong
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Automatic gyro bias calibration from periods of stillness.
 * @author DCZhiRong
 * @ingroup drv_steamdeck_vr
 */

#pragma once

#include "xrt/xrt_defines.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * Watches the IMU for windows where the device is still (gyro steady, accel
 * reading only gravity) and estimates the gyro bias from them.
 *
 * The first still window after start sets the bias outright; later ones only
 * nudge it, and are refused if they disagree too much with the current
 * estimate, so a slow steady head turn is not mistaken for bias.
 *
 * @ingroup drv_steamdeck_vr
 */
struct sdvr_gyro_cal
{
	//! Current bias estimate, rad/s.
	struct xrt_vec3 bias;

	//! Has at least one still window been accepted.
	bool calibrated;

	//! Number of still windows accepted so far.
	uint32_t updates;

	// Current window.
	int64_t window_start_ns;
	uint32_t window_count;
	struct xrt_vec3 sum;
	struct xrt_vec3 sum_sq;
};

/*!
 * @ingroup drv_steamdeck_vr
 */
void
sdvr_gyro_cal_init(struct sdvr_gyro_cal *cal);

/*!
 * Feed one sample (gyro in rad/s, accel in m/s^2, both without bias removed).
 *
 * @return true if the bias estimate changed with this sample.
 * @ingroup drv_steamdeck_vr
 */
bool
sdvr_gyro_cal_update(struct sdvr_gyro_cal *cal,
                     int64_t timestamp_ns,
                     const struct xrt_vec3 *gyro,
                     const struct xrt_vec3 *accel);

#ifdef __cplusplus
}
#endif
