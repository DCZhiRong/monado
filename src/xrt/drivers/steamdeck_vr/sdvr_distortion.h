// Copyright 2026, DCZhiRong
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Lens distortion model for simple biconvex magnifier lenses.
 * @author DCZhiRong
 * @ingroup drv_steamdeck_vr
 */

#pragma once

#include "xrt/xrt_defines.h"

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * Physical description of the screen and lenses, everything in meters/radians.
 *
 * The model is the same radial polynomial Google Cardboard uses: a point on the
 * screen at tangent-angle radius r (measured from the lens axis, as seen from
 * an eye sitting on that axis) appears to the eye at radius
 *
 *     r' = r * (1 + k1 r^2 + k2 r^4 + k3 r^6)
 *
 * Positive k values mean pincushion distortion (normal for a magnifier), which
 * the compositor cancels by pre-applying barrel distortion.
 *
 * @ingroup drv_steamdeck_vr
 */
struct sdvr_lens_params
{
	//! Physical size of the whole (landscape) screen.
	float screen_w_m;
	float screen_h_m;

	//! Distance between the optical centres of the two lenses.
	float lens_separation_m;

	//! Distance from the screen to the lens plane.
	float screen_to_lens_m;

	//! How far the lens centres sit above the screen's horizontal centre line.
	float lens_vertical_offset_m;

	//! Radial distortion coefficients.
	float k[3];

	//! Extra magnification of the red and blue channels relative to green (chromatic aberration).
	float ca_red;
	float ca_blue;

	//! Largest half field of view we render in any direction, the lens rim limits this anyway.
	float max_half_fov_rad;
};

/*!
 * Derived per-eye values.
 *
 * View-local coordinates are in meters with the origin at the view's top-left
 * corner and Y pointing down, matching the u/v the compositor hands us.
 *
 * @ingroup drv_steamdeck_vr
 */
struct sdvr_eye_distortion
{
	float view_w_m;
	float view_h_m;

	//! Lens centre in view-local coordinates.
	float lens_x_m;
	float lens_y_m;

	//! Field of view rendered for this eye.
	struct xrt_fov fov;

	//! Tangents of the fov edges, Y down: top is negative.
	float tan_left, tan_right, tan_top, tan_bottom;
};

/*!
 * @ingroup drv_steamdeck_vr
 */
struct sdvr_distortion
{
	struct sdvr_lens_params params;
	struct sdvr_eye_distortion eyes[2];
};

/*!
 * Compute the per-eye values (including the fov) from the physical parameters.
 *
 * @ingroup drv_steamdeck_vr
 */
void
sdvr_distortion_init(struct sdvr_distortion *dist, const struct sdvr_lens_params *params);

/*!
 * Map a point of the view on the screen (u, v in [0, 1], v down) to where in
 * the rendered eye texture it must sample from, per colour channel.
 *
 * Texture coordinates outside [0, 1] are outside the rendered fov.
 *
 * @ingroup drv_steamdeck_vr
 */
void
sdvr_distortion_compute(
    const struct sdvr_distortion *dist, uint32_t view, float u, float v, struct xrt_uv_triplet *out_result);

/*!
 * The lens polynomial: maps an on-screen tangent radius to a perceived one.
 *
 * @ingroup drv_steamdeck_vr
 */
float
sdvr_distortion_factor(const struct sdvr_lens_params *params, float r2);

#ifdef __cplusplus
}
#endif
