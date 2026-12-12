// Copyright 2026, DCZhiRong
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Lens distortion model for simple biconvex magnifier lenses.
 * @author DCZhiRong
 * @ingroup drv_steamdeck_vr
 */

#include "sdvr_distortion.h"

#include "math/m_mathinclude.h"

#include <assert.h>


float
sdvr_distortion_factor(const struct sdvr_lens_params *params, float r2)
{
	const float r4 = r2 * r2;
	const float r6 = r4 * r2;
	return 1.0f + params->k[0] * r2 + params->k[1] * r4 + params->k[2] * r6;
}

/*!
 * Perceived tangent of a screen point that is @p offset_m away from the lens
 * axis along one of the screen axes, clamped to the max fov.
 */
static float
edge_tangent(const struct sdvr_lens_params *params, float offset_m)
{
	const float t = offset_m / params->screen_to_lens_m;
	const float perceived = t * sdvr_distortion_factor(params, t * t);
	const float max_t = tanf(params->max_half_fov_rad);

	if (perceived > max_t) {
		return max_t;
	}
	if (perceived < -max_t) {
		return -max_t;
	}
	return perceived;
}

void
sdvr_distortion_init(struct sdvr_distortion *dist, const struct sdvr_lens_params *params)
{
	dist->params = *params;

	const float view_w = params->screen_w_m / 2.0f;
	const float view_h = params->screen_h_m;
	const float half_sep = params->lens_separation_m / 2.0f;

	for (uint32_t i = 0; i < 2; i++) {
		struct sdvr_eye_distortion *eye = &dist->eyes[i];

		eye->view_w_m = view_w;
		eye->view_h_m = view_h;

		// The screen centre is the right edge of the left view and the left edge of the right view.
		eye->lens_x_m = (i == 0) ? view_w - half_sep : half_sep;
		eye->lens_y_m = view_h / 2.0f - params->lens_vertical_offset_m;

		eye->tan_left = edge_tangent(params, 0.0f - eye->lens_x_m);
		eye->tan_right = edge_tangent(params, view_w - eye->lens_x_m);
		eye->tan_top = edge_tangent(params, 0.0f - eye->lens_y_m);
		eye->tan_bottom = edge_tangent(params, view_h - eye->lens_y_m);

		eye->fov.angle_left = atanf(eye->tan_left);
		eye->fov.angle_right = atanf(eye->tan_right);
		// OpenXR fov is Y up, our tangents are Y down.
		eye->fov.angle_up = -atanf(eye->tan_top);
		eye->fov.angle_down = -atanf(eye->tan_bottom);
	}
}

void
sdvr_distortion_compute(
    const struct sdvr_distortion *dist, uint32_t view, float u, float v, struct xrt_uv_triplet *out_result)
{
	assert(view < 2);

	const struct sdvr_lens_params *params = &dist->params;
	const struct sdvr_eye_distortion *eye = &dist->eyes[view];

	// Screen point relative to the lens axis, as a tangent angle from the eye.
	const float tx = (u * eye->view_w_m - eye->lens_x_m) / params->screen_to_lens_m;
	const float ty = (v * eye->view_h_m - eye->lens_y_m) / params->screen_to_lens_m;

	const float fact = sdvr_distortion_factor(params, tx * tx + ty * ty);

	const float tex_w = eye->tan_right - eye->tan_left;
	const float tex_h = eye->tan_bottom - eye->tan_top;

	const float scales[3] = {
	    fact * (1.0f + params->ca_red),
	    fact,
	    fact * (1.0f + params->ca_blue),
	};
	struct xrt_vec2 *outs[3] = {&out_result->r, &out_result->g, &out_result->b};

	for (int c = 0; c < 3; c++) {
		outs[c]->x = (tx * scales[c] - eye->tan_left) / tex_w;
		outs[c]->y = (ty * scales[c] - eye->tan_top) / tex_h;
	}
}
