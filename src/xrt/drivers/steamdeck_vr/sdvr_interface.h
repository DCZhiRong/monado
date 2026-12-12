// Copyright 2026, DCZhiRong
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Interface to the Steam Deck "cardboard style" VR headset driver.
 * @author DCZhiRong
 * @ingroup drv_steamdeck_vr
 */

#pragma once

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * @defgroup drv_steamdeck_vr Steam Deck VR headset driver
 * @ingroup drv
 *
 * @brief Driver for using a Steam Deck mounted in a cardboard/Labo style
 * headset with two lenses: the Deck's screen is the display and the IMU in
 * its built-in controller provides 3DoF head tracking.
 */

//! Valve's USB vendor id.
#define SDVR_VALVE_VID 0x28de

//! The Steam Deck's built-in controller (LCD and OLED models).
#define SDVR_STEAM_DECK_PID 0x1205

typedef struct cJSON cJSON;
struct xrt_prober;
struct xrt_prober_device;
struct xrt_device;

/*!
 * Probing function for the Steam Deck's built-in controller.
 *
 * @ingroup drv_steamdeck_vr
 * @see xrt_prober_found_func_t
 */
int
sdvr_found(struct xrt_prober *xp,
           struct xrt_prober_device **devices,
           size_t device_count,
           size_t index,
           cJSON *attached_data,
           struct xrt_device **out_xdev);

/*!
 * @dir drivers/steamdeck_vr
 *
 * @brief @ref drv_steamdeck_vr files.
 */

#ifdef __cplusplus
}
#endif
