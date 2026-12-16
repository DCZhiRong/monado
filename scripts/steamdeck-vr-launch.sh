#!/usr/bin/env bash
# Copyright 2026, DCZhiRong
# SPDX-License-Identifier: BSL-1.0
#
# Starts monado-service with the Steam Deck VR driver, runs an OpenXR app,
# and stops the service again when the app exits. Made for Steam's Game Mode,
# where there is no terminal to start things from:
#
#   * Add this script as a non-Steam game (runs hello_xr by default), or
#   * set a game's launch options to: /path/to/steamdeck-vr-launch.sh %command%
#
# Usage: steamdeck-vr-launch.sh [app [args...]]
#
# Environment:
#   MONADO_BUILD_DIR      build folder (default: <repo>/build)
#   SDVR_LOG_FILE         log file (default: ~/steamdeck-vr.log)
#   SDVR_PASSTHROUGH_INPUT  1 (default) = show Monado's window as a gamescope
#                         overlay on top of the app, while input still goes
#                         to the app; 0 = a normal window
#   SDVR_OVERLAY_DISPLAY  X display for Monado's overlay window (default: :0,
#                         Steam's, when running in gamescope)
#   SDVR_HIDE_APP_WINDOW  1 = hide the app's own window from gamescope, so only
#                         Monado's (the headset view) can be shown
#   STEAMDECK_VR_*        driver options, passed through

set -u

script_dir=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
build_dir=${MONADO_BUILD_DIR:-$(dirname "$script_dir")/build}
service=$build_dir/src/xrt/targets/service/monado-service
runtime_json=$build_dir/openxr_monado-dev.json
log=${SDVR_LOG_FILE:-$HOME/steamdeck-vr.log}
socket=${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/monado_comp_ipc

# Game Mode shows no terminal, so everything goes to the log.
exec >>"$log" 2>&1
echo "==== $(date) : $* ===="

for f in "$service" "$runtime_json"; do
	if [ ! -e "$f" ]; then
		echo "Missing $f; build Monado first (or set MONADO_BUILD_DIR)."
		exit 1
	fi
done

if pgrep -x monado-service >/dev/null; then
	echo "monado-service is already running; stop it first."
	exit 1
fi
# A crashed service leaves its socket behind; it would look ready too early.
rm -f "$socket"

service_pid=
cleanup() {
	if [ -n "$service_pid" ] && kill -0 "$service_pid" 2>/dev/null; then
		echo "Stopping monado-service"
		kill -TERM "$service_pid"
		for _ in $(seq 50); do
			if ! kill -0 "$service_pid" 2>/dev/null; then
				wait "$service_pid"
				echo "monado-service stopped"
				return 0
			fi
			sleep 0.1
		done
		echo "monado-service did not stop within 5 s, killing it"
		kill -KILL "$service_pid" 2>/dev/null
	fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM

# Game Mode's gamescope runs two X servers: :0 for Steam and :1 for games
# (STEAM_GAME_DISPLAY_0). It only takes external overlays from the first one,
# where MangoHud's overlay lives too, so Monado's window has to go there.
service_display=${DISPLAY:-}
if [ "${SDVR_PASSTHROUGH_INPUT:-1}" = 1 ]; then
	if [ -n "${SDVR_OVERLAY_DISPLAY:-}" ]; then
		service_display=$SDVR_OVERLAY_DISPLAY
	elif [ -n "${GAMESCOPE_WAYLAND_DISPLAY:-}" ] && [ -S /tmp/.X11-unix/X0 ]; then
		service_display=:0
	fi
fi
echo "App DISPLAY=${DISPLAY:-<unset>}, Monado DISPLAY=${service_display:-<unset>}," \
	"STEAM_GAME_DISPLAY_0=${STEAM_GAME_DISPLAY_0:-<unset>}, GAMESCOPE_WAYLAND_DISPLAY=${GAMESCOPE_WAYLAND_DISPLAY:-<unset>}"

# Steam starts games with its overlay preloaded and sometimes its runtime's
# libraries first on the search path; keep both out of the service. There is
# no terminal, so the service must not watch stdin. Force X11:
# gamescope only takes Wayland windows when started with --expose-wayland.
# Pass-through input makes Monado's window a gamescope external overlay: drawn
# over the game, never given input, so the game keeps the mouse and keyboard.
env -u LD_PRELOAD -u LD_LIBRARY_PATH \
	DISPLAY="$service_display" \
	XRT_NO_STDIN=1 \
	XRT_COMPOSITOR_FORCE_XCB=1 \
	XRT_COMPOSITOR_XCB_FULLSCREEN=1 \
	XRT_COMPOSITOR_XCB_PASSTHROUGH_INPUT="${SDVR_PASSTHROUGH_INPUT:-1}" \
	STEAMDECK_VR_LOG="${STEAMDECK_VR_LOG:-info}" \
	"$service" &
service_pid=$!

# Wait for the service to be ready for clients.
for _ in $(seq 100); do
	[ -S "$socket" ] && break
	if ! kill -0 "$service_pid" 2>/dev/null; then
		echo "monado-service exited during startup, see above."
		exit 1
	fi
	sleep 0.1
done
if [ ! -S "$socket" ]; then
	echo "monado-service did not open $socket within 10 s."
	exit 1
fi

if [ $# -eq 0 ]; then
	set -- hello_xr -g Vulkan2
fi

export XR_RUNTIME_JSON=$runtime_json
echo "Running: $*"
# Give the app a stdin that stays open but never delivers anything: hello_xr
# quits on the first key (or end of input), and Game Mode gives no terminal.
if [ "${SDVR_HIDE_APP_WINDOW:-0}" = 1 ]; then
	# gamescope only shows windows it can tie to the running Steam game.
	env -u SteamGameId "$@" < <(exec sleep infinity)
else
	"$@" < <(exec sleep infinity)
fi
status=$?
kill "$!" 2>/dev/null
echo "App exited with status $status"
exit $status
