# Steam Deck VR headset: setup guide

From building this Monado branch to playing Minecraft in VR with Vivecraft,
using the Deck's own controls as a normal controller.

Everything is done in **Desktop Mode** with Konsole open. Paths assume the
user is `deck`.

## 0. Get the code onto the Deck

Clone or pull the `steamdeck4vr` branch on the Deck, or copy it over from
another machine:

```
rsync -a --exclude build ~/monado/ deck@steamdeck:~/monado/
```

## 1. Install the build tools and headers

SteamOS strips header and pkg-config files from its packages, so reinstall
the ones the build needs. Package installs are wiped by SteamOS updates;
repeat this step after an update if a build fails.

```
sudo steamos-readonly disable
sudo pacman-key --init
sudo pacman-key --populate archlinux holo

sudo pacman -S --needed base-devel git cmake ninja eigen glslang python openxr pkgconf
sudo pacman -S --overwrite '*' glibc linux-api-headers vulkan-headers vulkan-icd-loader \
  libx11 libxcb libxau libxdmcp libxrandr libxrender libxext xorgproto \
  libdrm libffi wayland wayland-protocols hidapi libusb systemd-libs \
  libbsd libmd mesa libglvnd
```

Check that pkg-config resolves everything:

```
pkg-config --cflags --libs xcb xcb-randr x11-xcb xrandr wayland-client libdrm libbsd > /dev/null && echo OK
```

It should print `OK`. If it names a missing package, reinstall that one with
`sudo pacman -S --overwrite '*' <name>` and check again.

## 2. Build Monado

```
cd ~/monado
rm -rf build
cmake -G Ninja -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo 2>&1 | grep -E "OPENGL|XCB|XLIB|XRANDR|WAYLAND|LIBBSD|STEAMDECK"
ninja -C build
```

Every line the `grep` shows should say `ON`, except `OPENGLES`, which isn't
needed. If `XCB` is `OFF`, the service fails later with
`Could not find target factory with identifier 'x11'`. If `OPENGL_GLX` is
`OFF`, OpenGL apps such as Minecraft fail; OpenComposite logs
`Expression is false unexpectedly: pfnXrGetOpenGLGraphicsRequirementsKHR`.

## 3. Make Monado the OpenXR runtime and test it

```
mkdir -p ~/.config/openxr/1
ln -sf ~/monado/build/openxr_monado-dev.json ~/.config/openxr/1/active_runtime.json
```

Terminal 1, the runtime. Keep the Deck still until the log says
`Gyro calibrated`:

```
XRT_COMPOSITOR_FORCE_XCB=1 XRT_COMPOSITOR_XCB_FULLSCREEN=1 ~/monado/build/src/xrt/targets/service/monado-service
```

Terminal 2, a test app:

```
hello_xr -g Vulkan2
```

You should see two side-by-side views that follow the Deck's movement.

To stop: open the on-screen keyboard with **Steam + X** (or use a real
keyboard), **Alt+Tab** to each terminal and press **Enter**.

If the service reports `Address already in use` but nothing is running,
delete the leftover socket: `rm /run/user/1000/monado_comp_ipc`.

## 4. Build OpenComposite and point OpenVR at it

Vivecraft uses OpenVR. OpenComposite translates OpenVR to OpenXR, that is,
to Monado.

```
cd ~
git clone --recurse-submodules https://gitlab.com/znixian/OpenOVR.git
cd OpenOVR
cmake -G Ninja -B build -DCMAKE_BUILD_TYPE=Release
ninja -C build
ls build/bin/linux64/vrclient.so
```

If cmake reports something missing, find the package that owns the file
with `sudo pacman -Fy` then `pacman -F <file>`, and reinstall that package
with `--overwrite '*'`.

Tell OpenVR apps to use OpenComposite:

```
mkdir -p ~/.config/openvr
cat > ~/.config/openvr/openvrpaths.vrpath <<'EOF'
{
  "config": ["/home/deck/.local/share/Steam/config"],
  "external_drivers": null,
  "jsonid": "vrpathreg",
  "log": ["/home/deck/.local/share/Steam/logs"],
  "runtime": ["/home/deck/OpenOVR/build"],
  "version": 1
}
EOF
chmod 444 ~/.config/openvr/openvrpaths.vrpath
```

The `chmod 444` makes the file read-only, so SteamVR can't switch it back.

To try xrizer instead, change the `runtime` line to the xrizer folder.

Lock the system partition again:

```
sudo steamos-readonly enable
```

## 5. Keep Monado's window from taking your input

Monado's fullscreen window covers Minecraft, so by default your mouse clicks
land on Monado and Minecraft loses focus. Setting
`XRT_COMPOSITOR_XCB_PASSTHROUGH_INPUT=1` when you start `monado-service`
(step 8) makes Monado's window ignore the mouse and never take keyboard
focus, so both go to Minecraft underneath.

To keep Monado's window on top of Minecraft, add a KWin rule:

1. Open **System Settings → Window Management → Window Rules → Add New**.
2. Set **Window title** to **Exact Match** with the value `Monado`.
3. Add the property **Keep above other windows** set to **Force: Yes**.
4. Click **Apply**.

## 6. Install the Modrinth App and Vivecraft

Use the AppImage, not the Flatpak. The Flatpak's sandbox blocks access to
OpenComposite and Monado, and may lack libraries they need.

1. Download the **AppImage** from modrinth.com/app and save it in, for
   example, `~/Applications/`.
2. Make it runnable with `chmod +x ~/Applications/Modrinth*.AppImage`, then
   start it and log in with your Microsoft account.
3. Create an instance: pick a Minecraft version that Vivecraft supports
   (check Vivecraft's Modrinth page) and choose **Fabric** as the loader.
4. Open the instance, browse content, search for **Vivecraft** and install
   it. Modrinth adds anything it depends on.
5. Modrinth starts Minecraft with its own `HOME` and `XDG_CONFIG_HOME`, so
   it doesn't see the files from steps 3 and 4. Link them into Modrinth's
   config folder. Check the folder first: with Minecraft running, look at
   `tr '\0' '\n' < /proc/$(pgrep -f MinecraftLaunch | head -1)/environ | grep XDG_CONFIG_HOME`.
   Below is the value seen with data copied from the Flatpak version:
   ```
   d=/home/deck/.var/app/com.modrinth.ModrinthApp/data/ModrinthApp/instance-data/config
   mkdir -p "$d/openvr" "$d/openxr/1"
   ln -sf ~/.config/openvr/openvrpaths.vrpath "$d/openvr/openvrpaths.vrpath"
   ln -sf ~/.config/openxr/1/active_runtime.json "$d/openxr/1/active_runtime.json"
   ```

## 7. Map the Deck's controls

1. In Steam: **Games → Add a Non-Steam Game**. Browse to the AppImage; you
   may need to set the file type to "All files".
2. Open that entry's **Controller settings** and pick the
   **"Keyboard (WASD) and Mouse"** template.
3. Set **R3 (right stick click)** to nothing, because it recenters the
   headset. The right trackpad is handy as a mouse in menus.
4. Always start Modrinth from Steam, or the layout isn't applied.

## 8. Play

1. Start the runtime, and keep the Deck still for a second while the gyro
   calibrates:
   ```
   XRT_COMPOSITOR_FORCE_XCB=1 XRT_COMPOSITOR_XCB_FULLSCREEN=1 XRT_COMPOSITOR_XCB_PASSTHROUGH_INPUT=1 \
     ~/monado/build/src/xrt/targets/service/monado-service
   ```
2. Start Modrinth from Steam, then launch the Vivecraft instance. Leave
   Minecraft windowed; don't press F11. A fullscreen Minecraft minimizes
   itself whenever it loses focus.
3. In the main menu, open **VR Settings** and set the play mode to
   **Seated**. That's keyboard and mouse play, with the headset doing the
   looking.
4. Put the Deck in the headset and **click R3** to set your forward
   direction.
5. For performance, start with a render distance of 6–8 chunks and lower
   Vivecraft's render scale if it stutters.

## Game Mode

`scripts/steamdeck-vr-launch.sh` starts Monado, runs an OpenXR app and stops
Monado when the app exits. Add it to Steam as a non-Steam game (it runs
`hello_xr` by default), or use it in a game's Launch Options:

```
PRESSURE_VESSEL_FILESYSTEMS_RW=$XDG_RUNTIME_DIR/monado_comp_ipc /home/deck/monado/scripts/steamdeck-vr-launch.sh %command%
```

Output goes to `~/steamdeck-vr.log`. Exit with **Steam button → Exit Game**.

Monado's window shows up as a gamescope overlay, the same way MangoHud's
performance overlay does: it is drawn over the game, and the game keeps the
mouse, trackpad and keyboard input. Monado's window only appears once the
app starts VR, so you can use the Modrinth launcher normally before that.
Gamescope only takes overlays from Steam's own X display (`:0`), not from
the games' display (`:1`), so the launcher opens Monado's window on `:0`; the
log's first lines show which displays were used. Set `SDVR_OVERLAY_DISPLAY`
in the Launch Options to pick another display. This is untested on a Deck. If you see the flat game instead of the VR view,
add `SDVR_PASSTHROUGH_INPUT=0 SDVR_HIDE_APP_WINDOW=1` at the start of the
Launch Options; the app then gets no mouse or keyboard input, only the
controller.

## Troubleshooting

| Symptom | Check |
|---|---|
| `Could not find target factory with identifier 'x11'` | Monado was built without XCB. Redo step 1 and rebuild from a clean `build` folder. |
| `Address already in use` | Delete `/run/user/1000/monado_comp_ipc`. |
| `Could not connect to the X server`, or `Failed to init compositor` when an app starts | `monado-service` was started without access to the desktop, for example over SSH. Start it from Konsole on the Deck, or first run `export DISPLAY=:0` and set `XAUTHORITY` (see `ls /run/user/1000/xauth_*`). |
| `Expression is false unexpectedly: pfnXrGetOpenGLGraphicsRequirementsKHR` | Monado was built without OpenGL. Reinstall `mesa` and `libglvnd` (step 1) and rebuild from a clean `build` folder. |
| Vivecraft error 110, "SteamVR couldn't be found" | Modrinth gives Minecraft its own config folder. Link `openvrpaths.vrpath` and `active_runtime.json` into it (see below). |
| Vivecraft says VR failed to start | Is `monado-service` running? Is `active_runtime.json` linked? Look in `opencomposite.log` in the instance folder (open it from Modrinth). |
| You see the flat Minecraft window instead of the VR view | Check the KWin rule matches the title `Monado` exactly. |
| Clicking makes Minecraft disappear or lose the mouse | Monado's window took the click. Start `monado-service` with `XRT_COMPOSITOR_XCB_PASSTHROUGH_INPUT=1`; the log then says `Window passes mouse and keyboard input through`. Keep Minecraft windowed, not fullscreen. |
| Controls don't reach Minecraft | Alt+Tab to Minecraft once. Check that Modrinth was started from Steam. |
| Picture drifts sideways over time | Click R3. Let the Deck rest still for a second now and then, which updates the gyro calibration. |
| Lines bend or the image is blurry | Adjust the lens settings below. |

## Driver settings

Set these as environment variables in front of `monado-service`.

| Variable | Default | Meaning |
|---|---|---|
| `STEAMDECK_VR_LOG` | `info` | Driver log level (`debug` for more). |
| `STEAMDECK_VR_SCREEN_TO_LENS_MM` | `47` | Screen-to-lens distance; keep below the lens focal length (50). |
| `STEAMDECK_VR_LENS_SEPARATION_MM` | `63` | Distance between lens centres. |
| `STEAMDECK_VR_LENS_VERTICAL_OFFSET_MM` | `0` | Lens centre offset from the screen's middle. |
| `STEAMDECK_VR_K1`, `_K2`, `_K3` | `0.441`, `0.156`, `0` | Lens distortion coefficients. |
| `STEAMDECK_VR_CA_RED`, `_CA_BLUE` | `0` | Colour fringing correction. |
| `STEAMDECK_VR_MAX_HALF_FOV_DEG` | `55` | Field of view limit per side. |
| `STEAMDECK_VR_REFRESH_HZ` | auto | Detected: 60 (LCD) or 90 (OLED). |
| `STEAMDECK_VR_SCREEN_W_MM`, `_H_MM` | auto | Detected from the Deck model. |
| `STEAMDECK_VR_HIDRAW` | probe | Force the controller's `/dev/hidrawN` node. |
| `STEAMDECK_VR_IMU_AXES` | `x,y,z` | IMU axis mapping. |
