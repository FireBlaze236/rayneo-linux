# rayneo-linux

Open-source Linux driver for RayNeo Air AR glasses: 3DoF head tracking from the
glasses' motion sensor, and head-tracked virtual screens for KDE Plasma (Wayland).

On Linux the glasses work as a plain HDMI/DisplayPort monitor, but nothing reads their
motion sensor, so the picture is glued to your face. This project reads the sensor and
turns the glasses into AR screens: virtual monitors that float in space around you and
stay put while you look around, like RayNeo's own Windows app.

- **Head tracking**: 500 Hz IMU, gyro + accelerometer fusion with automatic gyro-bias
  calibration, motion prediction and a jitter stabilizer for steady text.
- **Several virtual screens**: each one is a real KDE monitor you can move windows to,
  shown as a flat panel at a real position in 3D space. New screens line up side by side
  like monitors on a desk, and KDE's mouse order follows what you see. The layout is
  saved and restored on the next launch, without asking again.
- **Per-screen follow locks**: a screen can follow your head left-right, up-down, or both,
  while the others stay put.
- **Control mode** on a global shortcut to move, resize, tilt, turn towards you, lock,
  add and remove screens, without keys that typing could trigger by accident.
- **One app to launch**: it starts and stops everything else it needs.
- **Safe for the glasses**: only a short allowlist of runtime commands is ever sent
  (sensor on/off, device info, 2D/3D, brightness). Firmware, bootloader and
  settings-saving commands are refused in code. Nothing is flashed or stored on the glasses.

> Not affiliated with RayNeo or TCL. Use at your own risk.

## Supported setups

| | Tested | Notes |
|---|---|---|
| Glasses | RayNeo **Air 4s** (USB `1bbb:af50`) | Other Air models share the USB id and protocol but are untested; their sensor axes may differ (see [Other models](#other-models)). |
| Desktop | KDE Plasma 6.8, Wayland | Virtual screens, shortcuts and screen arrangement use KDE. The driver itself (`rayneod`) works on any desktop. |
| GPU | NVIDIA RTX 5080 (proprietary driver) | Plain OpenGL 3.3; nothing NVIDIA-specific. |
| Distro | CachyOS / Arch | Any distro with the packages below. |

## Install

### 1. Dependencies

Arch / CachyOS:

```sh
sudo pacman -S --needed base-devel cmake glm sdl3 libepoxy pipewire glib2 \
    qt6-base kglobalaccel libkscreen xdg-desktop-portal-kde python
```

On other distros, install the equivalents: CMake, a C++20 compiler, GLM, SDL 3, libepoxy,
PipeWire and GIO development files, Qt 6 and KF6 GlobalAccel (for the shortcuts),
`kscreen-doctor`, `xdg-desktop-portal-kde` and Python 3.

### 2. Build and install (into `~/.local`, no root needed)

```sh
git clone https://github.com/FireBlaze236/rayneo-linux.git
cd rayneo-linux
cmake -S . -B build -DCMAKE_INSTALL_PREFIX="$HOME/.local"
cmake --build build -j
cmake --install build
```

This installs the programs to `~/.local/bin` and a **RayNeo AR Screens** entry to the
app menu.

### 3. Let your user talk to the glasses (one time, needs root)

The glasses' sensor interface is root-only by default. This udev rule gives the logged-in
user access to it (and to nothing else):

```sh
sudo install -m 644 udev/70-rayneo-air.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger --subsystem-match=hidraw
```

Then unplug and replug the glasses if they were connected.

## Use

1. Plug in the glasses (they show up as a normal second monitor).
2. Start **RayNeo AR Screens** from the app menu.
3. The first time, KDE asks what to show: choose the option to share a **new virtual
   screen**. (A real monitor or a single window also works; don't pick the glasses'
   own screen.) The choice is remembered, so later launches skip this dialog.
4. A screen appears in front of you and stays fixed in space as you look around.
   Move the mouse to the right, past the main monitor and the glasses' own output, and
   it enters the virtual screen. Drag windows there like on any monitor.

### First steps

- **Recenter** (screens drifted, or you moved your chair): Meta+Space, look roughly at
  the screen you want in front, **Enter**. The whole arrangement turns with it; nothing
  moves relative to anything else. **Meta+Ctrl+Home** is the full reset (also shows hidden
  screens and stops following). **Shift+Enter** moves only the selected screen in front.
- **Build a wall of screens**: look at a screen and press **Meta+Ctrl+N**. Pick "new
  virtual screen" in the dialog; it appears to the right, on the same plane and at the
  same size. Repeat for more.
- **Rearrange**: Meta+Space, look at a screen, then arrows / `+` `-`.
  Press `L` to turn every screen to face you from where it is.
  Leave control mode and KDE's monitor order updates to match.
- **A screen that stays with you**: in control mode, **Shift+←** makes the selected
  screen follow your head left-right; **Shift+↑** adds up-down. Press again to release.
- **See the room**: **Meta+Ctrl+H** hides everything; press again to bring it back.

### Shortcuts

Always available while the app runs (none of them takes a key you type in normal text):

| Shortcut | Action |
|---|---|
| **Meta+Space** | control mode on / off (see below) |
| **Meta+Ctrl+Home** | reset the view: show all screens, stop following, put them in front of you |
| **Meta+Ctrl+N** | add a new virtual screen (KDE asks what to show) |
| **Meta+Ctrl+H** | hide / show all screens (clear view of the room) |
| **Meta+Ctrl+F** | screens follow your head (like a normal monitor) / stay in space |
| **Meta+Ctrl+Q** | quit: virtual screens close, the glasses become a normal monitor again |

### Control mode

Press **Meta+Space**. A message on the main monitor confirms it, the screen you are
looking at gets an orange frame, and these keys act on it:

| Key | Action |
|---|---|
| Arrows | slide the screen along its wall (left / right / up / down) |
| `+` / `-` | bigger / smaller |
| `0` | default size |
| Ctrl+← / Ctrl+→ | tilt **all** screens counter-clockwise / clockwise relative to your head (roll), e.g. when the glasses sit slightly crooked |
| Shift+← / Shift+→ | screen follows your head **left-right** (toggle) |
| Shift+↑ / Shift+↓ | screen follows your head **up-down** (toggle) |
| Enter | **recenter**: the whole arrangement turns around you so the selected screen is in front; the screens keep their positions relative to each other |
| Shift+Enter | bring only the selected screen in front of where you look, facing you |
| `L` | turn **all** screens to face you where they are ("look at"; a flat wall curves around you) |
| Tab | select the next screen |
| Delete | close the selected screen |
| Esc or Meta+Space | leave control mode |

Screens are flat panels at real positions in space around you. A new screen continues
the "wall" of the screen you're looking at, to its right, like monitors side by side on a
desk. The follow locks are per screen: a screen that follows left-right stays beside you
as you turn but stays put when you look up or down (handy for a chat or a video); lock
both axes and it behaves like a normal monitor glued to your view. Unlocking leaves the
screen where it is.

The only letter key in control mode is `L`, whose effect is harmless, so typing while it
is on can't hide, close or quit anything; the keys above don't reach your apps until you
leave it (it also ends by itself after 10 s
without one of them). All shortcuts can be changed in **System Settings → Keyboard →
Shortcuts → RayNeo AR Screens**.

### Display layout

While the app runs, KDE's monitors are lined up left to right as

```
main monitor(s) | glasses' own output | virtual screen 1 | virtual screen 2 | ...
```

with the virtual screens in the same left-to-right order as they are in space, so the
mouse moves from one to the next the way you see them. On quit the glasses go back next to
the main monitor.

### Command line

`rayneoctl` talks to the running pieces:

```sh
rayneoctl status                 # glasses, sensor rate, calibration, pose, firmware info
rayneoctl recenter               # put the screens in front of you
rayneoctl watch                  # live yaw / pitch / roll
rayneoctl sbs on|off             # 3D side-by-side / 2D display mode
rayneoctl brightness up|down
rayneoctl screen status          # screens, positions, sizes
rayneoctl screen zoom in|out|reset
rayneoctl screen move left|right|up|down
rayneoctl screen depth farther|closer   # distance (looks like resizing; keeps walls aligned)
rayneoctl screen roll left|right|reset   # tilt all screens relative to your head
rayneoctl screen lock horizontal|vertical
rayneoctl screen face [all|selected]   # turn screens to face you
rayneoctl screen recenter selected     # turn the arrangement so that screen is in front
rayneoctl screen add | remove | reset | quit
```

`rayneo-screen --help` lists the renderer's options, for example `--fov` (the glasses'
diagonal field of view, default 46°: tune it if screens seem to drift slightly as you
turn), `--stabilize 0` to switch the jitter filter off, or `--pick` to forget the saved
screens and choose again.

## Troubleshooting

| Problem | Fix |
|---|---|
| `rayneoctl status` shows `connected: no` with the glasses plugged in | Install the udev rule (step 3) and replug the glasses. |
| Screens don't move with your head | `rayneoctl status` should show `imu: streaming, 500 Hz`. If not, replug the glasses. |
| Screen drifted off, is hidden, or follows your head | **Meta+Ctrl+Home** resets the view. |
| The dialog appears on every launch | The choice is stored in `~/.config/rayneo/`; make sure that folder is writable. |
| Mouse ends up somewhere odd after a crash | Run `rayneo-arrange --restore`, or fix the layout in Display Settings. |
| Start over with the screen layout | `rm -r ~/.config/rayneo` (or launch with `rayneo-screen --pick`). |

Logs: start `rayneo-screen` from a terminal to see what each part is doing.

## Known limitations

- **KDE Plasma only** for the screens, shortcuts and layout (the head-tracking driver
  works anywhere).
- **Virtual screens are 1920x1080**: KDE's portal picks the size.
- **Frames are copied through system memory** (about 0.5 GB/s per 1080p screen at 60 fps).
  Fine for a few screens; zero-copy GPU sharing (DMA-BUF) is planned.
- **3DoF only**: the glasses track rotation, not position, so leaning in doesn't move you
  closer to a screen.
- **KDE removed a virtual screen by itself once** during testing, without any message
  saying why. If a screen goes black or the mouse can't reach it, quit (Meta+Ctrl+Q) and
  start the app again; the screens come back without the dialog. Automatic recovery is
  planned.
- **The glasses' own output stays in the layout** between the main monitor and the
  virtual screens. The mouse crosses it on the way (the cursor is visible there, at a fixed
  spot in your view).

## Uninstall

```sh
xargs rm -v < build/install_manifest.txt
sudo rm /etc/udev/rules.d/70-rayneo-air.rules
rm -r ~/.config/rayneo
```

## How it works

| Program | Role |
|---|---|
| `rayneod` | Opens the glasses' HID interface (hidraw), switches the sensor stream on, fuses it into a head orientation and publishes it through shared memory. Handles replugging and the glasses' sleep/wake. |
| `rayneo-screen` | The app. Fullscreen window on the glasses (it never takes the keyboard). Each screen is a KDE screen-cast portal session, normally a new virtual monitor, captured through PipeWire and drawn as a flat panel with a 3D position, size and facing; the view counter-rotates with the predicted, stabilized head pose. It matches each session to the KDE monitor it created, so KDE's order can follow the order in space. Starts `rayneod` and `rayneo-shortcuts` when needed and stops them on quit. |
| `rayneo-shortcuts` | Registers the global shortcuts with KDE; grabs the control-mode keys only while control mode is on and shows Plasma on-screen messages. |
| `rayneo-arrange` | Lines up the KDE outputs (finds the glasses by the name in their EDID; `--order` gives the virtual monitors' left-to-right order). |

Settings live in `~/.config/rayneo/`: `screens.conf` (one line per screen: position,
width, facing and follow locks, plus the view tilt) and one portal restore token per screen.

The glasses speak 64-byte HID reports: the host sends `66 <command> <value> …`, the
glasses answer `99 <type> …`. Type `0x65` frames carry the IMU sample (accelerometer in
m/s², gyroscope in °/s, as little-endian floats) at 500 Hz. The full list of commands this
project sends is in [`src/common/protocol.h`](src/common/protocol.h).

### Other models

The sensor-to-head axis mapping was measured on a worn Air 4s (`tools/record.py` plus
`fusion-replay`) and lives in one function, `sensorToHead()` in
[`src/daemon/fusion.h`](src/daemon/fusion.h). Other RayNeo models are reported with
different axes. If yours tracks the wrong way (e.g. turning left tilts the screen),
record a short session and open an issue:

```sh
python3 tools/record.py moves.csv --seconds 30   # stop rayneo-screen first
# look straight, turn left and back, look up and back, tilt left ear down and back
```

## Development

```sh
python3 tools/probe.py              # device info + 3 s sensor capture with statistics
python3 tools/probe.py --watch      # live raw sensor values
./build/fusion-replay tests/data/air4s_axes_left_up_leftear.csv 0.5 8.0
```

The replay runs a recorded Air 4s session (turn left, look up, left ear down) through the
same axis mapping and filter as `rayneod`. With a recenter at 8 s (looking straight
ahead) it should read about yaw +65° at the left turn (16–18 s), pitch +26° at the look
up (24–26 s, from about −9° before) and roll +37° at the left-ear tilt (31–33 s).

## Credits

The USB protocol is based on the RayNeo SDK headers and reverse-engineering work published
in [verncat/RayNeo-Air-3S-Pro-OpenVR](https://github.com/verncat/RayNeo-Air-3S-Pro-OpenVR),
and was checked against an Air 4s.

## License

[MIT](LICENSE)
