You doing a project of converting a broken mouse into a bluetooth wireless mouse with gesture controls. You are using this mouse:

Mouse: Redragon Sniper Pro M801P-RGB

Weight & Size

Product Weight: 0.159kg
Product Size(L x W x H): 12.2*8.2*4.2cm

Components:
- Raspberry Pi Pico W
- 2xAA Batteries
- IMU module MPU-9250 / MPU-6500 / MPU-9255

All the guts of the mouse have been taken out. The idea is to reuse the main PCB of the mouse and and use the Pico W to sniff the mouse signals and relay them to the PC over bluetooth, then also use the IMU to add gesture scrolling where the user picks up the mouse and tilts to scroll.

Your task is to create a platformIO project for the Pico W. Which has all the necessary bits for this project. The hardware is not ready yet, so this project needs to setup USB host mode on it's correct pin and then it advertises itself as a Wireless Mouse over Bluetooth and send the keypress of the letter "a" every 2s to the connected device. Also initialize and load the package for the IMU. So basically set everything up but only the Bluetooth part can be tested right now.

> The original 2-second "a" test has been replaced by the full mouse-forwarding
> and presentation-pointer implementation described below.

## Firmware

The PlatformIO project lives in this folder and targets the **Raspberry Pi Pico W**
using the `arduino-pico` core (Earle Philhower) with Bluetooth and Adafruit TinyUSB.

### Build and flash

```sh
cd MouseSoftware
pio run                 # build
pio run -t upload       # flash (hold BOOTSEL if the Pico is not already in UF2 mode)
pio device monitor      # 115200 baud USB serial log
```

The build produces `.pio/build/pico_w/firmware.uf2`, which can also be copied to
the Pico W mass-storage device manually.

### What the current firmware does

- Advertises a **BLE mouse** named `MayDarkness Mouse`.
- Runs a **USB host port** on GPIO16/17 (Pico-PIO-USB) and sniffs the original
  mouse PCB. It parses the mouse's HID report descriptor so movement, wheel,
  horizontal pan and the mouse buttons are forwarded over BLE. USB movement is
  scaled by `USB_MOUSE_SENSITIVITY_PERCENT` (25 = quarter speed) with fractional
  counts carried over. High-rate motion is coalesced and split into HID-sized
  chunks without losing clicks. (The BLE HID descriptor exposes the standard
  five-button mouse; buttons 6+ reported by the original mouse are decoded but
  not represented on the BLE side.)
- Shaking the mouse enters **presentation pointer mode**:
  - **LEFT click** sets (or re-sets) the pointing center.
  - Rotating the mouse after centering moves the cursor like a laser pointer.
  - **RIGHT click** returns to normal mouse mode.
  - Physical mouse movement is ignored while pointing, but wheel/pan and the
    extra buttons still work (handy for changing slides).
- Pressing **LEFT+RIGHT together while in presentation mode** enters **Xbox
  gamepad mode**: the BLE device exposes a 6-axis/32-button HID gamepad with
  IMU roll/pitch on the left stick, left click = A, right click = B, middle
  click = X, and the wheel as a sticky Z axis. Shake again to leave gamepad
  mode.
- Initialises the **MPU-9250 / MPU-6500 / MPU-9255** on I2C0 and uses it for
  the shake gesture, pointer orientation and gamepad left stick.

### Default pinout

All signals and power used by the firmware are on the **right-hand header row**
(pins 21-40), so the Pico W can be soldered along one edge of the perf board.
The left row (pins 1-20) is unused.

| Signal | Pico W GPIO | Physical pin | Notes |
| --- | --- | --- | --- |
| USB host D+ | GPIO16 | 21 | 27 Ω series resistor recommended |
| USB host D- | GPIO17 | 22 | 27 Ω series resistor recommended |
| IMU SDA | GPIO20 | 26 | I2C0, 3.3 V pull-up |
| IMU SCL | GPIO21 | 27 | I2C0, 3.3 V pull-up |
| IMU 3V3 | 3V3(OUT) | 36 | Pico's regulated 3.3 V |
| Common GND | GND | 23, 28, 33, 38 | IMU, boost converter and USB ground |
| Pico supply | VSYS | 39 | 5 V boost output |
| Pico VBUS | VBUS | 40 | do **not** power the board here |

### Power wiring

```
2×AA ──> boost converter (5 V) ──┬──> Pico VSYS (pin 39)
                                 └──> USB-A VBUS (always on)
Pico 3V3(OUT) (pin 36) ──> IMU VCC
GND ──────────────────── common ground everywhere
```

Power the Pico through **VSYS**, not the VBUS pin. VSYS is the Pico's external
supply input and its onboard buck-boost regulator makes the 3.3 V for the IMU.
VBUS (pin 40) is tied to the Pico's own USB connector; feeding 5 V into it can
back-feed the PC while you are programming the board.

The same boost 5 V rail supplies the downstream USB port permanently, so
`PIN_USB_VBUS_EN` is `-1` in `include/config.h`. GPIO22 is unused and free for
other things.

Pin assignments, the BLE name and the IMU bus are all in
`include/config.h`. The USB D+ pin is also defined in `platformio.ini` because
it must be visible to the Pico-PIO-USB configuration.

USB mouse movement can be scaled with `USB_MOUSE_SENSITIVITY_PERCENT`:
`100` = unchanged, `25` = quarter speed (default), `50` = half. Wheel and
buttons are not scaled.

For pointer orientation the firmware calibrates at boot: keep the mouse still
in its normal resting position for a few hundred milliseconds while it starts.
It records the gravity direction and gyro bias, then derives mouse-aligned
yaw/pitch/roll axes, so an IMU that is mounted tilted in the shell is
compensated automatically. If the module is also rotated around the vertical
axis, set `IMU_MOUNT_YAW_OFFSET_DEG` to the mounting angle (try ±90 or 180).

### Testing

**Normal mouse forwarding**

1. Flash the Pico W and open the serial monitor.
2. Remove any old `MayDarkness Mouse` pairing from the previous test firmware,
   then pair again (the device is now mouse-only, so hosts must re-read its HID
   descriptor).
3. Move the original mouse, click its buttons and use the wheel/pan. Everything
   should behave like a normal Bluetooth mouse. On connect the serial log prints
   the detected VID/PID and parsed report layout.

**Presentation pointer mode**

1. Shake the mouse: the log should print
   `Presentation pointer mode: LEFT click = set center, RIGHT click = mouse mode`.
2. Hold the mouse still and left-click once to set the center.
3. Rotate the mouse (yaw left/right, tilt up/down) to move the pointer. Returning
   to the center orientation brings the pointer back to where it started.
4. Right-click to return to normal mouse mode.

The left/right clicks used for mode control are consumed locally and are not
sent to the host, so exiting does not open a context menu.

### Xbox gamepad mode

While in presentation mode, press **LEFT and RIGHT together** (both buttons
overlapping) to enter Xbox gamepad mode. The BLE HID report map includes a
6-axis, 32-button gamepad collection in addition to the mouse.

If you have not re-paired since the gamepad collection was added, remove
`MayDarkness Mouse` from the host's Bluetooth list and pair again.

Gamepad mapping:

| Input | Gamepad |
| --- | --- |
| IMU roll (tilt left/right) | Left stick X |
| IMU pitch (tilt up/down) | Left stick Y |
| Left click | A (button 1) |
| Right click | B (button 2) |
| Middle click | X (button 3) |
| Wheel up / down | +Z / −Z, sticky (holds its value) |

The stick axis returns to center at the orientation where you entered gamepad
mode; the Z axis stays where the wheel left it. Shake to leave gamepad mode.

This is a standard Bluetooth HID gamepad with an Xbox-style layout; the host
may label it generically rather than as a Microsoft Xbox pad. Use it directly
in games, or map it through Dolphin's Emulated Wii Remote (SDL) input if you
need a Wii controller (Mario Kart: map accelerate/drift to A/B and steer with
the left stick X axis).

Tuning in `include/config.h`:

- `XBOX_STICK_X_SIGN`, `XBOX_STICK_Y_SIGN`
- `XBOX_STICK_X_FULL_RAD`, `XBOX_STICK_Y_FULL_RAD`
- `XBOX_AXIS_DEADZONE_RAD`
- `XBOX_Z_STEP` (Z units per wheel notch)
- `IMU_ROLL_GYRO_SIGN` if the stick X direction is inverted

If pointing axes are swapped or inverted, first check the boot calibration: the
mouse must be still in its normal position at startup. Then adjust
`IMU_MOUNT_YAW_OFFSET_DEG`, `IMU_YAW_GYRO_SIGN`, `IMU_PITCH_GYRO_SIGN`,
`IMU_POINTER_X_SIGN` and `IMU_POINTER_Y_SIGN`. Pointer travel is set with
`IMU_POINTER_PIXELS_PER_RADIAN` (1800 px/rad by default). Shake sensitivity is
tuned there as well. Yaw is gyro-integrated and will drift slowly; the left
click re-centers it.

### USB bring-up diagnostics

The firmware prints a `[usb]` status line once a second and keeps retrying while
no mouse is detected:

- the USB host is started after BLE initialization, then re-initialized every
  second if the TinyUSB host stack is inactive;
- while no USB device is mounted it pulses a 20 ms USB bus reset every
  3 seconds;
- if a mouse mounted but no input reports have arrived, it re-arms the HID
  endpoint every second;
- it prints the raw D+/D- levels, a decoded line state, the PIO USB frame
  counter, the mounted device/HID interface count and the report/parse
  counters.

Example (no device attached):

```
[usb] init: D+ = GP16, D- = GP17 (DPDM), mouse VBUS always on, clock = 120 MHz
[usb] PIO map: tx pio1/sm3, rx pio0/sm2, eop sm3, dma9
[usb] t=4s loop=4321 host=active init=ok/1 resets=1 clk=120MHz vbus=n/a D+=0 D-=0 line=SE0 sof=4002 devs=0 hid=0 mouse=no
[usb]   reports=0 parsed=0 parseErr=0 drop=0 hidMountCb=0 hidUmountCb=0 devMountCb=0 devUmountCb=0
[usb] no device: D+ never goes high. Check the mouse 5V VBUS first (measure it at the mouse), then GND, D+ on GP16, D- on GP17, and a data-capable cable
```

`loop` must keep increasing (core 1 is alive) and `sof` must keep increasing
(the PIO USB 1 ms frame timer is running). A frozen `sof` with
`host=active` points at a PIO/BLE resource conflict.

D+/D- line states:

| State | Meaning |
| --- | --- |
| `SE0` | No full-speed device: check VBUS, GND, data cable, D+/D- wiring |
| `FS-IDLE` | Device pull-up seen but it never enumerated: D+/D- swapped or PIO conflict |
| `LS-IDLE` | Low-speed idle: a mouse should be full-speed, so D+/D- are probably swapped |
| `SE1` | Invalid bus state: check for shorts or swapped pins |
| `RESET` | The diagnostic bus-reset pulse is active |

A mounted mouse prints `mouse=YES` plus its VID/PID, report ID, axis widths and
whether wheel/pan/buttons were found. If mounting succeeds but `reports` stays
at zero, the descriptor parsed but the device is not sending input reports.

Set `USB_HOST_DIAGNOSTICS` to `0` in `include/config.h` to silence the periodic
output once the wiring is confirmed.

### Finding the USB-C D+/D- pins

If the connector is unlabeled, two diagnostic builds help identify D+/D-.
Both skip BLE and the IMU so the Pico is only doing USB probing.

**Safety and prerequisites**

- **Never connect VBUS (5 V) to a Pico GPIO.** Identify VBUS and GND on the
  connector with a multimeter before wiring anything to the Pico.
- The mouse must be powered (5 V on its USB VBUS) for D+ to show its 1.5k
  pull-up.
- If this is a real USB-C device link, the host side needs Rp pull-ups on CC1
  and CC2 (for example 56k to 5 V). Without CC termination a USB-C mouse may
  never power up or present data. If you are only using the C connector as a
  physical connector for a USB-A cable, CC can be ignored.
- Edit `USB_PIN_PROBE_PINS` in `include/config.h` to the three Pico GPIOs wired
  to the three candidate connector pins.

**A. Electrical probe** (`env:usbscan`)

```sh
pio run -e usbscan -t upload
pio device monitor
```

Each candidate is read first with an internal pull-down, then with an internal
pull-up:

| pulldown | pullup | Meaning |
| --- | --- | --- |
| 1 | 1 | D+ (device 1.5k pull-up), or mistakenly a 3V3 pin |
| 0 | 1 | high-Z: likely D- (or unconnected/another pair) |
| 0 | 0 | pulled low: likely CC/GND (5.1k), or a low-speed pull-down |

If D+ and D- are found on consecutive GPIOs the probe automatically configures
the USB host and the normal `[usb]` diagnostics confirm enumeration. If the pins
are not consecutive, rewire them: Pico-PIO-USB requires D- = D+ + 1 or D- = D+ - 1.

**B. Brute-force pair scanner** (`env:usbscanpairs`)

If the electrical signature is ambiguous, this build tries every consecutive
pair and both orientations, rebooting between attempts:

```sh
pio run -e usbscanpairs -t upload
pio device monitor
```

Progress is kept in the RP2040 watchdog scratch registers, so power-cycle the
Pico before re-running a scan. On success it prints the winning D+/D- pins; if
all pairs fail, check VBUS, GND, the data cable and USB-C CC termination.

**After a pair is found**

1. Set `PIN_USB_HOST_DP` to the D+ GPIO in `platformio.ini`.
2. Set `PIN_USB_HOST_DM_REVERSED` in `include/config.h` to `0` when
   D- = D+ + 1, or `1` when D- = D+ - 1.
3. Flash the normal `pico_w` environment with `pio run -t upload`.

The firmware corrects the Pico-PIO-USB input inversion before displaying the
D+/D- levels, so `SE1` in the diagnostics means both lines are physically high,
not an artifact of the PIO input override.

### If the mouse is detected but does not enumerate

`line=FS-IDLE` with `devs=0` means the mouse's D+ pull-up is visible (so it is
powered and D+ is connected), but USB enumeration is not completing. In that
case:

- Try the USB-only builds:

  ```sh
  pio run -e usbtest -t upload           # Pico W build, BLE/IMU off
  pio run -e usbtest_nowifi -t upload    # non-W build: CYW43 never initialized
  pio device monitor
  ```

  If enumeration works in `usbtest` but not the normal build, BLE/PIO
  coexistence is the problem. If it works in `usbtest_nowifi` but not
  `usbtest`, the CYW43/WiFi PIO usage is conflicting. If neither works, the
  problem is on the USB lines/signal integrity.
- **D+ being high does not prove D- is connected.** The host pull-down holds
  an open D- low, which also looks like `FS-IDLE`. Continuity-check GP17 to the
  mouse's D- wire/pad.
- Add **22–27 Ω series resistors** on D+ and D- close to the Pico, keep the
  data wires short and ideally twisted with GND, and avoid breadboard stubs.
  Pico-PIO-USB bit-bangs full-speed USB, so signal integrity matters.
- Check that the cable is a real data cable (not charge-only) and that the
  mouse and Pico share a solid ground.
- `devMountCb=0` means TinyUSB never completed device enumeration;
  `devMountCb>0` with `hidMountCb=0` means the device enumerated but the HID
  interface did not mount.
- `sof` increasing only proves the 1 ms frame timer is running, not that the
  PIO TX/RX path is clean.

### Hunting for the D- pin

If D+ is wired but D- is still unknown, flash the handshake test and touch the
GP17 wire to each candidate pin on the mouse PCB. The firmware resets/retries
USB every 3 seconds and prints a compact line each attempt:

```sh
pio run -e usbtest_nowifi -t upload    # CYW43/BLE/IMU never initialized
pio device monitor
```

```
[test] handshake 1: D+=1 D-=0 line=FS-IDLE devs=0 - move the D- probe to the next pin
[test] handshake 2: D+=1 D-=0 line=FS-IDLE devs=0 - move the D- probe to the next pin
[test] DEVICE ENUMERATED! D+=1 D-=0 devs=1 mouse=YES
```

Hold the probe on each pin for at least one full 3-second cycle. When the
device enumerates, that is the D- pin. If `usbtest_nowifi` does not work, try
the Pico W build `pio run -e usbtest -t upload`; it still skips BLE/IMU but
initializes the CYW43 radio.

### Project layout

```
platformio.ini          build flags, libraries and 120 MHz clock
include/config.h        pins, BLE name, shake/pointer tuning, probe pins
src/main.cpp            BLE mouse bring-up and setup/loop glue
src/hid_mouse.cpp       HID report-descriptor parser (report IDs, 8/16-bit axes)
src/usb_host.cpp        TinyUSB/Pico-PIO-USB host, queue and report decoding
src/usb_pin_probe.cpp   electrical D+/D- probe (env:usbscan)
src/usb_pin_scan.cpp    brute-force pair scanner (env:usbscanpairs)
src/mouse_controller.cpp mouse/presentation mode state machine and pointer
src/ble_hid.cpp         raw relative mouse reports on the BLE HID device
src/imu.cpp             MPU-925x init, shake detector and orientation tracking
```

### Notes / known limitations

- The RP2040 cannot act as a native USB host, so host mode is bit-banged and
  **requires a system clock that is a multiple of 12 MHz**. This project runs at
  120 MHz (`board_build.f_cpu`).
- On the Pico W, PIO is shared with the CYW43 radio; `src/usb_host.cpp` applies
  the PIO state-machine/channel remapping from Pico-PIO-USB issue #46.
- The IMU code accepts the WHO_AM_I values for the MPU-6500 (`0x70`),
  MPU-9250 (`0x71`) and MPU-9255 (`0x73`), and probes both I2C addresses
  `0x68`/`0x69`. Only the accelerometer and gyroscope are used; the
  magnetometer is ignored.
- Shake detection runs at ~100 Hz with the accelerometer on ±4 g and the
  gyroscope on ±500 °/s. Thresholds and cooldown are in `include/config.h`.
- The USB host switches boot-capable mice to **report protocol** and parses the
  HID descriptor, so wheel/pan and extra buttons survive. Only the first
  mouse-like HID interface is used; keyboard/consumer interfaces on the same
  device are ignored.
- Report-protocol layouts with unusual field ordering/padding that the parser
  cannot identify fall back to the standard boot mouse layout (buttons, X, Y,
  wheel). Check the startup log to see which layout was detected.
- Presentation orientation is integrated from the gyroscope: pitch is relative
  to boot and yaw will drift slowly over time. The left-click center operation
  re-zeroes it; there is no magnetometer-based absolute heading.

