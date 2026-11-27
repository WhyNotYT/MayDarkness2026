#pragma once

// ---------------------------------------------------------------------------
// USB host (Pico-PIO-USB)
// ---------------------------------------------------------------------------
// The Pico W bit-bangs a full-speed USB host port on two consecutive GPIOs.
// D+ is configured below; D- is derived from it and can be either the next or
// previous GPIO.
#ifndef PIN_USB_HOST_DP
#define PIN_USB_HOST_DP 16
#endif

// Data-line order for the normal build. Set to 1 if D- is the GPIO immediately
// *below* D+ (Pico-PIO-USB reversed pinout), 0 if D- = D+ + 1.
#ifndef PIN_USB_HOST_DM_REVERSED
#define PIN_USB_HOST_DM_REVERSED 0
#endif

// D- is derived from D+ and the reversed flag.
#define PIN_USB_HOST_DM (PIN_USB_HOST_DP + (PIN_USB_HOST_DM_REVERSED ? -1 : 1))

// Optional GPIO that drives a VBUS load switch / MOSFET for the downstream
// USB port. Set to -1 when the mouse VBUS is permanently tied to the shared
// 5 V boost rail (this build). The Pico itself must be powered from VSYS, not
// from this pin.
#ifndef PIN_USB_VBUS_EN
#define PIN_USB_VBUS_EN -1
#endif

#ifndef PIN_USB_VBUS_EN_ACTIVE_HIGH
#define PIN_USB_VBUS_EN_ACTIVE_HIGH 1
#endif

// Optional USB-only test build (env:usbtest): skips BLE and the IMU so the PIO
// USB host runs alone. Useful for isolating BLE/PIO interference.
#ifndef USB_TEST_NO_BLE
#define USB_TEST_NO_BLE 0
#endif

// Compact handshake-test output: retry/enumerate every 3 s and print a short
// line each attempt. Used while probing the mouse PCB for the D- pin.
#ifndef USB_HANDSHAKE_TEST
#define USB_HANDSHAKE_TEST 0
#endif

// Pico W PIO/DMA resource map for Pico-PIO-USB. The defaults match the known
// Pico W + CYW43 workaround; they can be overridden from build_flags if a
// resource conflict is suspected.
#ifndef USB_HOST_PIO_TX_NUM
#define USB_HOST_PIO_TX_NUM 1
#endif
#ifndef USB_HOST_PIO_TX_SM
#define USB_HOST_PIO_TX_SM 3
#endif
#ifndef USB_HOST_PIO_RX_NUM
#define USB_HOST_PIO_RX_NUM 0
#endif
#ifndef USB_HOST_PIO_RX_SM
#define USB_HOST_PIO_RX_SM 2
#endif
#ifndef USB_HOST_PIO_EOP_SM
#define USB_HOST_PIO_EOP_SM 3
#endif
#ifndef USB_HOST_DMA_CH
#define USB_HOST_DMA_CH 9
#endif

// ---------------------------------------------------------------------------
// USB-C D+/D- pin probe (diagnostic build)
// ---------------------------------------------------------------------------
// Set to 1 (or build env:usbscan) to identify which of three connector pins are
// D+ and D-. BLE and the IMU are skipped in this mode; after probing, the USB
// host is started with the detected pins if they are on consecutive GPIOs.
//
// WARNING: never put a pin connected to VBUS (5 V) in this list. 5 V on a Pico
// GPIO will damage it. Verify VBUS/GND with a multimeter first.
#ifndef USB_PIN_PROBE
#define USB_PIN_PROBE 0
#endif

// EDIT THIS: the three Pico GPIOs wired to the three candidate USB-C pins.
// Do not include any power pin (VBUS/GND/3V3) here.
// Used by both the electrical probe (env:usbscan) and the brute-force pair
// scanner (env:usbscanpairs).
#define USB_PIN_PROBE_PINS {16, 17, 18}

// Time to let the internal pull-up/pull-down settle before reading each pin.
#define USB_PIN_PROBE_SETTLE_MS 10

// Brute-force pair scanner: reboot between candidate D+/D- pairs until one
// enumerates the mouse. Set by the env:usbscanpairs build.
#ifndef USB_PIN_SCAN_PAIRS
#define USB_PIN_SCAN_PAIRS 0
#endif

// How long to wait for enumeration on each candidate pair before rebooting.
#define USB_PIN_SCAN_WAIT_MS 4000

// ---------------------------------------------------------------------------
// Bluetooth LE HID
// ---------------------------------------------------------------------------
#define BLE_DEVICE_NAME "MayDarkness Mouse"

// ---------------------------------------------------------------------------
// MPU-9250 / MPU-6500 / MPU-9255 IMU (I2C0 on the Pico W)
// ---------------------------------------------------------------------------
// Both pins are on the right-hand header row: GP20 = pin 26, GP21 = pin 27.
#ifndef IMU_I2C_SDA
#define IMU_I2C_SDA 20
#endif

#ifndef IMU_I2C_SCL
#define IMU_I2C_SCL 21
#endif

#define IMU_I2C_CLOCK_HZ 400000

// AD0 low = 0x68 (most GY-9250 boards), AD0 high = 0x69. Both are tried.
#define IMU_I2C_ADDRESS 0x68
#define IMU_I2C_ADDRESS_ALT 0x69

// Shake detector tuning. A deliberate shake easily exceeds 0.5 g of dynamic
// acceleration and 250 deg/s of rotation; normal mouse movement stays below.
// Raise the trigger values if normal movement switches modes by accident.
#define IMU_POLL_INTERVAL_MS 10

#define IMU_SHAKE_TRIGGER_G 0.6f
#define IMU_SHAKE_RELEASE_G 0.35f
#define IMU_SHAKE_TRIGGER_DPS 300.0f
#define IMU_SHAKE_RELEASE_DPS 140.0f

// After a shake, wait until the sensor has been quiet for this long and the
// cooldown has elapsed before the detector can fire again.
#define IMU_SHAKE_SETTLE_MS 120
#define IMU_SHAKE_COOLDOWN_MS 350

// Print the measured acceleration/rotation for each detected shake.
#define IMU_DEBUG_SHAKE 1

// Boot calibration: with the mouse resting in its normal position, capture the
// world-up direction from the accelerometer and the gyro bias. Keep the mouse
// still for ~100 ms at startup. This handles an IMU that is mounted tilted or
// rotated in the case.
#define IMU_CALIBRATION_SAMPLES 50
#define IMU_CALIBRATION_DELAY_MS 2

// If the IMU is also rotated around the vertical axis inside the case, rotate
// the derived forward axis by this offset (degrees) to align pointer left/right
// and up/down with the mouse body.
#define IMU_MOUNT_YAW_OFFSET_DEG 0.0f

// ---------------------------------------------------------------------------
// USB host diagnostics
// ---------------------------------------------------------------------------
// Print a USB status line every second and retry/reset the host while no mouse
// is detected. Set to 0 once the wiring is known-good.
#define USB_HOST_DIAGNOSTICS 1

// How often the core-1 host loop refreshes the diagnostic snapshot.
#define USB_HOST_DIAG_INTERVAL_MS 200

// Retry the TinyUSB host initialization if the stack is not active.
#define USB_HOST_RETRY_INTERVAL_MS 1000

// While no mouse is mounted, pulse a USB bus reset periodically so a connected
// device gets a chance to re-enumerate.
#define USB_HOST_BUS_RESET_INTERVAL_MS 3000
#define USB_HOST_BUS_RESET_LEN_MS 20

// Mouse movement scaling before it is forwarded over BLE. 100 = unchanged,
// 25 = quarter speed (default), 50 = half speed, 200 = double.
#define USB_MOUSE_SENSITIVITY_PERCENT 25

// ---------------------------------------------------------------------------
// Presentation pointer mode
// ---------------------------------------------------------------------------
// Shake the mouse in normal mode to enter presentation pointer mode.
//   LEFT click  -> set / re-set the pointing center
//   RIGHT click -> back to normal mouse mode
//
// Orientation is integrated from the gyroscope. At boot the firmware derives a
// mouse-aligned frame (up from gravity, forward from the IMU's X projection)
// so arbitrary mounting tilt is compensated automatically. If the module is
// rotated around the vertical axis, set IMU_MOUNT_YAW_OFFSET_DEG above.

// Flip these if pointing left/right or up/down is inverted.
#define IMU_YAW_GYRO_SIGN -1.0f
#define IMU_PITCH_GYRO_SIGN -1.0f
#define IMU_POINTER_X_SIGN 1.0f
#define IMU_POINTER_Y_SIGN -1.0f

// Ignore gyro readings below this rate so the pointer does not slowly drift
// while the mouse is held still.
#define IMU_GYRO_DEADBAND_DPS 1.5f

// Cursor travel per radian of rotation away from the center. 1800 px/rad is
// roughly 31 px per degree; adjust to taste.
#define IMU_POINTER_PIXELS_PER_RADIAN 1800.0f

// Angular dead zone around the center (radians) to suppress one-pixel jitter.
#define IMU_POINTER_DEADZONE_RAD 0.0035f

// Clamp the virtual cursor offset so a large/garbage rotation cannot run away.
#define IMU_POINTER_MAX_OFFSET_PX 4000.0f

// ---------------------------------------------------------------------------
// Xbox-style gamepad mode
// ---------------------------------------------------------------------------
// From presentation mode, press LEFT+RIGHT together to enter gamepad mode.
// The BLE HID device exposes a 6-axis, 32-button gamepad:
//   IMU roll/pitch -> left stick X/Y
//   LEFT click -> A, RIGHT click -> B, MIDDLE click -> X
//   Wheel up/down -> +Z/-Z, sticky (the axis holds its value)
// Shake again to leave gamepad mode.
//
// Roll is the left-stick X axis (derived automatically from the calibrated
// frame).
#define IMU_ROLL_GYRO_SIGN 1.0f

// Full stick deflection at this many radians from the entry orientation.
#define XBOX_STICK_X_FULL_RAD 0.5f
#define XBOX_STICK_Y_FULL_RAD 0.5f
#define XBOX_AXIS_DEADZONE_RAD 0.02f
#define XBOX_STICK_X_SIGN 1.0f
#define XBOX_STICK_Y_SIGN 1.0f

// Z-axis change per wheel notch. The value is clamped to ±32767 and does not
// spring back (sticky).
#define XBOX_Z_STEP 4096

// Gamepad report rate while in Xbox mode.
#define XBOX_SEND_INTERVAL_MS 20

// Right-click exit from presentation mode is delayed briefly so that a
// left+right chord can be recognised even if the reports arrive in either
// order.
#define PRESENTATION_CHORD_WINDOW_MS 150
