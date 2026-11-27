# MayDarkness 2026

Wireless Bluetooth mouse built from a Redragon Sniper Pro M801P-RGB shell.

![Hardware wiring](schematic.png)

## Where everything is

- `MouseSoftware/` — PlatformIO firmware (Pico W, BLE HID, USB host, IMU).
- `MouseCase/` — 3D-printed top case and reference images.
- `schematic.png` — wiring and power schematic.

**In the mouse:** the original mouse PCB stays in the bottom shell (sensor, buttons, scroll); the Pico W sits on its right-hand header row in the battery bay; the MPU-9250/6500/9255 is under the top shell near the front; the 2×AA holder and 5 V boost converter are in the battery bay.

## Wiring

- 2×AA (≈3 V) → boost → 5 V → Pico **VSYS** (pin 39) and mouse PCB **VBUS**.
- Mouse USB **D+ → GP16**, **D− → GP17** (27 Ω series resistors recommended).
- IMU **SDA → GP20**, **SCL → GP21**, **VCC → 3V3(OUT)** (pin 36).
- All grounds common. Power the Pico via VSYS, not VBUS (pin 40).

Firmware details: [MouseSoftware/README.md](MouseSoftware/README.md).
