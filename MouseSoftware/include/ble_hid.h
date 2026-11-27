#pragma once

#include <stdint.h>

// True while a BLE host has an HID connection open.
bool bleHidConnected();

// Sends a complete relative mouse report over BLE. `buttons` is the HID button
// bitmask; dx/dy are clamped by the caller to -127..127 (HID relative mouse
// reports only carry signed bytes). Returns false when no host is connected.
bool bleHidSendMouse(uint8_t buttons, int8_t dx, int8_t dy,
                     int8_t wheel = 0, int8_t pan = 0);

// Sends the BLE gamepad collection used by Xbox gamepad mode. Axes are 16-bit
// signed (-32767..32767), buttons are a 32-bit HID button mask.
bool bleHidSendGamepad(uint32_t buttons, int16_t x, int16_t y, int16_t z = 0,
                       int16_t rz = 0, int16_t rx = 0, int16_t ry = 0,
                       uint8_t hat = 0);
