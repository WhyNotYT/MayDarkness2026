#include <Arduino.h>
#include <string.h>

#include "ble_hid.h"
#include "config.h"

#if !USB_TEST_NO_BLE

#include <HID_Bluetooth.h>
#include <PicoBluetoothBLEHID.h>
#include <class/hid/hid.h>
#include <sdkoverride/tusb_gamepad16_report.h>

// Installs the gamepad collection in the shared BLE HID report map.
void __BLEInstallJoystick()
{
}

bool bleHidConnected()
{
    return PicoBluetoothBLEHID.connected();
}

bool bleHidSendMouse(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel,
                     int8_t pan)
{
    // Same report layout as TinyUSB's standard relative mouse descriptor:
    // [report ID][buttons][x][y][wheel][pan].
    uint8_t report[1 + sizeof(hid_mouse_report_t)];
    hid_mouse_report_t data;
    // MouseBLE uses TinyUSB's standard 5-button descriptor; mask off any extra
    // buttons the original mouse may report so the padding bits stay zero.
    data.buttons = buttons & 0x1F;
    data.x = dx;
    data.y = dy;
    data.wheel = wheel;
    data.pan = pan;

    report[0] = __BLEGetMouseReportID();
    memcpy(&report[1], &data, sizeof(data));

    return PicoBluetoothBLEHID.send(report, sizeof(report));
}

bool bleHidSendGamepad(uint32_t buttons, int16_t x, int16_t y, int16_t z,
                       int16_t rz, int16_t rx, int16_t ry, uint8_t hat)
{
    uint8_t report[1 + sizeof(hid_gamepad16_report_t)];
    hid_gamepad16_report_t data;
    memset(&data, 0, sizeof(data));
    data.x = x;
    data.y = y;
    data.z = z;
    data.rz = rz;
    data.rx = rx;
    data.ry = ry;
    data.hat = hat;
    data.buttons = buttons;

    report[0] = __BLEGetJoystickReportID();
    memcpy(&report[1], &data, sizeof(data));

    return PicoBluetoothBLEHID.send(report, sizeof(report));
}

#else

// USB-only test builds: no BLE stack is linked or started.
bool bleHidConnected()
{
    return false;
}

bool bleHidSendMouse(uint8_t, int8_t, int8_t, int8_t, int8_t)
{
    return false;
}

bool bleHidSendGamepad(uint32_t, int16_t, int16_t, int16_t, int16_t, int16_t,
                       int16_t, uint8_t)
{
    return false;
}

#endif

