// MayDarkness 2026 - Pico W wireless mouse firmware
//
// Behaviour
//   * Advertises a Bluetooth LE mouse.
//   * Runs a USB host port on GPIO16/17 that sniffs the original mouse PCB and
//     forwards its movement, wheel, pan and every button over BLE.
//   * Shaking the mouse enters presentation pointer mode:
//       LEFT click  -> set the pointing center
//       RIGHT click -> back to normal mouse mode
//     In that mode the IMU orientation drives the pointer like a laser pointer;
//     physical mouse movement is ignored while scrolling still works.
//   * The MPU-9250/6500/9255 on I2C0 provides both the shake gesture and the
//     pointing orientation.

#include <Arduino.h>
#if !USB_TEST_NO_BLE
#include <MouseBLE.h>
#endif

#include "config.h"
#include "ble_hid.h"
#include "imu.h"
#include "mouse_controller.h"
#include "usb_host.h"
#include "usb_pin_probe.h"
#include "usb_pin_scan.h"

// Core 1 is dedicated to Pico-PIO-USB so its bit-banging does not jitter the
// CYW43/BLE timing on core 0. These hooks are called by the arduino-pico core.
void setup1()
{
    usbHostBegin();
}

void loop1()
{
    usbHostTask();
}

#if !USB_TEST_NO_BLE
static void startBleHid()
{
    MouseBLE.begin(BLE_DEVICE_NAME, BLE_DEVICE_NAME);
    Serial.printf("BLE HID advertising as \"%s\"\n", BLE_DEVICE_NAME);
}
#endif

void setup()
{
    Serial.begin(115200);

    // Do not block forever when no USB serial host is attached.
    const uint32_t serialWaitStart = millis();
    while (!Serial && (uint32_t)(millis() - serialWaitStart) < 1500)
    {
        delay(10);
    }

    Serial.println();
    Serial.println("MayDarkness 2026 wireless mouse");
    Serial.printf("USB host: D+ = GPIO%d, D- = GPIO%d, mouse VBUS always on\n",
                  PIN_USB_HOST_DP, PIN_USB_HOST_DM);

#if USB_PIN_SCAN_PAIRS || USB_PIN_PROBE || USB_TEST_NO_BLE
    Serial.println("USB test mode (BLE and IMU disabled)");
#endif

#if USB_PIN_SCAN_PAIRS
    usbPinScanBegin();
#elif USB_PIN_PROBE
    usbPinProbeRun();
#elif USB_TEST_NO_BLE
    // Deliberately skip BLE and the IMU.
#else
    startBleHid();
    imuBegin();
    mouseControllerBegin();
#endif

    usbHostRequestStart();
}

void loop()
{
#if USB_PIN_SCAN_PAIRS
    usbPinScanUpdate();
#endif

#if USB_HANDSHAKE_TEST
    static uint32_t lastResets = 0xFFFFFFFFu;
    static bool lastMounted = false;
    static uint8_t lastDevices = 0xFF;

    UsbHostDiagnostics d;
    usbHostGetDiagnostics(&d);

    if (d.mouseMounted != lastMounted || d.busResets != lastResets ||
        d.deviceCount != lastDevices || lastResets == 0xFFFFFFFFu)
    {
        lastMounted = d.mouseMounted;
        lastResets = d.busResets;
        lastDevices = d.deviceCount;

        if (d.deviceCount > 0 || d.mouseMounted)
        {
            Serial.printf("[test] DEVICE ENUMERATED! D+=%d D-=%d devs=%u "
                          "mouse=%s\n",
                          d.dpHigh ? 1 : 0, d.dmHigh ? 1 : 0,
                          (unsigned)d.deviceCount,
                          d.mouseMounted ? "YES" : "no");
            if (d.mouseMounted)
            {
                Serial.printf("[test] mouse %04X:%04X id=%u X%u Y%u\n",
                              (unsigned)d.mouse.vid, (unsigned)d.mouse.pid,
                              (unsigned)d.mouse.reportId,
                              (unsigned)d.mouse.xBits, (unsigned)d.mouse.yBits);
            }
        }
        else
        {
            Serial.printf("[test] handshake %lu: D+=%d D-=%d line=%s devs=%u "
                          "- move the D- probe to the next pin\n",
                          (unsigned long)(d.busResets + 1),
                          d.dpHigh ? 1 : 0, d.dmHigh ? 1 : 0,
                          (d.dpHigh && d.dmHigh) ? "SE1"
                          : (d.dpHigh ? "FS-IDLE"
                                      : (d.dmHigh ? "LS-IDLE" : "SE0")),
                          (unsigned)d.deviceCount);
        }
    }
#endif

    mouseControllerUpdate();

#if !USB_TEST_NO_BLE
    // Report BLE link state changes so a missing pair/connection is obvious.
    static bool lastBleConnected = false;
    const bool bleConnected = bleHidConnected();
    if (bleConnected != lastBleConnected)
    {
        lastBleConnected = bleConnected;
        Serial.printf("BLE host %s\n",
                      bleConnected ? "connected" : "disconnected");
    }
#endif

    // USB bring-up diagnostics: prints once a second while debugging.
    static uint32_t s_lastDiagMs = 0;
    const uint32_t now = millis();
    if ((uint32_t)(now - s_lastDiagMs) >= 1000)
    {
        s_lastDiagMs = now;
        usbHostPrintDiagnostics();
    }
}
