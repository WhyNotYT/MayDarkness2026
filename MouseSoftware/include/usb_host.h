#pragma once

#include <stdint.h>

// A single mouse report received from the USB host. Motion is accumulated
// (within one button state) and may exceed a single HID report's range; the
// controller splits it into several BLE reports when forwarding.
struct MouseReport {
    int16_t dx;
    int16_t dy;
    int8_t wheel;
    int8_t pan;
    uint8_t buttons;
};

// Debug/diagnostic information about the mounted USB mouse.
struct UsbMouseInfo {
    bool connected;
    uint16_t vid;
    uint16_t pid;
    uint8_t reportId;
    bool hasX;
    bool hasY;
    bool hasWheel;
    bool hasPan;
    bool hasButtons;
    uint8_t buttonCount;
    uint8_t xBits;
    uint8_t yBits;
    uint16_t dropped;
};

#define USB_HOST_MAX_HID_IFACES 8

struct UsbHidInterfaceInfo {
    uint8_t devAddr;
    uint8_t instance;
    uint8_t interfaceNumber;
    uint8_t protocol;
};

// Snapshot of the USB host state, collected on core 1 and printed on core 0.
struct UsbHostDiagnostics {
    uint32_t clockHz;
    uint32_t taskLoops;
    uint32_t initAttempts;
    uint32_t busResets;
    bool hostActive;
    bool lastInitOk;
    bool busResetActive;
    bool dpHigh;
    bool dmHigh;
    bool mouseMounted;
    bool vbusPinUsed;
    bool vbusEnabled;

    uint8_t deviceCount;
    uint8_t hidInterfaceCount;
    UsbHidInterfaceInfo hidInterfaces[USB_HOST_MAX_HID_IFACES];

    uint16_t hidMountCallbacks;
    uint16_t hidUmountCallbacks;
    uint16_t deviceMountCallbacks;
    uint16_t deviceUmountCallbacks;
    uint32_t reportsReceived;
    uint32_t reportsParsed;
    uint32_t parseErrors;
    uint32_t queueDropped;
    uint32_t lastReportAgeMs;
    uint32_t frameNumber;

    UsbMouseInfo mouse;
};

// Called from setup1() - prepares the USB host (mutex, VBUS pin, diagnostics).
// The actual TinyUSB/PIO initialization is deferred until usbHostRequestStart()
// so it happens after the BLE stack is up and the serial console is ready.
void usbHostBegin();

// Call from setup() after BLE is initialized to start the USB host.
void usbHostRequestStart();

// Override the USB data pins at runtime (used by the pin probe). Returns false
// if the two pins are not consecutive (Pico-PIO-USB requires D- = D+ +/- 1).
bool usbHostSetPins(uint8_t dpPin, uint8_t dmPin);

// Called from loop1() - services the TinyUSB host stack, retries initialization
// while no mouse is present and refreshes the diagnostic snapshot.
void usbHostTask();

// Called from loop() on core 0. Pops the oldest pending mouse report. Returns
// false when the queue is empty.
bool usbHostTakeMouseReport(MouseReport *out);

// True while a USB HID mouse is mounted.
bool usbHostMouseConnected();

// Copies information about the mounted mouse (VID/PID, parsed report layout).
bool usbHostGetMouseInfo(UsbMouseInfo *out);

// Copies the latest diagnostic snapshot (thread-safe).
void usbHostGetDiagnostics(UsbHostDiagnostics *out);

// Prints a diagnostic line to Serial. Call from core 0 (loop()).
void usbHostPrintDiagnostics();
