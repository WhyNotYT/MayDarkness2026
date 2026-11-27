#include <Arduino.h>
#include <stdlib.h>

#include "config.h"
#include "usb_host.h"
#include "usb_pin_probe.h"

#if USB_PIN_PROBE

namespace
{

constexpr uint8_t kPins[] = USB_PIN_PROBE_PINS;
constexpr uint8_t kPinCount = sizeof(kPins) / sizeof(kPins[0]);

struct PinReading {
    uint8_t pin;
    bool pulldownHigh;
    bool pullupHigh;
};

const char *signatureName(bool pulldownHigh, bool pullupHigh)
{
    if (pulldownHigh && pullupHigh)
    {
        return "strong high (D+ 1.5k pull-up, or tied to 3V3)";
    }
    if (!pulldownHigh && pullupHigh)
    {
        return "high-Z (likely D-, or unconnected)";
    }
    if (!pulldownHigh && !pullupHigh)
    {
        return "pulled low (likely CC/GND, or a low-speed pull-down)";
    }
    return "odd: pulled high weakly / driven low";
}

} // namespace

void usbPinProbeRun()
{
    Serial.println();
    Serial.println("[probe] USB-C D+/D- pin probe");
    Serial.println("[probe] WARNING: never put VBUS (5 V) on a Pico GPIO. "
                   "Verify the connector's power pins with a multimeter first.");
    Serial.println("[probe] The mouse must be powered (5 V on its USB VBUS) "
                   "for D+ to show its 1.5k pull-up.");
    Serial.print("[probe] probing:");
    for (uint8_t i = 0; i < kPinCount; i++)
    {
        Serial.printf(" GP%u", kPins[i]);
    }
    Serial.println();
    Serial.println("[probe] If this is a real USB-C device link, CC1/CC2 need "
                   "host Rp pull-ups (e.g. 56k to 5 V) or the device may never "
                   "power up/present data.");

    PinReading readings[kPinCount];
    for (uint8_t i = 0; i < kPinCount; i++)
    {
        const uint8_t pin = kPins[i];

        pinMode(pin, INPUT_PULLDOWN);
        delay(USB_PIN_PROBE_SETTLE_MS);
        readings[i].pin = pin;
        readings[i].pulldownHigh = digitalRead(pin) != 0;

        pinMode(pin, INPUT_PULLUP);
        delay(USB_PIN_PROBE_SETTLE_MS);
        readings[i].pullupHigh = digitalRead(pin) != 0;

        pinMode(pin, INPUT);

        Serial.printf("[probe] GP%u: pulldown=%u pullup=%u -> %s\n",
                      (unsigned)pin,
                      readings[i].pulldownHigh ? 1 : 0,
                      readings[i].pullupHigh ? 1 : 0,
                      signatureName(readings[i].pulldownHigh,
                                    readings[i].pullupHigh));
    }

    // A full-speed USB device holds D+ high through a 1.5k pull-up, which beats
    // the Pico's weak internal pull-down.
    int dplus = -1;
    uint8_t dplusCount = 0;
    for (uint8_t i = 0; i < kPinCount; i++)
    {
        if (readings[i].pulldownHigh && readings[i].pullupHigh)
        {
            dplusCount++;
            if (dplus < 0)
            {
                dplus = readings[i].pin;
            }
        }
    }

    if (dplus < 0)
    {
        Serial.println("[probe] No D+ pull-up found. Check that the mouse is "
                       "powered, that its data cable has D+ connected, and (for "
                       "a real USB-C link) that CC is terminated.");
        return;
    }
    if (dplusCount > 1)
    {
        Serial.println("[probe] WARNING: more than one pin looks strongly high; "
                       "you may have included a 3V3/power pin.");
    }

    // D- is the high-Z line: internal pull-down wins, internal pull-up wins.
    int dminus = -1;
    uint8_t dminusCandidates = 0;
    for (uint8_t i = 0; i < kPinCount; i++)
    {
        if (readings[i].pin == dplus)
        {
            continue;
        }
        if (!readings[i].pulldownHigh && readings[i].pullupHigh)
        {
            dminusCandidates++;
            if (dminus < 0)
            {
                dminus = readings[i].pin;
            }
        }
    }

    if (dminus < 0)
    {
        // Fallback for devices/cables that pull D- down: if exactly one other
        // pin is low in both tests, it is probably D- (the other being CC).
        uint8_t lowCount = 0;
        int lowPin = -1;
        for (uint8_t i = 0; i < kPinCount; i++)
        {
            if (readings[i].pin == dplus)
            {
                continue;
            }
            if (!readings[i].pulldownHigh && !readings[i].pullupHigh)
            {
                lowCount++;
                lowPin = readings[i].pin;
            }
        }
        if (lowCount == 1)
        {
            dminus = lowPin;
            Serial.println("[probe] D- did not float high; assuming the only "
                           "other low pin is D-. If enumeration fails, swap it "
                           "with the remaining candidate.");
        }
    }

    if (dminus < 0 || dminusCandidates > 1)
    {
        Serial.println("[probe] D- is ambiguous (multiple high-Z pins). Use the "
                       "connector pinout or a multimeter to find the other data "
                       "line, or try each candidate as D-.");
        return;
    }

    Serial.printf("[probe] likely D+ = GP%d, D- = GP%d\n", dplus, dminus);

    const int delta = dplus - dminus;
    if (delta != 1 && delta != -1)
    {
        Serial.println("[probe] D+ and D- are NOT on consecutive GPIOs.");
        Serial.println("[probe] Pico-PIO-USB requires the two data pins next to "
                       "each other (D- = D+ + 1 or D- = D+ - 1).");
        Serial.printf("[probe] Rewire so D- is on GP%d (D- = D+ + 1), or move "
                      "D+ to GP%d and keep D- on GP%d.\n",
                      dplus + 1, dminus + 1, dminus);
        return;
    }

    if (!usbHostSetPins((uint8_t)dplus, (uint8_t)dminus))
    {
        Serial.println("[probe] failed to configure the detected pins");
        return;
    }

    Serial.printf("[probe] using D+ = GP%d, D- = GP%d (%s). Watch the [usb] "
                  "diagnostics for enumeration.\n",
                  dplus, dminus, delta == 1 ? "DM = DP + 1" : "DM = DP - 1");
    if (delta == -1)
    {
        Serial.println("[probe] For the normal build set PIN_USB_HOST_DP to the "
                       "D+ GPIO and PIN_USB_HOST_DM_REVERSED=1.");
    }
    else
    {
        Serial.println("[probe] For the normal build set PIN_USB_HOST_DP to the "
                       "D+ GPIO and PIN_USB_HOST_DM_REVERSED=0.");
    }
}

#else

void usbPinProbeRun()
{
}

#endif
