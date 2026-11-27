#include <Arduino.h>
#include <hardware/structs/watchdog.h>
#include <hardware/watchdog.h>
#include <stdlib.h>

#include "config.h"
#include "usb_host.h"
#include "usb_pin_scan.h"

#if USB_PIN_SCAN_PAIRS

namespace
{

constexpr uint8_t kPins[] = USB_PIN_PROBE_PINS;
constexpr uint8_t kPinCount = sizeof(kPins) / sizeof(kPins[0]);
constexpr uint8_t kMaxPairs = 8;

constexpr uint32_t kMagic = 0x5A5A0000UL;
constexpr uint32_t kDoneMagic = 0x5A5AD00DUL;
constexpr uint8_t kIndexScratch = 6;
constexpr uint8_t kPairScratch = 7;

struct PinPair {
    uint8_t dp;
    uint8_t dm;
};

PinPair s_pairs[kMaxPairs];
uint8_t s_pairCount = 0;
uint8_t s_attemptIndex = 0;
uint32_t s_attemptStartMs = 0;
bool s_finished = false;

void buildPairs()
{
    s_pairCount = 0;
    for (uint8_t i = 0; i < kPinCount && s_pairCount < kMaxPairs; i++)
    {
        for (uint8_t j = i + 1; j < kPinCount && s_pairCount < kMaxPairs; j++)
        {
            const int a = kPins[i];
            const int b = kPins[j];
            if (abs(a - b) != 1)
            {
                continue;
            }
            s_pairs[s_pairCount++] = {(uint8_t)a, (uint8_t)b};
            if (s_pairCount < kMaxPairs)
            {
                s_pairs[s_pairCount++] = {(uint8_t)b, (uint8_t)a};
            }
        }
    }
}

void saveIndex(uint8_t index)
{
    watchdog_hw->scratch[kIndexScratch] = kMagic | index;
}

void saveSuccess(uint8_t dp, uint8_t dm)
{
    watchdog_hw->scratch[kPairScratch] = (uint32_t)dp | ((uint32_t)dm << 8);
    watchdog_hw->scratch[kIndexScratch] = kDoneMagic;
}

void rebootToNextAttempt()
{
    Serial.println("[scan] rebooting for the next candidate...");
    Serial.flush();
    delay(100);
    watchdog_reboot(0, 0, 0);
    while (true)
    {
        tight_loop_contents();
    }
}

} // namespace

void usbPinScanBegin()
{
    buildPairs();

    Serial.println();
    Serial.println("[scan] USB D+/D- pair scanner");
    Serial.println("[scan] WARNING: never include VBUS (5 V) in the candidate "
                   "pins; verify power/GND with a multimeter first.");
    Serial.println("[scan] The mouse must be powered (5 V on its USB VBUS). "
                   "For a real USB-C link, CC1/CC2 need host Rp pull-ups.");
    Serial.println("[scan] Power-cycle the Pico before re-running a scan, so the "
                   "saved attempt index is cleared.");
    Serial.print("[scan] candidate pins:");
    for (uint8_t i = 0; i < kPinCount; i++)
    {
        Serial.printf(" GP%u", kPins[i]);
    }
    Serial.println();

    if (s_pairCount == 0)
    {
        Serial.println("[scan] none of the candidate pins are consecutive; "
                       "Pico-PIO-USB needs the two data pins next to each other.");
        Serial.println("[scan] Rewire D+/D- onto adjacent GPIOs and try again.");
        s_finished = true;
        return;
    }

    Serial.printf("[scan] %u adjacent pair/orientation combinations\n",
                  (unsigned)s_pairCount);

    const uint32_t saved = watchdog_hw->scratch[kIndexScratch];
    if (saved == kDoneMagic)
    {
        const uint32_t pair = watchdog_hw->scratch[kPairScratch];
        const uint8_t dp = (uint8_t)(pair & 0xFF);
        const uint8_t dm = (uint8_t)((pair >> 8) & 0xFF);
        if (usbHostSetPins(dp, dm))
        {
            Serial.printf("[scan] previous success: D+ = GP%u, D- = GP%u\n",
                          (unsigned)dp, (unsigned)dm);
        }
        s_finished = true;
        return;
    }

    s_attemptIndex = 0;
    if ((saved & 0xFFFF0000UL) == kMagic)
    {
        s_attemptIndex = (uint8_t)(saved & 0xFF);
    }

    if (s_attemptIndex >= s_pairCount)
    {
        Serial.println("[scan] all candidate pairs were tried without a device. "
                       "Check mouse 5V VBUS/GND/data cable and (for a real "
                       "USB-C link) CC1/CC2 host pull-ups.");
        s_finished = true;
        return;
    }

    const PinPair &pair = s_pairs[s_attemptIndex];
    if (!usbHostSetPins(pair.dp, pair.dm))
    {
        Serial.println("[scan] internal error: non-consecutive pair");
        s_finished = true;
        return;
    }

    saveIndex(s_attemptIndex);
    s_attemptStartMs = millis();
    Serial.printf("[scan] attempt %u/%u: D+ = GP%u, D- = GP%u\n",
                  (unsigned)(s_attemptIndex + 1), (unsigned)s_pairCount,
                  (unsigned)pair.dp, (unsigned)pair.dm);
    Serial.println("[scan] waiting for USB enumeration...");
}

void usbPinScanUpdate()
{
    if (s_finished || s_pairCount == 0)
    {
        return;
    }

    if ((uint32_t)(millis() - s_attemptStartMs) < USB_PIN_SCAN_WAIT_MS)
    {
        return;
    }

    UsbHostDiagnostics diag;
    usbHostGetDiagnostics(&diag);

    if (diag.deviceCount > 0 || diag.mouseMounted)
    {
        const PinPair &pair = s_pairs[s_attemptIndex];
        saveSuccess(pair.dp, pair.dm);
        s_finished = true;

        Serial.printf("[scan] SUCCESS: D+ = GP%u, D- = GP%u enumerated the "
                      "device!\n",
                      (unsigned)pair.dp, (unsigned)pair.dm);
        Serial.printf("[scan] For the normal build set PIN_USB_HOST_DP=%u in "
                      "platformio.ini and PIN_USB_HOST_DM_REVERSED=%u in "
                      "include/config.h.\n",
                      (unsigned)pair.dp,
                      (pair.dm == pair.dp + 1) ? 0u : 1u);
        Serial.println("[scan] Then build the pico_w environment and reflash.");
        return;
    }

    s_attemptIndex++;
    if (s_attemptIndex >= s_pairCount)
    {
        s_finished = true;
        Serial.println("[scan] no candidate pair enumerated the device.");
        Serial.println("[scan] Check mouse 5V VBUS/GND/data cable and (for a "
                       "real USB-C link) CC1/CC2 host pull-ups.");
        return;
    }

    saveIndex(s_attemptIndex);
    rebootToNextAttempt();
}

#else

void usbPinScanBegin()
{
}

void usbPinScanUpdate()
{
}

#endif
