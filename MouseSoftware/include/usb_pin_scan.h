#pragma once

// Brute-force D+/D- pair scanner. Tries every consecutive pair/orientation from
// USB_PIN_PROBE_PINS, rebooting between attempts and remembering progress in
// the watchdog scratch registers.
void usbPinScanBegin();

// Call from loop(); checks whether the current attempt enumerated a device and
// either stops or reboots into the next candidate.
void usbPinScanUpdate();
