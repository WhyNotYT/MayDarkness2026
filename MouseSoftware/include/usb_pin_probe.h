#pragma once

// Probes the configured candidate USB-C pins, prints their pull-up/pull-down
// signatures, and configures the USB host with the detected D+/D- pair.
void usbPinProbeRun();
