#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include <class/hid/hid.h>
#include <hardware/clocks.h>
#include <hardware/gpio.h>
#include <pico/sync.h>
#include <pio_usb.h>
#include <string.h>

#include "config.h"
#include "hid_mouse.h"
#include "usb_host.h"

// TinyUSB host controller instance. On the RP2040 the native USB controller is
// device-only, so rhport 1 is the PIO-based host port.
static Adafruit_USBH_Host USBHost;

// Core 1 (USB callbacks) -> core 0 hand-off. Reports are kept in a short ring
// buffer so button press/release edges are never lost. Consecutive reports with
// the same button state are merged to absorb 1000 Hz mouse traffic.
static constexpr uint8_t kQueueSize = 32;

static mutex_t s_lock;
static MouseReport s_queue[kQueueSize];
static uint8_t s_head = 0;
static uint8_t s_tail = 0;
static uint16_t s_dropped = 0;

static volatile bool s_mouseMounted = false;
static volatile uint8_t s_mouseDevAddr = 0xFF;
static volatile uint8_t s_mouseInstance = 0xFF;

static HidMouseLayout s_layout;
static UsbMouseInfo s_info;
static UsbHostDiagnostics s_diag;

// Host state / diagnostics (written on core 1 only).
static uint32_t s_clockHz = 0;
static uint32_t s_taskLoops = 0;
static uint32_t s_initAttempts = 0;
static volatile uint8_t s_usbDpPin = PIN_USB_HOST_DP;
static volatile uint8_t s_usbDmPin = PIN_USB_HOST_DM;
#if PIN_USB_HOST_DM_REVERSED
static volatile PIO_USB_PINOUT s_usbPinout = PIO_USB_PINOUT_DMDP;
#else
static volatile PIO_USB_PINOUT s_usbPinout = PIO_USB_PINOUT_DPDM;
#endif
static uint32_t s_lastInitAttemptMs = 0;
static bool s_lastInitOk = false;
static volatile bool s_startRequested = false;
static uint32_t s_busResets = 0;
static bool s_busResetActive = false;
static uint32_t s_busResetStartedMs = 0;
static uint32_t s_lastBusResetMs = 0;
static uint32_t s_lastDiagUpdateMs = 0;
static uint32_t s_lastRearmMs = 0;

static uint16_t s_hidMountCallbacks = 0;
static uint16_t s_hidUmountCallbacks = 0;
static uint16_t s_deviceMountCallbacks = 0;
static uint16_t s_deviceUmountCallbacks = 0;
static uint32_t s_reportsReceived = 0;
static uint32_t s_reportsParsed = 0;
static uint32_t s_reportsSinceMount = 0;
static uint32_t s_parseErrors = 0;
static uint32_t s_lastReportMs = 0;

static int16_t clamp16(int32_t value)
{
    if (value > INT16_MAX)
    {
        return INT16_MAX;
    }
    if (value < INT16_MIN)
    {
        return INT16_MIN;
    }
    return (int16_t)value;
}

static int8_t clamp8(int32_t value)
{
    if (value > INT8_MAX)
    {
        return INT8_MAX;
    }
    if (value < INT8_MIN)
    {
        return INT8_MIN;
    }
    return (int8_t)value;
}

static void enqueueReport(const MouseReport &report)
{
    mutex_enter_blocking(&s_lock);

    // Merge with the newest queued report while the button state is unchanged.
    // This keeps the queue from overflowing on high-rate mice without losing
    // click edges (a button change always starts a new entry).
    if (s_head != s_tail)
    {
        const uint8_t last = (uint8_t)((s_head + kQueueSize - 1) % kQueueSize);
        MouseReport &pending = s_queue[last];
        const int32_t dx = (int32_t)pending.dx + report.dx;
        const int32_t dy = (int32_t)pending.dy + report.dy;

        if (pending.buttons == report.buttons && dx >= INT16_MIN &&
            dx <= INT16_MAX && dy >= INT16_MIN && dy <= INT16_MAX)
        {
            pending.dx = (int16_t)dx;
            pending.dy = (int16_t)dy;
            pending.wheel = clamp8((int32_t)pending.wheel + report.wheel);
            pending.pan = clamp8((int32_t)pending.pan + report.pan);
            mutex_exit(&s_lock);
            return;
        }
    }

    const uint8_t next = (uint8_t)((s_head + 1) % kQueueSize);
    if (next == s_tail)
    {
        // Full: drop the oldest entry (keeps the most recent button edges).
        s_tail = (uint8_t)((s_tail + 1) % kQueueSize);
        s_dropped++;
    }

    s_queue[s_head] = report;
    s_head = next;
    mutex_exit(&s_lock);
}

// Minimal descriptor sniff used as a fallback when the full parser cannot find
// X/Y (for example a truncated descriptor).
static bool descriptorLooksLikeMouse(const uint8_t *desc, uint16_t len)
{
    if (!desc || len < 2)
    {
        return false;
    }

    bool genericDesktop = false;
    for (uint16_t i = 0; i + 1 < len; i++)
    {
        if (desc[i] == 0x05 && desc[i + 1] == 0x01)
        {
            genericDesktop = true;
        }
        if (genericDesktop && desc[i] == 0x09 && desc[i + 1] == 0x02)
        {
            return true;
        }
    }
    return false;
}

static pio_usb_configuration_t makePioConfig()
{
    pio_usb_configuration_t config = PIO_USB_DEFAULT_CONFIG;
    config.pin_dp = s_usbDpPin;
    config.pinout = s_usbPinout;

    // Pico W friendly PIO/DMA resource map (overridable from config.h).
    config.sm_tx = USB_HOST_PIO_TX_SM;
    config.sm_rx = USB_HOST_PIO_RX_SM;
    config.sm_eop = USB_HOST_PIO_EOP_SM;
    config.pio_rx_num = USB_HOST_PIO_RX_NUM;
    config.pio_tx_num = USB_HOST_PIO_TX_NUM;
    config.tx_ch = USB_HOST_DMA_CH;

    return config;
}

static void startHost(uint32_t now)
{
    s_lastInitAttemptMs = now;
    s_initAttempts++;

    pio_usb_configuration_t config = makePioConfig();
    const bool configured = USBHost.configure_pio_usb(1, &config);
    const bool started = USBHost.begin(1);

    s_lastInitOk = configured && started;
}

static bool anyDeviceMounted()
{
    for (uint8_t addr = 1; addr <= CFG_TUH_DEVICE_MAX; addr++)
    {
        if (tuh_mounted(addr))
        {
            return true;
        }
    }
    return false;
}

static void updateDiagnostics(uint32_t now)
{
    UsbHostDiagnostics d;
    memset(&d, 0, sizeof(d));

    d.clockHz = s_clockHz;
    d.taskLoops = s_taskLoops;
    d.initAttempts = s_initAttempts;
    d.busResets = s_busResets;
    const bool hostActive = tuh_rhport_is_active(1);
    d.hostActive = hostActive;
    d.lastInitOk = s_lastInitOk;
    d.busResetActive = s_busResetActive;

    bool dp = gpio_get(s_usbDpPin) != 0;
    bool dm = gpio_get(s_usbDmPin) != 0;
    if (hostActive)
    {
        // Pico-PIO-USB's RX setup sets GPIO input override = invert on both
        // USB pins. SIO/gpio_get sees that override, so undo it here.
        dp = !dp;
        dm = !dm;
    }
    d.dpHigh = dp;
    d.dmHigh = dm;
    d.mouseMounted = s_mouseMounted;

#if PIN_USB_VBUS_EN >= 0
    d.vbusPinUsed = true;
    d.vbusEnabled = digitalRead(PIN_USB_VBUS_EN) != 0;
#else
    d.vbusPinUsed = false;
    d.vbusEnabled = false;
#endif

    d.hidMountCallbacks = s_hidMountCallbacks;
    d.hidUmountCallbacks = s_hidUmountCallbacks;
    d.deviceMountCallbacks = s_deviceMountCallbacks;
    d.deviceUmountCallbacks = s_deviceUmountCallbacks;
    d.reportsReceived = s_reportsReceived;
    d.reportsParsed = s_reportsParsed;
    d.parseErrors = s_parseErrors;
    d.queueDropped = s_dropped;
    d.lastReportAgeMs = s_reportsReceived ? (now - s_lastReportMs) : 0;
    d.frameNumber = pio_usb_host_get_frame_number();

    d.mouse = s_info;

    if (tuh_rhport_is_active(1))
    {
        d.hidInterfaceCount = tuh_hid_itf_get_total_count();
        uint8_t listed = 0;
        for (uint8_t addr = 1;
             addr <= CFG_TUH_DEVICE_MAX && listed < USB_HOST_MAX_HID_IFACES;
             addr++)
        {
            if (tuh_mounted(addr))
            {
                d.deviceCount++;
            }

            const uint8_t count = tuh_hid_itf_get_count(addr);
            for (uint8_t idx = 0;
                 idx < count && listed < USB_HOST_MAX_HID_IFACES; idx++)
            {
                tuh_itf_info_t info;
                if (tuh_hid_itf_get_info(addr, idx, &info))
                {
                    UsbHidInterfaceInfo &itf = d.hidInterfaces[listed++];
                    itf.devAddr = addr;
                    itf.instance = idx;
                    itf.interfaceNumber = info.desc.bInterfaceNumber;
                    itf.protocol = info.desc.bInterfaceProtocol;
                }
            }
        }
    }

    mutex_enter_blocking(&s_lock);
    s_diag = d;
    mutex_exit(&s_lock);
}

extern "C" {

void tuh_mount_cb(uint8_t dev_addr)
{
    (void)dev_addr;
    s_deviceMountCallbacks++;
}

void tuh_umount_cb(uint8_t dev_addr)
{
    (void)dev_addr;
    s_deviceUmountCallbacks++;
}

void tuh_hid_mount_cb(uint8_t dev_addr, uint8_t instance,
                      uint8_t const *desc_report, uint16_t desc_len)
{
    s_hidMountCallbacks++;

    const uint8_t protocol = tuh_hid_interface_protocol(dev_addr, instance);

    HidMouseLayout layout;
    memset(&layout, 0, sizeof(layout));
    const bool parsed =
        desc_report && hidParseMouseLayout(desc_report, desc_len, &layout);

    const bool isMouse =
        (protocol == HID_ITF_PROTOCOL_MOUSE) ||
        (parsed && layout.isMouseCollection) ||
        ((protocol == HID_ITF_PROTOCOL_NONE) &&
         descriptorLooksLikeMouse(desc_report, desc_len));

    if (!isMouse)
    {
        return;
    }

    // Only forward one pointer interface. Composite mice often expose several
    // HID interfaces (mouse, consumer control, vendor); the first mouse-like
    // one is the actual pointer.
    if (s_mouseMounted)
    {
        return;
    }

    uint16_t vid = 0;
    uint16_t pid = 0;
    tuh_vid_pid_get(dev_addr, &vid, &pid);

    s_mouseDevAddr = dev_addr;
    s_mouseInstance = instance;

    // Keep boot-capable mice in boot protocol. Their report descriptor often
    // advertises high-resolution/report-protocol fields that do not match the
    // reports actually sent, while the boot report is a reliable
    // buttons/X/Y/wheel layout.

    mutex_enter_blocking(&s_lock);
    s_layout = parsed ? layout : HidMouseLayout{};
    s_head = 0;
    s_tail = 0;
    s_dropped = 0;

    memset(&s_info, 0, sizeof(s_info));
    s_info.connected = true;
    s_info.vid = vid;
    s_info.pid = pid;
    s_info.reportId = s_layout.reportId;
    s_info.hasX = s_layout.hasX;
    s_info.hasY = s_layout.hasY;
    s_info.hasWheel = s_layout.hasWheel;
    s_info.hasPan = s_layout.hasPan;
    s_info.hasButtons = s_layout.hasButtons;
    s_info.buttonCount = s_layout.buttonCount;
    s_info.xBits = s_layout.xBits;
    s_info.yBits = s_layout.yBits;
    s_reportsSinceMount = 0;
    s_mouseMounted = true;
    mutex_exit(&s_lock);

    tuh_hid_receive_report(dev_addr, instance);
}

void tuh_hid_umount_cb(uint8_t dev_addr, uint8_t instance)
{
    s_hidUmountCallbacks++;

    if (dev_addr != s_mouseDevAddr || instance != s_mouseInstance)
    {
        return;
    }

    s_mouseMounted = false;
    s_mouseDevAddr = 0xFF;
    s_mouseInstance = 0xFF;

    mutex_enter_blocking(&s_lock);
    s_head = 0;
    s_tail = 0;
    s_info.connected = false;
    mutex_exit(&s_lock);
}

void tuh_hid_report_received_cb(uint8_t dev_addr, uint8_t instance,
                                uint8_t const *report, uint16_t len)
{
    if (dev_addr == s_mouseDevAddr && instance == s_mouseInstance)
    {
        s_reportsReceived++;
        s_reportsSinceMount++;
        s_lastReportMs = millis();

        MouseReport parsed;
        // Mount and report callbacks both run from USBHost.task() on core 1,
        // so s_layout needs no locking here.
        const bool bootProtocol =
            tuh_hid_get_protocol(dev_addr, instance) == HID_PROTOCOL_BOOT;
        if (hidParseMouseReport(s_layout, report, len, &parsed, bootProtocol))
        {
            s_reportsParsed++;
            enqueueReport(parsed);
        }
        else
        {
            s_parseErrors++;
        }

        // Keep the mouse interrupt endpoint armed.
        tuh_hid_receive_report(dev_addr, instance);
    }
}

} // extern "C"

void usbHostBegin()
{
    mutex_init(&s_lock);

    s_clockHz = clock_get_hz(clk_sys);

#if PIN_USB_VBUS_EN >= 0
    pinMode(PIN_USB_VBUS_EN, OUTPUT);
    digitalWrite(PIN_USB_VBUS_EN, PIN_USB_VBUS_EN_ACTIVE_HIGH ? HIGH : LOW);
#endif

    updateDiagnostics(millis());
}

void usbHostRequestStart()
{
    s_startRequested = true;
}

bool usbHostSetPins(uint8_t dpPin, uint8_t dmPin)
{
    if (dmPin == (uint8_t)(dpPin + 1))
    {
        s_usbPinout = PIO_USB_PINOUT_DPDM;
    }
    else if (dpPin == (uint8_t)(dmPin + 1))
    {
        s_usbPinout = PIO_USB_PINOUT_DMDP;
    }
    else
    {
        return false;
    }

    s_usbDpPin = dpPin;
    s_usbDmPin = dmPin;
    return true;
}

void usbHostTask()
{
    s_taskLoops++;

    // A finite timeout lets this core run the retry/diagnostic state machine
    // even when no USB events are arriving.
    USBHost.task(1);

    const uint32_t now = millis();

    if (s_startRequested && !tuh_rhport_is_active(1) &&
        (s_initAttempts == 0 ||
         (uint32_t)(now - s_lastInitAttemptMs) >= USB_HOST_RETRY_INTERVAL_MS))
    {
        startHost(now);
    }

    if (s_mouseMounted && s_reportsSinceMount == 0 &&
        (uint32_t)(now - s_lastRearmMs) >= 1000)
    {
        // If the first interrupt transfer never completed, poke the endpoint
        // again; this is harmless when a transfer is already pending.
        s_lastRearmMs = now;
        tuh_hid_receive_report(s_mouseDevAddr, s_mouseInstance);
    }

    if (tuh_rhport_is_active(1) && !s_mouseMounted && !s_busResetActive &&
        !anyDeviceMounted() &&
        (uint32_t)(now - s_lastBusResetMs) >= USB_HOST_BUS_RESET_INTERVAL_MS)
    {
        s_lastBusResetMs = now;
        if (tuh_rhport_reset_bus(1, true))
        {
            s_busResetActive = true;
            s_busResetStartedMs = now;
            s_busResets++;
        }
    }

    if (s_busResetActive &&
        (uint32_t)(now - s_busResetStartedMs) >= USB_HOST_BUS_RESET_LEN_MS)
    {
        tuh_rhport_reset_bus(1, false);
        s_busResetActive = false;
    }

    if ((uint32_t)(now - s_lastDiagUpdateMs) >= USB_HOST_DIAG_INTERVAL_MS)
    {
        s_lastDiagUpdateMs = now;
        updateDiagnostics(now);
    }
}

bool usbHostTakeMouseReport(MouseReport *out)
{
    bool haveReport = false;

    mutex_enter_blocking(&s_lock);
    if (s_head != s_tail)
    {
        *out = s_queue[s_tail];
        s_tail = (uint8_t)((s_tail + 1) % kQueueSize);
        haveReport = true;
    }
    mutex_exit(&s_lock);

    return haveReport;
}

bool usbHostMouseConnected()
{
    return s_mouseMounted;
}

bool usbHostGetMouseInfo(UsbMouseInfo *out)
{
    if (!out)
    {
        return false;
    }

    mutex_enter_blocking(&s_lock);
    *out = s_info;
    out->dropped = s_dropped;
    mutex_exit(&s_lock);

    return out->connected;
}

void usbHostGetDiagnostics(UsbHostDiagnostics *out)
{
    if (!out)
    {
        return;
    }

    mutex_enter_blocking(&s_lock);
    *out = s_diag;
    mutex_exit(&s_lock);
}

void usbHostPrintDiagnostics()
{
#if USB_HOST_DIAGNOSTICS
    static bool s_printedConfig = false;
    if (!s_printedConfig)
    {
        s_printedConfig = true;
#if PIN_USB_VBUS_EN >= 0
        Serial.printf("[usb] init: D+ = GP%d, D- = GP%d (%s), VBUS enable = "
                      "GP%d, clock = %lu MHz\n",
                      s_usbDpPin, s_usbDmPin,
                      s_usbPinout == PIO_USB_PINOUT_DPDM ? "DPDM" : "DMDP",
                      PIN_USB_VBUS_EN,
                      (unsigned long)(clock_get_hz(clk_sys) / 1000000));
#else
        Serial.printf("[usb] init: D+ = GP%d, D- = GP%d (%s), mouse VBUS "
                      "always on, clock = %lu MHz\n",
                      s_usbDpPin, s_usbDmPin,
                      s_usbPinout == PIO_USB_PINOUT_DPDM ? "DPDM" : "DMDP",
                      (unsigned long)(clock_get_hz(clk_sys) / 1000000));
#endif
        Serial.printf("[usb] PIO map: tx pio%u/sm%u, rx pio%u/sm%u, "
                      "eop sm%u, dma%u\n",
                      USB_HOST_PIO_TX_NUM, USB_HOST_PIO_TX_SM,
                      USB_HOST_PIO_RX_NUM, USB_HOST_PIO_RX_SM,
                      USB_HOST_PIO_EOP_SM, USB_HOST_DMA_CH);
    }

    UsbHostDiagnostics d;
    usbHostGetDiagnostics(&d);

    const char *lineState;
    if (d.busResetActive)
    {
        lineState = "RESET";
    }
    else if (d.dpHigh && d.dmHigh)
    {
        lineState = "SE1";
    }
    else if (d.dpHigh && !d.dmHigh)
    {
        lineState = "FS-IDLE";
    }
    else if (!d.dpHigh && d.dmHigh)
    {
        lineState = "LS-IDLE";
    }
    else
    {
        lineState = "SE0";
    }

    const char *initState =
        (d.initAttempts == 0) ? "wait" : (d.lastInitOk ? "ok" : "fail");

    Serial.printf("[usb] t=%lus loop=%lu host=%s init=%s/%lu resets=%lu "
                  "clk=%luMHz vbus=%s D+=%d D-=%d line=%s sof=%lu devs=%u "
                  "hid=%u mouse=%s\n",
                  (unsigned long)(millis() / 1000),
                  (unsigned long)d.taskLoops,
                  d.hostActive ? "active" : "DOWN",
                  initState,
                  (unsigned long)d.initAttempts,
                  (unsigned long)d.busResets,
                  (unsigned long)(d.clockHz / 1000000),
                  d.vbusPinUsed ? (d.vbusEnabled ? "ON" : "off") : "n/a",
                  d.dpHigh ? 1 : 0, d.dmHigh ? 1 : 0,
                  lineState,
                  (unsigned long)d.frameNumber,
                  (unsigned)d.deviceCount,
                  (unsigned)d.hidInterfaceCount,
                  d.mouseMounted ? "YES" : "no");

    const uint8_t listed =
        (d.hidInterfaceCount < USB_HOST_MAX_HID_IFACES)
            ? d.hidInterfaceCount
            : USB_HOST_MAX_HID_IFACES;
    for (uint8_t i = 0; i < listed; i++)
    {
        const UsbHidInterfaceInfo &itf = d.hidInterfaces[i];
        Serial.printf("[usb]   itf d=%u i=%u num=%u proto=%u\n",
                      (unsigned)itf.devAddr, (unsigned)itf.instance,
                      (unsigned)itf.interfaceNumber, (unsigned)itf.protocol);
    }

    if (d.mouseMounted)
    {
        Serial.printf("[usb]   mouse %04X:%04X id=%u X%u-bit Y%u-bit "
                      "wheel=%s pan=%s btn=%u\n",
                      (unsigned)d.mouse.vid, (unsigned)d.mouse.pid,
                      (unsigned)d.mouse.reportId,
                      (unsigned)d.mouse.xBits, (unsigned)d.mouse.yBits,
                      d.mouse.hasWheel ? "yes" : "no",
                      d.mouse.hasPan ? "yes" : "no",
                      (unsigned)d.mouse.buttonCount);
        if (!d.mouse.hasX)
        {
            Serial.println("[usb]   note: descriptor parse failed, using "
                           "the boot mouse report layout");
        }
        Serial.printf("[usb]   reports=%lu parsed=%lu parseErr=%lu drop=%lu "
                      "last=%lums\n",
                      (unsigned long)d.reportsReceived,
                      (unsigned long)d.reportsParsed,
                      (unsigned long)d.parseErrors,
                      (unsigned long)d.queueDropped,
                      (unsigned long)d.lastReportAgeMs);
    }
    else
    {
        Serial.printf("[usb]   reports=%lu parsed=%lu parseErr=%lu drop=%lu "
                      "hidMountCb=%u hidUmountCb=%u devMountCb=%u "
                      "devUmountCb=%u\n",
                      (unsigned long)d.reportsReceived,
                      (unsigned long)d.reportsParsed,
                      (unsigned long)d.parseErrors,
                      (unsigned long)d.queueDropped,
                      (unsigned)d.hidMountCallbacks,
                      (unsigned)d.hidUmountCallbacks,
                      (unsigned)d.deviceMountCallbacks,
                      (unsigned)d.deviceUmountCallbacks);

        // Rate-limit the advice so the console stays readable.
        static uint32_t s_lastHintMs = 0;
        const uint32_t now = millis();
        if ((uint32_t)(now - s_lastHintMs) >= 5000)
        {
            s_lastHintMs = now;

            if (!d.hostActive)
            {
                if (d.initAttempts == 0)
                {
                    Serial.println("[usb] waiting for the deferred host start");
                }
                else
                {
                    Serial.println("[usb] host stack inactive - retrying init");
                }
            }
            else if (d.busResetActive)
            {
                Serial.println("[usb] pulsing a USB bus reset");
            }
            else if (d.deviceCount > 0)
            {
                Serial.println("[usb] device(s) enumerated but no mouse "
                               "interface matched - check the protocols above "
                               "(boot mouse = proto 2, report-only mouse = 0)");
            }
            else if (d.dpHigh && !d.dmHigh)
            {
                Serial.println("[usb] D+ pull-up is present (full-speed device "
                               "detected) but enumeration is not completing.");
                Serial.println("[usb] D+ being high does not prove D- is "
                               "connected; check D- continuity from GP17 to the "
                               "mouse, 22-27 ohm series resistors, short/twisted "
                               "wires and GND.");
                Serial.println("[usb] Try env:usbtest (BLE off) or "
                               "env:usbtest_nowifi (CYW43 completely off).");
            }
            else if (!d.dpHigh && d.dmHigh)
            {
                Serial.println("[usb] low-speed idle seen: D+/D- may be swapped "
                               "(a mouse is full-speed)");
            }
            else if (d.dpHigh && d.dmHigh)
            {
                Serial.println("[usb] both data lines are HIGH (SE1), which is "
                               "not a valid USB state. Check for a solder bridge "
                               "between GP16 and GP17, or a shorted / charge-only "
                               "USB cable.");
                Serial.println("[usb] unplug the mouse: if SE1 remains the short "
                               "is on the Pico/perfboard; if it becomes FS-IDLE, "
                               "the mouse lead or connector has D+/D- shorted.");
            }
            else
            {
                Serial.println("[usb] no device: D+ never goes high. Check the "
                               "mouse 5V VBUS first (measure it at the mouse), "
                               "then GND, D+ on GP16, D- on GP17, and a "
                               "data-capable cable");
            }
        }
    }
#endif
}
