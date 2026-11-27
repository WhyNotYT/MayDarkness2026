#include <Arduino.h>
#include <HID_Mouse.h>
#include <math.h>

#include "ble_hid.h"
#include "config.h"
#include "imu.h"
#include "mouse_controller.h"
#include "usb_host.h"

namespace
{

enum class Mode
{
    Mouse,
    Presentation,
    Xbox
};

constexpr uint8_t kLeftButton = MOUSE_LEFT;   // 0x01
constexpr uint8_t kRightButton = MOUSE_RIGHT; // 0x02
constexpr uint8_t kModeButtons = kLeftButton | kRightButton;

Mode s_mode = Mode::Mouse;

bool s_centerSet = false;
float s_centerYaw = 0.0f;
float s_centerPitch = 0.0f;
float s_virtualX = 0.0f;
float s_virtualY = 0.0f;

// Physical state from the USB mouse vs. what the BLE host currently sees.
uint8_t s_hostButtons = 0;
uint8_t s_lastPhysicalButtons = 0;
uint8_t s_suppressButtons = 0;

bool s_lastUsbConnected = false;

// Sub-count remainder for USB_MOUSE_SENSITIVITY_PERCENT so slow movement still
// produces pixels instead of being rounded away.
int32_t s_moveRemainderX = 0;
int32_t s_moveRemainderY = 0;

bool s_rightExitPending = false;
uint32_t s_rightExitMs = 0;

// Xbox gamepad state.
float s_xboxCenterRoll = 0.0f;
float s_xboxCenterPitch = 0.0f;
uint32_t s_xboxButtons = 0;
int16_t s_xboxLastX = 0;
int16_t s_xboxLastY = 0;
int16_t s_xboxZ = 0;
uint32_t s_lastXboxSendMs = 0;

int8_t clamp8(int32_t value)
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

void sendButtonSync()
{
    if (bleHidConnected())
    {
        bleHidSendMouse(s_hostButtons, 0, 0, 0, 0);
    }
}

void centerPointer()
{
    const ImuAngles angles = imuGetAngles();
    s_centerYaw = angles.yawRad;
    s_centerPitch = angles.pitchRad;
    s_virtualX = 0.0f;
    s_virtualY = 0.0f;
    s_centerSet = true;
    Serial.println("Presentation center set");
}

void enterPresentation()
{
    if (s_mode == Mode::Presentation)
    {
        return;
    }

    s_mode = Mode::Presentation;
    s_centerSet = false;

    // Release the mode buttons on the host but keep any other held buttons
    // (middle/side) consistent. Suppress them until they are released.
    s_suppressButtons |= (uint8_t)(s_lastPhysicalButtons & kModeButtons);
    s_hostButtons = s_lastPhysicalButtons & (uint8_t)~kModeButtons;
    sendButtonSync();

    Serial.println("Presentation pointer mode: LEFT=center, RIGHT=mouse, "
                   "LEFT+RIGHT=Xbox gamepad");
}

void exitPresentation()
{
    if (s_mode == Mode::Mouse)
    {
        return;
    }

    s_mode = Mode::Mouse;
    s_centerSet = false;
    s_rightExitPending = false;

    // Keep any buttons that are still held hidden from the host until they are
    // released.
    s_suppressButtons |= (uint8_t)(s_lastPhysicalButtons & kModeButtons);

    Serial.println("Mouse mode");
}

int16_t xboxAxis(float angle, float fullRad, float sign)
{
    if (fabsf(angle) < XBOX_AXIS_DEADZONE_RAD)
    {
        angle = 0.0f;
    }

    float value = angle * sign / fullRad * 32767.0f;
    value = constrain(value, -32767.0f, 32767.0f);
    return (int16_t)lroundf(value);
}

uint32_t gamepadButtons(uint8_t mouseButtons)
{
    uint32_t buttons = 0;
    if (mouseButtons & kLeftButton)
    {
        buttons |= 1UL << 0;
    }
    if (mouseButtons & kRightButton)
    {
        buttons |= 1UL << 1;
    }
    if (mouseButtons & MOUSE_MIDDLE)
    {
        buttons |= 1UL << 2;
    }
    if (mouseButtons & 0x08)
    {
        buttons |= 1UL << 3;
    }
    if (mouseButtons & 0x10)
    {
        buttons |= 1UL << 4;
    }
    return buttons;
}

bool sendXboxReport(bool force)
{
    if (!bleHidConnected())
    {
        return false;
    }

    const uint32_t now = millis();
    if (!force && (uint32_t)(now - s_lastXboxSendMs) < XBOX_SEND_INTERVAL_MS)
    {
        return false;
    }
    s_lastXboxSendMs = now;
    return bleHidSendGamepad(s_xboxButtons, s_xboxLastX, s_xboxLastY,
                             s_xboxZ);
}

void enterXbox(uint8_t rawButtons)
{
    if (s_mode != Mode::Presentation)
    {
        return;
    }

    const ImuAngles angles = imuGetAngles();
    s_mode = Mode::Xbox;
    s_centerSet = false;
    s_rightExitPending = false;
    s_xboxCenterRoll = angles.rollRad;
    s_xboxCenterPitch = angles.pitchRad;
    s_xboxButtons = gamepadButtons(rawButtons);
    s_xboxLastX = 0;
    s_xboxLastY = 0;
    s_xboxZ = 0;
    s_lastXboxSendMs = 0;

    // Make sure the mouse collection is neutral while the gamepad is active.
    s_hostButtons = 0;
    sendButtonSync();
    sendXboxReport(true);

    Serial.println("Xbox gamepad mode: IMU = left stick, LEFT=A RIGHT=B "
                   "MIDDLE=X, wheel = sticky Z, shake to exit");
}

void exitXbox()
{
    if (s_mode != Mode::Xbox)
    {
        return;
    }

    s_xboxButtons = 0;
    s_xboxLastX = 0;
    s_xboxLastY = 0;
    s_xboxZ = 0;
    if (bleHidConnected())
    {
        bleHidSendGamepad(0, 0, 0);
    }

    s_mode = Mode::Mouse;
    s_centerSet = false;
    s_hostButtons = 0;
    sendButtonSync();

    // Keep consumed clicks hidden until they are released.
    s_suppressButtons |= (uint8_t)(s_lastPhysicalButtons & kModeButtons);
    Serial.println("Mouse mode");
}

void handleXboxReport(const MouseReport &report)
{
    const uint32_t buttons = gamepadButtons(report.buttons);
    bool changed = (buttons != s_xboxButtons);
    s_xboxButtons = buttons;

    // Wheel up/down changes the sticky Z axis; it never springs back.
    if (report.wheel != 0)
    {
        int32_t z = (int32_t)s_xboxZ + (int32_t)report.wheel * XBOX_Z_STEP;
        z = constrain(z, -32767, 32767);
        if (z != s_xboxZ)
        {
            s_xboxZ = (int16_t)z;
            changed = true;
        }
    }

    s_suppressButtons |= (uint8_t)(report.buttons & kModeButtons);
    s_suppressButtons &= report.buttons;

    if (changed)
    {
        sendXboxReport(true);
    }
    // Physical movement is ignored in Xbox mode.
}

// Splits motion larger than a HID relative report (±127) across several BLE
// reports so fast mouse movements are not lost.
void sendMotion(int32_t dx, int32_t dy, int8_t wheel, int8_t pan)
{
    if (!bleHidConnected())
    {
        return;
    }

    bool first = true;
    while (first || dx != 0 || dy != 0)
    {
        first = false;

        const int8_t stepX = clamp8(dx);
        const int8_t stepY = clamp8(dy);
        const int8_t stepWheel = wheel;
        const int8_t stepPan = pan;
        wheel = 0;
        pan = 0;

        if (!bleHidSendMouse(s_hostButtons, stepX, stepY, stepWheel, stepPan))
        {
            break;
        }

        dx -= stepX;
        dy -= stepY;
    }
}

void handleReport(const MouseReport &report)
{
    const uint8_t rawButtons = report.buttons;
    const uint8_t changed = rawButtons ^ s_lastPhysicalButtons;

    // Presentation mode + both clicks = Xbox gamepad mode.
    if (s_mode == Mode::Presentation &&
        (rawButtons & kModeButtons) == kModeButtons)
    {
        enterXbox(rawButtons);
        s_lastPhysicalButtons = rawButtons;
        s_suppressButtons &= rawButtons;
        return;
    }

    if (s_mode == Mode::Xbox)
    {
        handleXboxReport(report);
        s_lastPhysicalButtons = rawButtons;
        return;
    }

    const bool wasPresentation = (s_mode == Mode::Presentation);

    if (wasPresentation)
    {
        if ((changed & kLeftButton) && (rawButtons & kLeftButton))
        {
            centerPointer();
        }
        if ((changed & kRightButton) && (rawButtons & kRightButton))
        {
            // Delay the exit briefly so a left+right chord can be recognised.
            s_rightExitPending = true;
            s_rightExitMs = millis();
        }
    }

    uint8_t hostButtons;
    if (wasPresentation)
    {
        // Left/right are consumed by presentation mode, everything else passes
        // through.
        hostButtons = rawButtons & (uint8_t)~kModeButtons;
    }
    else
    {
        hostButtons = rawButtons & (uint8_t)~s_suppressButtons;
    }

    // If right-click just left presentation mode, keep it hidden from the host
    // until it is released, so exiting does not open a context menu.
    if (wasPresentation && s_mode == Mode::Mouse)
    {
        s_suppressButtons |= (uint8_t)(rawButtons & kModeButtons);
    }

    const bool buttonsChanged = (hostButtons != s_hostButtons);
    s_hostButtons = hostButtons;

    if (!wasPresentation)
    {
        // Scale USB movement down while keeping fractional counts, so slow
        // movement still eventually moves the cursor.
        int32_t scaledX = 0;
        int32_t scaledY = 0;
        if (USB_MOUSE_SENSITIVITY_PERCENT != 100)
        {
            const int32_t totalX =
                s_moveRemainderX + (int32_t)report.dx * USB_MOUSE_SENSITIVITY_PERCENT;
            const int32_t totalY =
                s_moveRemainderY + (int32_t)report.dy * USB_MOUSE_SENSITIVITY_PERCENT;
            scaledX = totalX / 100;
            scaledY = totalY / 100;
            s_moveRemainderX = totalX % 100;
            s_moveRemainderY = totalY % 100;
        }
        else
        {
            scaledX = report.dx;
            scaledY = report.dy;
        }

        if (buttonsChanged || scaledX || scaledY || report.wheel || report.pan)
        {
            sendMotion(scaledX, scaledY, report.wheel, report.pan);
        }
    }
    else if (buttonsChanged || report.wheel != 0 || report.pan != 0)
    {
        // Physical movement is ignored while pointing, but scrolling and extra
        // buttons stay useful (for example wheel to change slides).
        sendMotion(0, 0, report.wheel, report.pan);
    }

    s_suppressButtons &= rawButtons;
    s_lastPhysicalButtons = rawButtons;
}

void applyXbox()
{
    if (s_mode != Mode::Xbox || !imuIsReady())
    {
        return;
    }

    const ImuAngles angles = imuGetAngles();
    const int16_t x =
        xboxAxis(angles.rollRad - s_xboxCenterRoll, XBOX_STICK_X_FULL_RAD,
                 XBOX_STICK_X_SIGN);
    const int16_t y =
        xboxAxis(angles.pitchRad - s_xboxCenterPitch, XBOX_STICK_Y_FULL_RAD,
                 XBOX_STICK_Y_SIGN);

    if (x != s_xboxLastX || y != s_xboxLastY)
    {
        if (sendXboxReport(false))
        {
            s_xboxLastX = x;
            s_xboxLastY = y;
        }
    }
}

void applyPointer()
{
    if (s_mode != Mode::Presentation || !s_centerSet || !imuIsReady())
    {
        return;
    }
    const ImuAngles angles = imuGetAngles();
    float yawDelta = angles.yawRad - s_centerYaw;
    float pitchDelta = angles.pitchRad - s_centerPitch;

    if (fabsf(yawDelta) < IMU_POINTER_DEADZONE_RAD)
    {
        yawDelta = 0.0f;
    }
    if (fabsf(pitchDelta) < IMU_POINTER_DEADZONE_RAD)
    {
        pitchDelta = 0.0f;
    }

    float targetX =
        yawDelta * IMU_POINTER_PIXELS_PER_RADIAN * IMU_POINTER_X_SIGN;
    float targetY =
        pitchDelta * IMU_POINTER_PIXELS_PER_RADIAN * IMU_POINTER_Y_SIGN;

    targetX = constrain(targetX, -IMU_POINTER_MAX_OFFSET_PX,
                        IMU_POINTER_MAX_OFFSET_PX);
    targetY = constrain(targetY, -IMU_POINTER_MAX_OFFSET_PX,
                        IMU_POINTER_MAX_OFFSET_PX);

    const int32_t dx = (int32_t)lroundf(targetX - s_virtualX);
    const int32_t dy = (int32_t)lroundf(targetY - s_virtualY);
    if (dx == 0 && dy == 0)
    {
        return;
    }

    if (!bleHidConnected())
    {
        // Do not accumulate a huge jump for when the host reconnects.
        s_virtualX = targetX;
        s_virtualY = targetY;
        return;
    }

    const int8_t stepX = clamp8(dx);
    const int8_t stepY = clamp8(dy);
    if (bleHidSendMouse(s_hostButtons, stepX, stepY, 0, 0))
    {
        s_virtualX += stepX;
        s_virtualY += stepY;
    }
}

void logMouseInfo()
{
    UsbMouseInfo info;
    if (!usbHostGetMouseInfo(&info))
    {
        return;
    }

    Serial.printf("USB mouse %04X:%04X, report ID %u, X%u-bit Y%u-bit, "
                  "wheel=%s pan=%s buttons=%u\n",
                  info.vid, info.pid, (unsigned)info.reportId,
                  (unsigned)info.xBits, (unsigned)info.yBits,
                  info.hasWheel ? "yes" : "no", info.hasPan ? "yes" : "no",
                  (unsigned)info.buttonCount);
    if (!info.hasX)
    {
        Serial.println("  (descriptor parse failed; using boot mouse layout)");
    }
}

} // namespace

void mouseControllerBegin()
{
    s_lastUsbConnected = usbHostMouseConnected();
    if (s_lastUsbConnected)
    {
        logMouseInfo();
    }

    Serial.println("Mouse mode (shake -> presentation; LEFT+RIGHT in "
                   "presentation -> Xbox gamepad)");
    if (!imuIsReady())
    {
        Serial.println("IMU unavailable: presentation/Xbox modes are disabled");
    }
}

void mouseControllerUpdate()
{
    const bool usbConnected = usbHostMouseConnected();

    // Always poll the IMU: it updates the pointing angles used in presentation
    // mode, and returns true once per shake gesture.
    const bool shake = imuPoll();

    // The shake detector switches normal mouse mode -> presentation mode, and
    // exits Xbox mode back to normal mouse mode.
    if (shake)
    {
        if (s_mode == Mode::Mouse && usbConnected)
        {
            enterPresentation();
        }
        else if (s_mode == Mode::Xbox)
        {
            exitXbox();
        }
    }

    if (usbConnected != s_lastUsbConnected)
    {
        s_lastUsbConnected = usbConnected;
        if (usbConnected)
        {
            logMouseInfo();
        }
        else
        {
            // Without the mouse PCB there is no way to click, so fall back.
            if (s_mode == Mode::Presentation)
            {
                exitPresentation();
            }
            else if (s_mode == Mode::Xbox)
            {
                exitXbox();
            }
            s_lastPhysicalButtons = 0;
            s_suppressButtons = 0;
            s_hostButtons = 0;
            s_centerSet = false;
            s_moveRemainderX = 0;
            s_moveRemainderY = 0;
            // Release anything the BLE host still thinks is held.
            sendButtonSync();
        }
    }

    MouseReport report;
    while (usbHostTakeMouseReport(&report))
    {
        handleReport(report);
    }

    if (s_rightExitPending && s_mode == Mode::Presentation &&
        (uint32_t)(millis() - s_rightExitMs) >= PRESENTATION_CHORD_WINDOW_MS)
    {
        exitPresentation();
    }

    applyXbox();
    applyPointer();
}
