#include <Arduino.h>
#include <Wire.h>
#include <MPU6500_WE.h>

#include "config.h"
#include "imu.h"

// MPU9250_WE / MPU6500_WE reject any WHO_AM_I value other than their own, but
// the MPU-9250 (0x71), MPU-6500 (0x70) and MPU-9255 (0x73) share the same
// accelerometer/gyroscope register map. Read the ID ourselves and pass it to
// the base initialiser so all three modules configure correctly.
class Mpu925x : public MPU6500_WE
{
public:
    explicit Mpu925x(uint8_t address) : MPU6500_WE(address) {}

    bool initAny()
    {
        const uint8_t id = whoAmI();
        if (id != 0x70 && id != 0x71 && id != 0x73)
        {
            return false;
        }
        return MPU6500_WE::init(id);
    }
};

static Mpu925x s_imuPrimary(IMU_I2C_ADDRESS);
static Mpu925x s_imuAlternate(IMU_I2C_ADDRESS_ALT);
static Mpu925x *s_imu = nullptr;

struct Vec3
{
    float x;
    float y;
    float z;
};

static float vecDot(const Vec3 &a, const Vec3 &b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static Vec3 vecCross(const Vec3 &a, const Vec3 &b)
{
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

static float vecLength(const Vec3 &v)
{
    return sqrtf(vecDot(v, v));
}

static Vec3 vecNormalize(const Vec3 &v)
{
    const float len = vecLength(v);
    if (len < 0.0001f)
    {
        return {0.0f, 0.0f, 1.0f};
    }
    return {v.x / len, v.y / len, v.z / len};
}

static Vec3 vecRotateAround(const Vec3 &v, const Vec3 &axis, float angle)
{
    const Vec3 k = vecNormalize(axis);
    const float c = cosf(angle);
    const float s = sinf(angle);
    const float d = vecDot(k, v);
    const Vec3 cross = vecCross(k, v);
    return {v.x * c + cross.x * s + k.x * d * (1.0f - c),
            v.y * c + cross.y * s + k.y * d * (1.0f - c),
            v.z * c + cross.z * s + k.z * d * (1.0f - c)};
}

// Mouse-aligned frame derived while the mouse rests in its normal position:
// +up from gravity, +forward is the projection of the IMU's X axis (rotated by
// IMU_MOUNT_YAW_OFFSET_DEG if needed), +left = up x forward.
static Vec3 s_up = {0.0f, 0.0f, 1.0f};
static Vec3 s_left = {0.0f, 1.0f, 0.0f};
static Vec3 s_forward = {1.0f, 0.0f, 0.0f};
static Vec3 s_gyroBias = {0.0f, 0.0f, 0.0f};

static bool s_ready = false;
static uint32_t s_lastPollMs = 0;

// Orientation used by presentation pointer mode.
static ImuAngles s_angles = {0.0f, 0.0f, 0.0f};
static uint32_t s_lastAngleMs = 0;
static bool s_anglesStarted = false;

// Shake detector state (hysteresis + cooldown, one key per shake burst).
static bool s_armed = true;
static bool s_belowRelease = false;
static uint32_t s_belowSinceMs = 0;
static uint32_t s_lastShakeMs = 0;

bool imuBegin()
{
    Wire.setSDA(IMU_I2C_SDA);
    Wire.setSCL(IMU_I2C_SCL);
    Wire.begin();
    Wire.setClock(IMU_I2C_CLOCK_HZ);

    s_imu = &s_imuPrimary;
    if (!s_imu->initAny())
    {
        s_imu = &s_imuAlternate;
        if (!s_imu->initAny())
        {
            Serial.printf("MPU-9250/6500/9255 not detected on I2C "
                          "(SDA=GP%d, SCL=GP%d, tried 0x%02X/0x%02X, "
                          "WHO_AM_I=0x%02X)\n",
                          IMU_I2C_SDA, IMU_I2C_SCL,
                          IMU_I2C_ADDRESS, IMU_I2C_ADDRESS_ALT,
                          s_imuPrimary.whoAmI());
            s_imu = nullptr;
            s_ready = false;
            return false;
        }
    }

    // +/-4 g and +/-500 deg/s give enough headroom for vigorous shaking while
    // still resolving normal mouse movement. DLPF 3 is ~41 Hz bandwidth.
    s_imu->setAccRange(MPU6500_ACC_RANGE_4G);
    s_imu->setGyrRange(MPU6500_GYRO_RANGE_500);
    s_imu->enableAccDLPF(true);
    s_imu->setAccDLPF(MPU6500_DLPF_3);
    s_imu->enableGyrDLPF();
    s_imu->setGyrDLPF(MPU6500_DLPF_3);

    // Boot calibration. The mouse is assumed to be resting in its normal
    // position: average gravity to find world-up in the IMU frame, and average
    // the gyro to remove its bias. This compensates for a tilted/misaligned
    // module and keeps the derived yaw/pitch/roll axes mouse-aligned.
    Serial.println("IMU boot calibration: keep the mouse still in its normal "
                   "position...");
    delay(250);
    Vec3 accSum = {0.0f, 0.0f, 0.0f};
    Vec3 gyrSum = {0.0f, 0.0f, 0.0f};
    for (uint16_t i = 0; i < IMU_CALIBRATION_SAMPLES; i++)
    {
        const xyzFloat a = s_imu->getGValues();
        const xyzFloat g = s_imu->getGyrValues();
        accSum.x += a.x;
        accSum.y += a.y;
        accSum.z += a.z;
        gyrSum.x += g.x;
        gyrSum.y += g.y;
        gyrSum.z += g.z;
        delay(IMU_CALIBRATION_DELAY_MS);
    }

    const float invSamples = 1.0f / (float)IMU_CALIBRATION_SAMPLES;
    accSum.x *= invSamples;
    accSum.y *= invSamples;
    accSum.z *= invSamples;
    gyrSum.x *= invSamples;
    gyrSum.y *= invSamples;
    gyrSum.z *= invSamples;
    s_gyroBias = gyrSum;

    const float accMagnitude = vecLength(accSum);
    if (accMagnitude > 0.5f && accMagnitude < 1.5f)
    {
        s_up = vecNormalize(accSum);

        Vec3 forward = {1.0f, 0.0f, 0.0f};
        float d = vecDot(forward, s_up);
        forward.x -= s_up.x * d;
        forward.y -= s_up.y * d;
        forward.z -= s_up.z * d;
        if (vecLength(forward) < 0.2f)
        {
            forward = {0.0f, 1.0f, 0.0f};
            d = vecDot(forward, s_up);
            forward.x -= s_up.x * d;
            forward.y -= s_up.y * d;
            forward.z -= s_up.z * d;
        }
        forward = vecNormalize(forward);
        if (IMU_MOUNT_YAW_OFFSET_DEG != 0.0f)
        {
            forward = vecRotateAround(forward, s_up,
                                      IMU_MOUNT_YAW_OFFSET_DEG * DEG_TO_RAD);
        }
        s_forward = vecNormalize(forward);
        s_left = vecNormalize(vecCross(s_up, s_forward));

        Serial.printf("IMU calibrated: up=(%.2f,%.2f,%.2f) "
                      "fwd=(%.2f,%.2f,%.2f) bias=(%.1f,%.1f,%.1f)dps\n",
                      s_up.x, s_up.y, s_up.z,
                      s_forward.x, s_forward.y, s_forward.z,
                      s_gyroBias.x, s_gyroBias.y, s_gyroBias.z);
    }
    else
    {
        Serial.printf("IMU calibration skipped: |a|=%.2f g (keep the mouse "
                      "still at boot)\n", accMagnitude);
    }

    s_ready = true;
    // Start disarmed and let the detector re-arm after the sensor has been
    // quiet for a moment; this avoids false shakes while the board is handled
    // during boot.
    s_armed = false;
    s_belowRelease = false;
    s_lastShakeMs = millis();
    s_lastPollMs = 0;
    s_angles = ImuAngles{0.0f, 0.0f, 0.0f};
    s_lastAngleMs = millis();
    s_anglesStarted = false;

    Serial.printf("MPU-925x initialised at I2C 0x%02X (WHO_AM_I=0x%02X), "
                  "shake detector armed\n",
                  s_imu == &s_imuPrimary ? IMU_I2C_ADDRESS : IMU_I2C_ADDRESS_ALT,
                  s_imu->whoAmI());
    return true;
}

bool imuPoll()
{
    if (!s_ready)
    {
        return false;
    }

    const uint32_t now = millis();
    if ((uint32_t)(now - s_lastPollMs) < IMU_POLL_INTERVAL_MS)
    {
        return false;
    }
    s_lastPollMs = now;

    const xyzFloat acc = s_imu->getGValues();
    const xyzFloat gyr = s_imu->getGyrValues();

    // Remove the boot-measured gyro bias, then project the body-frame rate onto
    // the calibrated mouse frame.
    const Vec3 gyro = {gyr.x - s_gyroBias.x,
                       gyr.y - s_gyroBias.y,
                       gyr.z - s_gyroBias.z};

    // Integrate the mouse-aligned gyro axes into the relative pointing angles.
    // A per-axis deadband suppresses residual drift while held still.
    const uint32_t elapsedMs = now - s_lastAngleMs;
    s_lastAngleMs = now;
    if (s_anglesStarted)
    {
        const uint32_t dtMs = (elapsedMs > 100) ? 100 : elapsedMs;
        const float dt = (float)dtMs * 0.001f;

        float yawDps = vecDot(gyro, s_up);
        float pitchDps = vecDot(gyro, s_left);
        float rollDps = vecDot(gyro, s_forward);

        if (fabsf(yawDps) < IMU_GYRO_DEADBAND_DPS)
        {
            yawDps = 0.0f;
        }
        if (fabsf(pitchDps) < IMU_GYRO_DEADBAND_DPS)
        {
            pitchDps = 0.0f;
        }
        if (fabsf(rollDps) < IMU_GYRO_DEADBAND_DPS)
        {
            rollDps = 0.0f;
        }

        s_angles.yawRad += yawDps * DEG_TO_RAD * IMU_YAW_GYRO_SIGN * dt;
        s_angles.pitchRad += pitchDps * DEG_TO_RAD * IMU_PITCH_GYRO_SIGN * dt;
        s_angles.rollRad += rollDps * DEG_TO_RAD * IMU_ROLL_GYRO_SIGN * dt;
    }
    else
    {
        s_anglesStarted = true;
    }

    // Orientation-independent shake signal: at rest the acceleration magnitude
    // is ~1 g regardless of how the module is mounted.
    const float accMag = sqrtf(acc.x * acc.x + acc.y * acc.y + acc.z * acc.z);
    const float accDeviation = fabsf(accMag - 1.0f);
    const float gyrMag = vecLength(gyro);

    const bool aboveTrigger =
        (accDeviation >= IMU_SHAKE_TRIGGER_G) ||
        (gyrMag >= IMU_SHAKE_TRIGGER_DPS);
    const bool belowRelease =
        (accDeviation <= IMU_SHAKE_RELEASE_G) &&
        (gyrMag <= IMU_SHAKE_RELEASE_DPS);

    if (belowRelease)
    {
        if (!s_belowRelease)
        {
            s_belowRelease = true;
            s_belowSinceMs = now;
        }
        if (!s_armed &&
            (uint32_t)(now - s_belowSinceMs) >= IMU_SHAKE_SETTLE_MS &&
            (uint32_t)(now - s_lastShakeMs) >= IMU_SHAKE_COOLDOWN_MS)
        {
            s_armed = true;
        }
    }
    else
    {
        s_belowRelease = false;
    }

    if (s_armed && aboveTrigger)
    {
        s_armed = false;
        s_belowRelease = false;
        s_lastShakeMs = now;

#if IMU_DEBUG_SHAKE
        Serial.printf("Shake: |a|=%.2f g (dev %.2f g), |gyro|=%.0f dps\n",
                      accMag, accDeviation, gyrMag);
#endif
        return true;
    }

    return false;
}

bool imuIsReady()
{
    return s_ready;
}

ImuAngles imuGetAngles()
{
    return s_angles;
}
