// imu.cpp - MPU-6050 driver for the hovercraft, Arduino version.
// Same algorithm as imu.c v2 (FIFO, tilt-independent yaw, glitch-tolerant,
// optional integral term and turn prediction). Only the I2C layer changed:
// it now uses the Wire library, with a bus timeout so a glitch from the fans
// can never freeze the craft.

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "imu.h"

// ---- Settings ----
#define IMU_YAW_SIGN (-1)       // -1: on the craft a LARGER servo angle turns RIGHT (found
                                // 2026-12-01: LIFT_COMP_DEG had to be negative). Raw yaw is
                                // + = left (CCW from above), so flip it to match the servo.
                                // If turns go the wrong way / end on "turn timeout", try 1.

#define IMU_TURN_TOLERANCE 15.0f
#define IMU_TURN_LEAD_S    0.15f // end turns early to absorb overshoot: raise if turns still overshoot, lower if they stop short

#define IMU_STEER_KP      1.0f
#define IMU_STEER_KD      0.15f
#define IMU_STEER_KI      0.3f  // removes steady drift to one side (0 = off, try 0.2-0.5)
#define IMU_STEER_I_LIMIT 10.0f // max degrees the integral can add
#define IMU_STEER_LIMIT   20.0f // keeps the front US looking ahead
#define IMU_STEER_SIGN    1     // -1 if it steers the wrong way

// Spin brake: when the craft turns faster than IMU_SPIN_RATE, IMU_Steer() stops
// holding the heading and only fights the rotation, with a much bigger servo
// angle, until it is back under IMU_SPIN_CLEAR. Heading hold alone (+/-20 deg)
// can't stop a spin.
#define IMU_SPIN_RATE   90.0f   // deg/s: faster than this = spinning
#define IMU_SPIN_CLEAR  25.0f   // deg/s: slow enough again
#define IMU_SPIN_KD     0.5f    // servo degrees per deg/s while braking
#define IMU_SPIN_LIMIT  60.0f   // max servo correction while braking
static float spin_rate  = IMU_SPIN_RATE;   // changed with IMU_SetSpinBrake()
static float spin_clear = IMU_SPIN_CLEAR;
static float spin_kd    = IMU_SPIN_KD;

#define IMU_STILL_RANGE 4.0f    // deg/s allowed during calibration

// Bump (wall impact) detector: horizontal acceleration, smoothed to ignore
// fan vibration. A steady glide and being pinned both read ~0 g sideways,
// so only the impact itself is detected.
#define IMU_BUMP_G      0.30f   // smoothed horizontal accel that counts as a hit
#define IMU_BUMP_SMOOTH 0.30f   // 0..1, smaller = more smoothing (100 Hz updates)

#define GYRO_SCALE  65.5f       // +/-500 deg/s
#define ACCEL_SCALE 16384.0f    // +/-2 g
#define POLL_MS   10
#define STALL_MS  600
#define RETRY_MS  200
#define MAX_FAILS 3             // failed reads in a row before "lost"
#define MAX_GAP_S 0.5f

#define I2C_CLOCK_HZ   400000UL
#define I2C_TIMEOUT_US 3000     // a stuck transfer is abandoned after this
#define CHUNK          5        // FIFO samples per I2C read (5 x 6 = 30 bytes, Wire buffer is 32)

static uint8_t  imu_address = 0x68;
static uint8_t  connected = 0;
static uint8_t  calibrated = 0;
static uint8_t  fails = 0;
static float    bias[3] = { 0, 0, 0 };    // gyro bias, deg/s
static float    up[3] = { 0, 0, 1 };      // gravity direction (unit vector)
static float    dt_sample = 0.01f;        // measured during calibration
static float    yaw = 0;
static float    yaw_rate = 0;
static uint8_t  spinning = 0;           // spin brake active
static float    target = 0;
static float    integral = 0;
static uint32_t last_poll_ms = 0;
static uint32_t last_sample_ms = 0;
static uint32_t last_retry_ms = 0;
static uint32_t last_steer_ms = 0;
static uint8_t  cal_error = 0;
static float    cal_value = 0;
static float    h_smooth[3] = { 0, 0, 0 }; // smoothed horizontal accel, g
static float    bump_peak = 0;
static uint8_t  bumped = 0;

static float Wrap180(float a) {
    if (!isfinite(a)) return 0;
    a = fmodf(a + 180.0f, 360.0f);
    if (a < 0) a += 360.0f;
    return a - 180.0f;
}

// ---- I2C (Wire) ----

// Wire turns on the AVR's internal pull-ups (to 5 V). The board already has
// 3.3 V pull-ups for the MPU-6050, so switch the internal ones back off.
static void Pullups_Off(void) {
    digitalWrite(SDA, LOW);
    digitalWrite(SCL, LOW);
}

static void Bus_Setup(void) {
    Wire.begin();
    Wire.setClock(I2C_CLOCK_HZ);
    Wire.setWireTimeout(I2C_TIMEOUT_US, true);   // true = reset the bus on timeout
    Pullups_Off();
}

// After a timeout Wire resets itself, which turns the pull-ups back on.
static uint8_t Bus_Check(uint8_t ok) {
    if (Wire.getWireTimeoutFlag()) {
        Wire.clearWireTimeoutFlag();
        Pullups_Off();
        return 0;
    }
    return ok;
}

static uint8_t Write_Reg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(imu_address);
    Wire.write(reg);
    Wire.write(value);
    return Bus_Check(Wire.endTransmission() == 0);
}

static uint8_t Read_Regs(uint8_t reg, uint8_t* data, uint8_t count) {
    Wire.beginTransmission(imu_address);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return Bus_Check(0);   // repeated start
    if (Wire.requestFrom(imu_address, count) != count) {
        while (Wire.available()) Wire.read();
        return Bus_Check(0);
    }
    for (uint8_t n = 0; n < count; n++) data[n] = Wire.read();
    return Bus_Check(1);
}

// ---- Sensor ----

static int16_t Word(const uint8_t* d) {
    return (int16_t)(((uint16_t)d[0] << 8) | d[1]);
}

// FIFO stores every gyro sample (X, Y, Z = 6 bytes) until it is read
static uint8_t FIFO_Restart(void) {
    return Write_Reg(0x23, 0x00) &&           // stop filling
        Write_Reg(0x6A, 0x04) &&              // reset FIFO
        Write_Reg(0x6A, 0x40) &&              // enable FIFO
        Write_Reg(0x23, 0x70);                // fill with gyro X, Y, Z
}

static uint8_t Wake_And_Configure(void) {
    for (uint8_t n = 0; n < 2; n++) {
        uint8_t who = 0;
        imu_address = 0x68 + n;
        if (Read_Regs(0x75, &who, 1) && who == 0x68) {
            return Write_Reg(0x6B, 0x01) &&   // wake, gyro clock
                Write_Reg(0x6C, 0x00) &&
                Write_Reg(0x1A, 3) &&         // low-pass filter
                Write_Reg(0x19, 9) &&         // 100 Hz
                Write_Reg(0x1B, 1 << 3) &&    // gyro +/-500 deg/s
                Write_Reg(0x1C, 0) &&         // accel +/-2 g
                FIFO_Restart();
        }
    }
    return 0;
}

// Number of complete samples waiting in the FIFO (0xFFFF = read failed)
static uint16_t FIFO_Samples(void) {
    uint8_t c[2];
    if (!Read_Regs(0x72, c, 2)) return 0xFFFF;
    uint16_t bytes = ((uint16_t)c[0] << 8) | c[1];
    if (bytes >= 1000) { FIFO_Restart(); return 0; }   // overflowed: start clean
    return bytes / 6;
}

// Read 'count' (<= CHUNK) samples into rates[][3] in one I2C transfer
// (deg/s, bias not removed). Returns 'count', or 0 if the read failed.
static uint8_t FIFO_Read(float rates[][3], uint8_t count) {
    uint8_t d[CHUNK * 6];
    if (!Read_Regs(0x74, d, count * 6)) return 0;
    for (uint8_t s = 0; s < count; s++) {
        for (uint8_t k = 0; k < 3; k++) rates[s][k] = Word(&d[s * 6 + k * 2]) / GYRO_SCALE;
    }
    return count;
}

// Turning speed around "up", whatever way the IMU is mounted
static float Yaw_Rate(const float* r) {
    return IMU_YAW_SIGN * ((r[0] - bias[0]) * up[0] +
        (r[1] - bias[1]) * up[1] +
        (r[2] - bias[2]) * up[2]);
}

static void Read_Failed(void) {
    if (++fails >= MAX_FAILS) connected = 0;
}

// ---- Public functions ----

uint8_t IMU_Init(void) {
    Bus_Setup();
    delay(50);
    connected = Wake_And_Configure();
    if (connected) delay(100);
    fails = 0;
    last_sample_ms = last_poll_ms = last_retry_ms = millis();
    return connected;
}

// ~2 s, still, fans off. Measures gyro bias, the "up" direction and the sample rate.
uint8_t IMU_Calibrate(void) {
    cal_value = 0;
    if (!connected && !IMU_Init()) { cal_error = 1; return 0; }
    if (!FIFO_Restart()) { cal_error = 2; return 0; }

    float g_sum[3] = { 0, 0, 0 }, a_sum[3] = { 0, 0, 0 };
    float low[3] = { 1000, 1000, 1000 }, high[3] = { -1000, -1000, -1000 };
    uint16_t samples = 0, a_reads = 0;
    uint32_t start = millis();

    for (uint8_t loops = 0; samples < 200; loops++) {
        if (loops > 100) { cal_error = 4; cal_value = samples; return 0; }
        delay(50);
        uint8_t a[6];
        if (!Read_Regs(0x3B, a, 6)) { cal_error = 3; return 0; }
        for (uint8_t k = 0; k < 3; k++) a_sum[k] += Word(&a[k * 2]) / ACCEL_SCALE;
        a_reads++;

        uint16_t n = FIFO_Samples();
        if (n == 0xFFFF) { cal_error = 3; return 0; }
        while (n > 0) {
            float r[CHUNK][3];
            uint8_t chunk = n > CHUNK ? CHUNK : n;
            if (FIFO_Read(r, chunk) != chunk) { cal_error = 3; return 0; }
            for (uint8_t s = 0; s < chunk; s++) {
                for (uint8_t k = 0; k < 3; k++) {
                    g_sum[k] += r[s][k];
                    if (r[s][k] < low[k])  low[k] = r[s][k];
                    if (r[s][k] > high[k]) high[k] = r[s][k];
                }
            }
            samples += chunk;
            n -= chunk;
        }
    }

    for (uint8_t k = 0; k < 3; k++) {
        if (high[k] - low[k] > IMU_STILL_RANGE) {
            cal_error = 5; cal_value = high[k] - low[k]; return 0;
        }
    }

    float mag = 0;
    for (uint8_t k = 0; k < 3; k++) mag += (a_sum[k] / a_reads) * (a_sum[k] / a_reads);
    mag = sqrtf(mag);
    if (mag < 0.5f || mag > 1.5f) { cal_error = 6; cal_value = mag; return 0; }

    for (uint8_t k = 0; k < 3; k++) {
        bias[k] = g_sum[k] / samples;
        up[k] = (a_sum[k] / a_reads) / mag;
    }

    float measured = (millis() - start) / 1000.0f / samples;
    dt_sample = (measured > 0.008f && measured < 0.012f) ? measured : 0.01f;

    yaw = target = yaw_rate = integral = 0;
    for (uint8_t k = 0; k < 3; k++) h_smooth[k] = 0;
    bump_peak = 0;
    bumped = 0;
    calibrated = 1;
    fails = 0;
    cal_error = 0;
    FIFO_Restart();
    last_sample_ms = last_poll_ms = last_steer_ms = millis();
    return 1;
}

// Horizontal acceleration (gravity removed using 'up'), smoothed. Sets the
// bump flag when it goes over IMU_BUMP_G. One 6-byte read, every poll.
static void Accel_Update(void) {
    uint8_t d[6];
    if (!Read_Regs(0x3B, d, 6)) return;      // a missed sample is harmless here
    float a[3];
    for (uint8_t k = 0; k < 3; k++) a[k] = Word(&d[k * 2]) / ACCEL_SCALE;
    float v = a[0] * up[0] + a[1] * up[1] + a[2] * up[2];
    float mag2 = 0;
    for (uint8_t k = 0; k < 3; k++) {
        h_smooth[k] += IMU_BUMP_SMOOTH * ((a[k] - v * up[k]) - h_smooth[k]);
        mag2 += h_smooth[k] * h_smooth[k];
    }
    float mag = sqrtf(mag2);
    if (mag > bump_peak) bump_peak = mag;
    if (mag > IMU_BUMP_G) bumped = 1;
}

uint8_t IMU_Bumped(void) {
    uint8_t b = bumped;
    bumped = 0;
    return b;
}

float IMU_BumpPeak(void) {
    float p = bump_peak;
    bump_peak = 0;
    return p;
}

uint8_t IMU_CalError(void) { return cal_error; }
float   IMU_CalValue(void) { return cal_value; }

void IMU_Update(void) {
    uint32_t now = millis();

    // Lost: wake again, keep calibration, estimate the turning during the gap
    if (!connected) {
        if (now - last_retry_ms >= RETRY_MS) {
            last_retry_ms = now;
            Wire.end();
            Bus_Setup();
            if (Wake_And_Configure()) {
                float gap = (millis() - last_sample_ms) / 1000.0f;
                if (calibrated && gap < MAX_GAP_S) yaw = Wrap180(yaw + yaw_rate * gap);
                connected = 1;
                fails = 0;
                last_sample_ms = last_poll_ms = millis();
            }
        }
        return;
    }

    if (now - last_poll_ms < POLL_MS) return;
    last_poll_ms = now;

    uint16_t n = FIFO_Samples();
    if (n == 0xFFFF) { Read_Failed(); return; }

    if (n == 0) {
        if (now - last_sample_ms > STALL_MS) connected = 0;   // answers, no data
        return;
    }

    while (n > 0) {
        float r[CHUNK][3];
        uint8_t chunk = n > CHUNK ? CHUNK : n;
        uint8_t got = FIFO_Read(r, chunk);
        for (uint8_t s = 0; s < got; s++) {
            yaw_rate = Yaw_Rate(r[s]);
            if (calibrated) yaw = Wrap180(yaw + yaw_rate * dt_sample);
        }
        // A read cut off partway leaves the FIFO out of step (6-byte frames
        // no longer line up), so start it clean instead of reading garbage.
        if (got != chunk) { FIFO_Restart(); Read_Failed(); return; }
        n -= chunk;
    }
    fails = 0;
    last_sample_ms = now;
    if (calibrated) Accel_Update();

    // Spin brake on / off (with a gap between the two speeds so it doesn't flicker)
    if (calibrated) {
        if (!spinning && fabsf(yaw_rate) > spin_rate) {
            spinning = 1;
        }
        else if (spinning && fabsf(yaw_rate) < spin_clear) {
            spinning = 0;
            integral = 0;
            // Overshot by a lot: the shortest way back to the old target would
            // mean turning round the long way, so keep the heading it stopped at.
            if (fabsf(IMU_HeadingError()) > 90.0f) target = yaw;
        }
    }
}

uint8_t IMU_Spinning(void) { return spinning; }

void IMU_SetSpinBrake(float rate, float clear, float kd)
{
    spin_rate = rate; spin_clear = clear; spin_kd = kd;
}

float   IMU_Yaw(void) { return yaw; }
float   IMU_Target(void) { return target; }
float   IMU_YawRate(void) { return yaw_rate; }
uint8_t IMU_Connected(void) { return connected; }

void IMU_SetTarget(float change) {
    target = Wrap180(yaw + change);
    integral = 0;
}

float IMU_HeadingError(void) {
    return Wrap180(target - yaw);
}

uint8_t IMU_TurnFinished(void) {
    float predicted = Wrap180(IMU_HeadingError() - yaw_rate * IMU_TURN_LEAD_S);
    return fabsf(predicted) < IMU_TURN_TOLERANCE;
}

float IMU_Steer(void) {
    uint32_t now = millis();
    float dt = (now - last_steer_ms) / 1000.0f;
    last_steer_ms = now;
    if (!connected || !calibrated) return 0;

    // Spinning: ignore the heading, only brake the rotation
    if (spinning) {
        float b = IMU_STEER_SIGN * (-spin_kd * yaw_rate);
        if (b > IMU_SPIN_LIMIT)  b = IMU_SPIN_LIMIT;
        if (b < -IMU_SPIN_LIMIT) b = -IMU_SPIN_LIMIT;
        return b;
    }

    float error = IMU_HeadingError();

    // Integral only near the target, and restarted after a pause (e.g. a turn)
    if (dt > 0.2f || fabsf(error) > IMU_TURN_TOLERANCE) {
        integral = 0;
    }
    else if (IMU_STEER_KI > 0) {
        integral += IMU_STEER_KI * error * dt;
        if (integral > IMU_STEER_I_LIMIT)  integral = IMU_STEER_I_LIMIT;
        if (integral < -IMU_STEER_I_LIMIT) integral = -IMU_STEER_I_LIMIT;
    }

    float s = IMU_STEER_SIGN * (IMU_STEER_KP * error - IMU_STEER_KD * yaw_rate + integral);
    if (s > IMU_STEER_LIMIT)  s = IMU_STEER_LIMIT;
    if (s < -IMU_STEER_LIMIT) s = -IMU_STEER_LIMIT;
    return s;
}
