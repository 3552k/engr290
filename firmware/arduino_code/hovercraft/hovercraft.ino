/*
 * ENGR 290 Team 6 hovercraft - Ella's part, Arduino version
 * Front ultrasonic sensor + steering servo + thrust fan, using the Arduino
 * libraries (Servo, Wire, Serial, analogWrite, attachInterrupt, millis/micros).
 * Board: Arduino Nano (ATmega328P, old bootloader). Build with "make arduino",
 * flash with "make upload-arduino", or open this folder in the Arduino IDE.
 *
 * Same behaviour and tuning as the plain-AVR main.c it replaces.
 * IMU functions come from imu.h (Iphi); the driver is in imu.cpp.
 *
 * Behaviour:
 *   WAIT      2 s start delay, fans off, IMU calibrated here
 *   CRUISE    hold heading (servo = 90 + LIFT_COMP_DEG + IMU_Steer()), ping the front sensor
 *   SCAN      wall ahead: cut thrust, sweep the sensor across SCAN_ANGLES,
 *             remember the distance at each angle
 *   TURN      steer toward the angle with the most room; ends when the IMU
 *             says the turn is done, or after TURN_TIMEOUT_MS as a safety
 *   RECENTRE  straighten the servo, then back to CRUISE
 *   STOPPED   fans off (bar found, or time limit reached)
 *
 * Wiring (Controller_connectors_pinout_1_12.pdf, hardware v3.11):
 *   Front ultrasonic  P6   Echo = D2 (PD2, INT0), Trig = D11 (PB3)
 *   Top ultrasonic    P13  Echo = D3 (PD3, INT1), Trig = D13 (PB5, also the LED)
 *   Servo             P9   D9 (PB1), 200 ohm series resistor on the board
 *   Thrust fan        P4   D6 (PD6, PWM). Moved from P3 to test a bad connector.
 *   Lift fan          P17  on/off only. The pinout PDF is unclear whether P17
 *                          is switched by D4 or D7, so both are driven
 *                          together: the fan works on P17 or P18.
 *   (P3 / D5 is not used while the thrust fan is on P4. Held low.)
 *   IMU               P7   SDA = A4, SCL = A5 (board has 3.3 V pull-ups)
 *
 * Timers (used by the Arduino libraries):
 *   Timer0  millis()/micros(), and the thrust fan PWM on D6 (about 977 Hz)
 *   Timer1  Servo library
 *   Timer2  free
 *
 * Assumptions to check on the real craft:
 *   - the front sensor is mounted on the servo and rotates with the thrust fan
 *   - servo 90 = straight ahead, larger angle = RIGHT (found on the craft;
 *     IMU_YAW_SIGN in imu.cpp is set to match)
 */

#include <Servo.h>
#include "imu.h"
#include "types.h"   /* Sonar, State */

/* ------------------------------ tuning ------------------------------ */
/* All of these are starting guesses. Tune them on the real craft.      */

#define WALL_CM           70      /* start a scan when a wall is this close   */
#define WALL_HITS         2       /* readings in a row needed to believe it   */
#define NO_ECHO_CM        400     /* value used when nothing is in range      */
#define TOP_US_ENABLED    0       /* 1 = use the top sensor (P13) to stop at the bar.
                                   * 0 while no working sensor is plugged in: a
                                   * floating echo pin reads as fake "bar" hits. */
#define BAR_CM            50      /* top sensor: something this close = bar   */
#define BAR_HITS          2       /* top readings in a row needed to stop     */

#define SERVO_CENTRE      90
#define SERVO_TRIM        (-7)    /* fan points straight at servo 83: measured 2026-11-25 */
#define LIFT_COMP_DEG     (-6)    /* WAIT + CRUISE: steady servo offset that cancels the
                                   * lift fan's spin. Negative = smaller servo angle.
                                   * -20, then -12, then -6 once the IMU sign was fixed (2026-12-01).
                                   * 0 = off. */
#define SERVO_MIN_ANGLE   20      /* mechanical limits of the mount           */
#define SERVO_MAX_ANGLE   160

#define THRUST_CRUISE     255     /* fan duty, 0-255                          */
#define THRUST_TURN       235
#define LIFT_DUTY         255     /* any value > 0 = fully on (P17 is on/off); 0 = off */

#define PING_PERIOD_MS    60      /* gap between pings (echoes need to die out) */
#define PING_TIMEOUT_MS   40      /* give up on an echo after this long       */
#define TURN_TIMEOUT_MS   3000    /* safety: end a turn even if the IMU never says done */
#define START_DELAY_MS    2000    /* hands clear before the fans start        */
#define RUN_LIMIT_MS      120000UL /* course time limit: 2 minutes            */

#define IMU_ENABLED       1       /* 0 = ignore the IMU: no calibration, no heading
                                   * hold (servo stays at 90 + LIFT_COMP_DEG in
                                   * CRUISE), turns end after NO_IMU_TURN_MS */
#define NO_IMU_TURN_MS    1000    /* turn length without the IMU: tune on the craft */

/* Stuck-at-the-wall backups, CRUISE only (the front sensor is the main check) */
#define BUMP_ENABLED      1       /* 1 = an IMU-detected impact starts a scan.
                                   * Threshold is IMU_BUMP_G in imu.cpp; tune it
                                   * from the "peak" lines on the monitor. */
#define BUMP_IGNORE_MS    500     /* ignore bumps this long after CRUISE starts
                                   * (thrust kicking in jolts the craft)       */
#define CRUISE_MAX_MS     0       /* >0: scan anyway after this long in CRUISE
                                   * without seeing a wall. 0 = off.           */

#define DEBUG_UART        1       /* 1 = print status at 9600 baud            */

/* Angles looked at during a scan, right side first (larger = right). */
static const uint8_t SCAN_ANGLES[] = { 150, 120, 60, 30 };
#define SCAN_COUNT (sizeof(SCAN_ANGLES) / sizeof(SCAN_ANGLES[0]))

/* ------------------------------- pins ------------------------------- */

const uint8_t PIN_FRONT_ECHO = 2;   /* P6  */
const uint8_t PIN_FRONT_TRIG = 11;
const uint8_t PIN_TOP_ECHO   = 3;   /* P13 */
const uint8_t PIN_TOP_TRIG   = 13;
const uint8_t PIN_SERVO      = 9;   /* P9  */
const uint8_t PIN_THRUST     = 6;   /* P4 (was P3 = D5) */
const uint8_t PIN_LIFT_A     = 4;   /* P17 or P18 */
const uint8_t PIN_LIFT_B     = 7;
const uint8_t PIN_UNUSED     = 5;   /* P3, not used for now: held low */

/* ------------------------------- debug ------------------------------ */

#if DEBUG_UART
#define LOG(x) Serial.print(x)
#else
#define LOG(x) do { } while (0)
#endif

/* ------------------------------- fans ------------------------------- */

static void fans_init()
{
    const uint8_t pins[] = { PIN_THRUST, PIN_LIFT_A, PIN_LIFT_B, PIN_UNUSED };
    for (uint8_t p : pins) {
        digitalWrite(p, LOW);
        pinMode(p, OUTPUT);
    }
}

/* Thrust fan on P4 (D6). 0 = pin held low (fully off). */
static void thrust_set(uint8_t duty)
{
    analogWrite(PIN_THRUST, duty);
}

/* Lift fan on P17 (or P18): D4 and D7 together. On/off only. */
static void lift_set(uint8_t duty)
{
    digitalWrite(PIN_LIFT_A, duty ? HIGH : LOW);
    digitalWrite(PIN_LIFT_B, duty ? HIGH : LOW);
}

/* ------------------------------- servo ------------------------------ */

static Servo   steering;
static uint8_t g_servo_angle = SERVO_CENTRE;

/* writeMicroseconds, not write(): keeps the exact pulse the trim was
 * measured with (Servo.write would use a different degrees-to-us scale). */
static void servo_write(int16_t angle)
{
    if (angle < SERVO_MIN_ANGLE) angle = SERVO_MIN_ANGLE;
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    g_servo_angle = (uint8_t)angle;
    /* HS-311: about 10 us per degree, 1500 us = centre; trim so 90 = straight */
    steering.writeMicroseconds(600 + (angle + SERVO_TRIM) * 10);
}

static void servo_init()
{
    servo_write(SERVO_CENTRE + LIFT_COMP_DEG);   /* set the pulse first, at the WAIT angle: no jump at power-up */
    steering.attach(PIN_SERVO, 500, 2500);
}

/* Time the servo needs to travel between two angles (HS-311 is roughly
 * 3 ms per degree; a margin is added so the sensor is still when we ping). */
static uint16_t servo_travel_ms(uint8_t from, uint8_t to)
{
    uint8_t delta = (from > to) ? (uint8_t)(from - to) : (uint8_t)(to - from);
    return (uint16_t)(150 + (uint16_t)delta * 4);
}

/* ---------------------------- ultrasonic ---------------------------- */
/* Non-blocking: the echo pulse is timed by a pin-change interrupt, so the
 * main loop (and the IMU heading hold) keeps running while we wait.      */

static Sonar g_front = { PIN_FRONT_TRIG, PIN_FRONT_ECHO, 0, 0, false, false, 0 };
static Sonar g_top   = { PIN_TOP_TRIG,   PIN_TOP_ECHO,   0, 0, false, false, 0 };

/* Echo pin changed: rising edge starts the stopwatch, falling edge stops it. */
static inline void sonar_edge(Sonar& s)
{
    uint32_t now = micros();
    if (digitalRead(s.echo)) {
        s.rise_us = now;
    }
    else {
        s.width_us = now - s.rise_us;
        s.done = true;
    }
}

static void front_echo_isr() { sonar_edge(g_front); }
#if TOP_US_ENABLED
static void top_echo_isr()   { sonar_edge(g_top); }
#endif

static void us_init()
{
    pinMode(PIN_FRONT_TRIG, OUTPUT);
    digitalWrite(PIN_FRONT_TRIG, LOW);
    pinMode(PIN_FRONT_ECHO, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_FRONT_ECHO), front_echo_isr, CHANGE);

#if TOP_US_ENABLED
    pinMode(PIN_TOP_TRIG, OUTPUT);
    digitalWrite(PIN_TOP_TRIG, LOW);
    pinMode(PIN_TOP_ECHO, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_TOP_ECHO), top_echo_isr, CHANGE);
#endif
}

/* Only one sensor pings at a time, so one can't hear the other's echo. */
static bool us_line_quiet()
{
    if (g_front.waiting || g_top.waiting) return false;
    if (digitalRead(PIN_FRONT_ECHO)) return false;
    if (TOP_US_ENABLED && digitalRead(PIN_TOP_ECHO)) return false;
    return true;
}

/* Throw away any front ping in progress (used after the servo moves). */
static void us_restart()
{
    g_front.waiting = false;
    g_front.sent_ms = millis();
}

/*
 * Call this every pass of the main loop. It sends pings on its own schedule.
 * Returns true and fills cm when a new distance is ready.
 */
static bool sonar_update(Sonar& s, uint16_t& cm)
{
    uint32_t now = millis();

    if (!s.waiting) {
        /* wait for the gap, and never ping while an echo line is still high */
        if (now - s.sent_ms >= PING_PERIOD_MS && us_line_quiet()) {
            noInterrupts();
            s.done = false;
            interrupts();
            digitalWrite(s.trig, HIGH);
            delayMicroseconds(10);
            digitalWrite(s.trig, LOW);
            s.sent_ms = now;
            s.waiting = true;
        }
        return false;
    }

    noInterrupts();
    bool     done  = s.done;
    uint32_t width = s.width_us;
    s.done = false;
    interrupts();

    if (done) {
        s.waiting = false;
        uint16_t d = (uint16_t)(width / 58UL);   /* 58 us per cm, there and back */
        cm = (d == 0 || d > NO_ECHO_CM) ? NO_ECHO_CM : d;
        return true;
    }

    if (now - s.sent_ms >= PING_TIMEOUT_MS) {
        s.waiting = false;
        cm = NO_ECHO_CM;                          /* nothing came back */
        return true;
    }
    return false;
}

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c)
{
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

/* ------------------- hooks for the rest of the team ------------------ */

/* Top sensor (P13) looks up. Pings on its own schedule, taking turns with
 * the front sensor. Returns true once BAR_HITS readings in a row are closer
 * than BAR_CM. Called every pass of control_step() except in WAIT. */
static uint8_t g_bar_hits = 0;

static bool bar_detected()
{
    uint16_t cm;
    if (!TOP_US_ENABLED) {
        return false;
    }
    if (sonar_update(g_top, cm)) {
        if (cm < BAR_CM) {
            if (g_bar_hits < 255) g_bar_hits++;
            LOG(F("top ")); LOG(cm); LOG(F("\r\n"));
        }
        else {
            g_bar_hits = 0;
        }
    }
    return g_bar_hits >= BAR_HITS;
}

/* Keep an angle difference in -180..+180. */
static float wrap180(float a)
{
    while (a > 180.0f)  a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

/* Servo angle that holds the IMU's target heading. LIFT_COMP_DEG is a
 * fixed offset for the lift fan's torque, so the IMU only corrects what is left. */
static int16_t heading_hold_angle()
{
    float steer = IMU_ENABLED ? IMU_Steer() : 0.0f;
    return (int16_t)lroundf((float)(SERVO_CENTRE + LIFT_COMP_DEG) + steer);   /* servo_write clamps */
}

/* --------------------------- state machine --------------------------- */

static State   g_state = ST_WAIT;
static uint32_t g_state_start_ms = 0;
static uint16_t g_state_wait_ms = 0;      /* servo settling time for this state */

static uint8_t  g_wall_hits = 0;
static uint8_t  g_scan_index = 0;
static uint8_t  g_scan_samples = 0;
static uint16_t g_scan_sample[3];
static uint16_t g_scan_cm[SCAN_COUNT];
static uint8_t  g_turn_angle = SERVO_CENTRE;
static float    g_scan_yaw = 0.0f;        /* heading when the scan started */
static bool     g_imu_ready = false;
static bool     g_spin_logged = false;   /* "SPIN brake" printed once per spin */
static uint32_t g_peak_log_ms = 0;        /* last "peak" line printed */

static void enter(State state)
{
    g_state = state;
    g_state_start_ms = millis();
    if (state == ST_CRUISE) {
        LOG(F("CRUISE\r\n"));
    }
}

/* Point the servo somewhere and note how long it needs to get there. */
static void aim(uint8_t angle)
{
    g_state_wait_ms = servo_travel_ms(g_servo_angle, angle);
    servo_write(angle);
    us_restart();
}

static void stop_everything(const __FlashStringHelper* why)
{
    thrust_set(0);
    lift_set(0);
    servo_write(SERVO_CENTRE);
    LOG(F("STOP ")); LOG(why); LOG(F("\r\n"));
    enter(ST_STOPPED);
}

static void start_scan(const __FlashStringHelper* why)
{
    LOG(F("SCAN (")); LOG(why); LOG(F(")\r\n"));
    thrust_set(0);
    g_scan_yaw = IMU_Yaw();               /* scan angles are measured from here */
    g_scan_index = 0;
    g_scan_samples = 0;
    aim(SCAN_ANGLES[0]);
    enter(ST_SCAN);
}

static void finish_scan()
{
    uint8_t best = 0;
    for (uint8_t i = 1; i < SCAN_COUNT; i++) {
        if (g_scan_cm[i] > g_scan_cm[best]) {
            best = i;
        }
    }
    g_turn_angle = SCAN_ANGLES[best];
    LOG(F("TURN to ")); LOG(g_turn_angle); LOG(F("\r\n"));
    /* Turn by (chosen - 90), measured from the heading at the start of the
     * scan. With thrust off the craft can drift round during the scan, so
     * subtract whatever it already rotated. */
    IMU_SetTarget(wrap180((float)g_turn_angle - (float)SERVO_CENTRE
        + g_scan_yaw - IMU_Yaw()));
    aim(g_turn_angle);
    thrust_set(THRUST_TURN);
    enter(ST_TURN);
}

static void control_step()
{
    uint32_t now = millis();
    uint32_t in_state = now - g_state_start_ms;
    uint16_t cm;

    if (g_state == ST_STOPPED) {
        return;
    }
    if (now >= RUN_LIMIT_MS) {
        stop_everything(F("time limit"));
        return;
    }
    if (g_state != ST_WAIT && bar_detected()) {
        stop_everything(F("bar"));
        return;
    }

    switch (g_state) {
    case ST_WAIT:
        servo_write(SERVO_CENTRE + LIFT_COMP_DEG);   /* same angle as CRUISE, so it starts already compensating */
        if (IMU_ENABLED && !g_imu_ready) {
            /* craft is still and fans are off: calibrate now (~2 s) */
            g_imu_ready = IMU_Calibrate();
            if (!g_imu_ready) {
                LOG(F("IMU calibrate failed (error "));
                LOG(IMU_CalError()); LOG(F(", value ")); LOG(IMU_CalValue());
                LOG(F("), retrying\r\n"));
            }
            else {
                LOG(F("IMU calibrated\r\n"));
                enter(ST_WAIT);           /* start delay counts from here */
            }
            break;
        }
        if (in_state >= START_DELAY_MS) {
            lift_set(LIFT_DUTY);
            thrust_set(THRUST_CRUISE);
            g_wall_hits = 0;
            us_restart();
            enter(ST_CRUISE);
        }
        break;

    case ST_CRUISE:
        servo_write(heading_hold_angle());
        if (IMU_ENABLED && IMU_Spinning()) {
            /* braking a spin: the front sensor points everywhere, so ignore it */
            if (!g_spin_logged) { LOG(F("SPIN brake\r\n")); g_spin_logged = true; }
            g_wall_hits = 0;
            us_restart();
            IMU_Bumped();                 /* throw away bumps from the spin */
            break;
        }
        g_spin_logged = false;
        if (sonar_update(g_front, cm)) {
            LOG(F("front ")); LOG(cm); LOG(F("\r\n"));
            if (cm == NO_ECHO_CM) {
                /* No echo. Right after a close reading this usually means the
                 * wall is too close or at an angle that bounces the ping away,
                 * so count it. Otherwise ignore it: one dropout must not wipe
                 * out a real close reading (35, 400, 33 used to never trigger). */
                if (g_wall_hits > 0 && g_wall_hits < 255) g_wall_hits++;
            }
            else if (cm < WALL_CM) {
                if (g_wall_hits < 255) g_wall_hits++;
            }
            else {
                g_wall_hits = 0;
            }
            if (g_wall_hits >= WALL_HITS) {
                start_scan(F("wall"));
                break;
            }
        }
        if (BUMP_ENABLED && IMU_ENABLED) {
            /* read every pass, so bumps during the ignore window are thrown away */
            bool bumped = IMU_Bumped();
            if (now - g_peak_log_ms >= 1000) {
                g_peak_log_ms = now;
                LOG(F("peak ")); LOG(IMU_BumpPeak()); LOG(F(" g\r\n"));
            }
            if (bumped && in_state >= BUMP_IGNORE_MS) {
                start_scan(F("bump"));
                break;
            }
        }
        if (CRUISE_MAX_MS > 0 && in_state >= CRUISE_MAX_MS) {
            start_scan(F("cruise timeout"));
        }
        break;

    case ST_SCAN:
        if (IMU_ENABLED && IMU_Spinning()) {
            /* thrust is off in SCAN, so nothing can stop a spin here */
            LOG(F("SCAN stopped: spinning\r\n"));
            thrust_set(THRUST_CRUISE);
            g_wall_hits = 0;
            us_restart();
            enter(ST_CRUISE);
            break;
        }
        if (in_state < g_state_wait_ms) {
            us_restart();                 /* servo still moving: no pings yet */
            break;
        }
        if (sonar_update(g_front, cm)) {
            g_scan_sample[g_scan_samples++] = cm;
            if (g_scan_samples == 3) {
                g_scan_cm[g_scan_index] =
                    median3(g_scan_sample[0], g_scan_sample[1], g_scan_sample[2]);
                LOG(F("scan ")); LOG(SCAN_ANGLES[g_scan_index]);
                LOG(F(" = ")); LOG(g_scan_cm[g_scan_index]); LOG(F("\r\n"));
                g_scan_index++;
                g_scan_samples = 0;
                if (g_scan_index < SCAN_COUNT) {
                    aim(SCAN_ANGLES[g_scan_index]);
                    enter(ST_SCAN);
                }
                else {
                    finish_scan();
                }
            }
        }
        break;

    case ST_TURN:
        if ((IMU_ENABLED ? IMU_TurnFinished() : in_state >= NO_IMU_TURN_MS)
            || in_state >= TURN_TIMEOUT_MS) {
            if (in_state >= TURN_TIMEOUT_MS) {
                LOG(F("turn timeout\r\n"));
            }
            aim(SERVO_CENTRE);
            enter(ST_RECENTRE);
        }
        break;

    case ST_RECENTRE:
        servo_write(heading_hold_angle());   /* brakes a spin right after the turn */
        if (in_state >= g_state_wait_ms) {
            thrust_set(THRUST_CRUISE);
            g_wall_hits = 0;
            us_restart();
            enter(ST_CRUISE);
        }
        break;

    default:
        break;
    }
}

/* -------------------------------- main ------------------------------- */

/* Print why the board (re)started. "BROWNOUT" means the supply voltage
 * dipped, e.g. when the fans or servo start. */
static void report_reset_cause(uint8_t cause)
{
    LOG(F("reset:"));
    if (cause & _BV(PORF))  LOG(F(" power-on"));
    if (cause & _BV(EXTRF)) LOG(F(" reset-pin"));
    if (cause & _BV(BORF))  LOG(F(" BROWNOUT"));
    if (cause & _BV(WDRF))  LOG(F(" watchdog"));
    if (!cause)             LOG(F(" unknown"));
    LOG(F("\r\n"));
}

void setup()
{
    uint8_t cause = MCUSR;                /* read before anything else */
    MCUSR = 0;

    fans_init();                          /* fans off first thing */
    servo_init();
    us_init();
#if DEBUG_UART
    Serial.begin(9600);
#endif
    report_reset_cause(cause);
    LOG(F("ready\r\n"));
    if (!IMU_ENABLED) {
        LOG(F("IMU disabled\r\n"));
    }
    else if (!IMU_Init()) {
        LOG(F("IMU not found\r\n"));
    }
    enter(ST_WAIT);
}

void loop()
{
    if (IMU_ENABLED) IMU_Update();
    control_step();
}
