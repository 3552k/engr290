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
 *   CRUISE    drive the locked heading (servo = 90 + LIFT_COMP_DEG + IMU_Steer())
 *             until the front sensor sees a wall closer than WALL_CM. Front
 *             readings only count once CRUISE_SETTLE_MS has passed and while the
 *             servo (which carries the sensor) is within SENSOR_TRUST_DEG of straight
 *   SCAN      wall ahead: cut thrust and lift, sweep the sensor across SCAN_ANGLES,
 *             remember the distance at each angle
 *   TURN      lock a new heading 90 deg (180 for a LEFT U-turn, LEFT_UTURN_180)
 *             to the side the fixed plan says
 *             (UTURN_PLAN_RIGHT_FIRST: right, left, right...; the scan is not used) and
 *             turn to it (servo hard over), ignoring the front sensor, until the
 *             IMU says the turn is done, or after TURN_TIMEOUT_MS as a safety
 *   RECENTRE  straighten the servo, then back to CRUISE
 *   HALT      second half of a U-turn: after the first 90 deg turn the craft
 *             crosses the gap until the wall ahead is CROSS_WALL_CM away (or
 *             CROSS_MAX_MS has passed), stops for HALT_MS, then turns another
 *             90 deg the SAME way without scanning: 180 deg in total
 *
 * Headings are always a multiple of 90 deg from the power-up heading (the
 * course is a serpentine of straight lanes), so IMU errors don't add up from
 * turn to turn. A U-turn at the end of a lane is two 90 deg turns: lane end ->
 * SCAN -> 90 -> cross the gap -> HALT -> 90 the same way -> down the next lane.
 *   BAR_STOP  bar overhead: fans off for BAR_STOP_MS, then back to CRUISE. Only
 *             happens once: the top sensor is switched off after it
 *   STOPPED   fans off (time limit reached)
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
 *   - the craft is placed lined up with the first lane: that is heading 0
 *   - the front sensor is low enough to see the 15 cm course walls
 */

#include <Servo.h>
#include "imu.h"
#include "types.h"   /* Sonar, State */

/* ------------------------------ tuning ------------------------------ */
/* All of these are starting guesses. Tune them on the real craft.      */

#define WALL_CM           60      /* start a scan when a wall is this close. Lanes are
                                   * 50-55 cm wide: stop about half a lane from the end
                                   * wall so a 90 deg turn lines up with the gap. Raise
                                   * it if the craft glides into the wall.       */
#define WALL_CM_DOWNHILL_FIRST 90 /* the FIRST downhill lane (after U-turn 1) only:
                                   * FULL STOP here, lift AND thrust cut on the first
                                   * reading under it (no gliding on the slope).  */
#define WALL_CM_LAST_LANE 20      /* the 2nd downhill (last lane): no early stop, it
                                   * looks for the exit instead. Only this emergency
                                   * limit, then it turns left into the exit anyway. */
#define UTURN_PLAN_RIGHT_FIRST 1  /* U-turn sides are fixed, not chosen by the scan:
                                   * 1 = right, left, right, left...  0 = left first.
                                   * The scan still runs and prints, but its result
                                   * is not used.                               */
#define CROSS_WALL_CM_FIRST 60    /* the crossing of U-turn 1 (after the first uphill) */
#define CROSS_WALL_CM     35      /* crossing the gap after the first 90 deg turn: stop
                                   * this close to the wall ahead, then turn again */
#define CROSS_MAX_MS      3000    /* crossing: turn again after this long even if the
                                   * wall was never seen (so it can't get stuck there) */
#define HALT_MS           500     /* fans off this long before the second 90 deg turn,
                                   * so the craft stops gliding                  */
#define CROSS_SETTLE_MS   150     /* crossing: shorter settle time, the gap is short */
#define CROSS_HITS        1       /* crossing: one close reading (or no echo) is enough */
#define CRUISE_SETTLE_MS  400     /* CRUISE: ignore the front sensor this long after
                                   * a turn (the craft is still swinging round)  */
#define SENSOR_TRUST_DEG  15      /* CRUISE: front readings count normally while the servo
                                   * is within this of straight (the sensor turns with
                                   * it, and a turned sensor can see a side wall) */
#define LOOK_TRUST_DEG    10      /* From the 2nd U-turn on (after the left 180): front
                                   * readings only count while the SENSOR points within
                                   * this of the lane = craft heading error + servo angle.
                                   * Stops side walls looking like the end wall right after
                                   * the 180. The 1st lane and U-turn keep the servo-only
                                   * check above (that version is the one that worked). */
#define LOOK_TRUST_DOWNHILL 20    /* downhill lanes (heading 180): allow more. The heading
                                   * hold works hard there, and side walls are already
                                   * caught by the closing check (CLOSING_DROP_CM). */
#define LOOK_CLOSE_CM     15      /* ...a reading this short still counts within      */
#define LOOK_CLOSE_MAX_DEG 25     /* ...this many degrees                              */
#define TURNED_CLOSE_CM   25      /* CRUISE: with the servo turned further than that, a
                                   * reading still counts if it is this short: something
                                   * is right in front, stop before hitting it   */
#define WALL_HITS         2       /* readings in a row needed to believe it   */
#define CLOSING_DROP_CM   6       /* lanes: a reading under the wall limit only counts if
                                   * the distance dropped at least this much over the
                                   * last CLOSING_WINDOW_MS. The end wall gets closer as
                                   * the craft drives at it; a side wall seen at an angle
                                   * stays about the same, so it is ignored.     */
#define CLOSING_WINDOW_MS 1000    /* compare with a reading at most this old...      */
#define CLOSING_MIN_SPAN_MS 200   /* ...and at least this old (a shorter span is too
                                   * little movement to tell). None found = can't tell
                                   * = the reading counts.                       */
#define CLOSING_SKIP_CM   20      /* ...except readings this short: right in front, stop
                                   * anyway (also covers being pinned against the wall) */
/* Last lane (the 2nd downhill, after U-turn 3): look left for the exit opening */
#define PEEK_START_MS     500     /* start peeking this long into the lane        */
#define PEEK_INTERVAL_MS  700     /* cruise this long between peeks               */
#define PEEK_SERVO        40      /* servo angle for a peek: ~47 deg left of straight */
#define OPENING_CM        100     /* peek reading over this (or no echo) = opening. The
                                   * side wall reads ~35 cm at that angle.       */
#define EXIT_WALL_CM      30      /* after turning into the exit: stop this close to a wall */
#define EXIT_DRIVE_MS     3000    /* ...or after driving this long: run finished  */
#define LANE_MIN_MS_DOWNHILL 0    /* same on the downhill lanes (heading 180): OFF. The
                                   * craft is fast there and reached the wall before
                                   * the timer ran out (2026-12-08).             */
#define DH_SPIN_RATE      35.0f   /* first downhill, lane start: spin brake from this
                                   * deg/s (normally 90) so the slope's swing is      */
#define DH_SPIN_CLEAR     12.0f   /* countered as it starts; off again under this,   */
#define DH_SPIN_KD        0.9f    /* this much harder (normally 0.5 servo deg per deg/s) */
#define DH_SPIN_MS        2000    /* for this long after the turn down the lane      */
#define VERIFY_CM_DOWNHILL 110    /* first downhill: same straight-ahead check as the 2nd
                                   * uphill (the stop starts at 90 and it slides)  */
#define LANE_MIN_MS_LANE3 2500    /* 2nd uphill (after the left 180): it starts near its
                                   * right wall, and can't reach the end wall this soon */
#define VERIFY_CM         80      /* 2nd uphill: on a wall stop, look straight down the
                                   * lane; both readings under this = real end wall,
                                   * else it was the side wall: carry on (2026-12-08) */
#define LANE_MIN_MS       1200    /* after a U-turn (and at the start) the craft is at the
                                   * start of a 235 cm lane: it cannot be at the end wall
                                   * yet, so ignore the front sensor this long. Lower it if
                                   * the craft is fast enough to reach the wall sooner. */
#define HIST_SIZE         16      /* readings remembered for the closing check (~1 s) */
#define NO_ECHO_CM        400     /* value used when nothing is in range      */
#define TOP_US_ENABLED    0       /* 1 = use the top sensor (P13) to stop at the bar.
                                   * 0 while no working sensor is plugged in: a
                                   * floating echo pin reads as fake "bar" hits. */
#define BAR_CM            50      /* top sensor: something this close = bar   */
#define BAR_HITS          2       /* top readings in a row needed to stop     */
#define BAR_STOP_MS       2000    /* bar: fans off for this long, then carry on */

#define SERVO_CENTRE      90
#define SERVO_TRIM        (-7)    /* fan points straight at servo 83: measured 2026-11-25 */
#define LIFT_COMP_DEG     (-3)    /* WAIT + CRUISE: steady servo offset that cancels the
                                   * lift fan's spin. Negative = smaller servo angle (= left).
                                   * -20, then -12, then -6 once the IMU sign was fixed (2026-12-01),
                                   * then -3: -6 steered too far left (2026-12-06).
                                   * 0 = off. */
#define SERVO_MIN_ANGLE   20      /* mechanical limits of the mount           */
#define SERVO_MAX_ANGLE   160

#define THRUST_CRUISE     255     /* fan duty, 0-255                          */
#define THRUST_TURN       215     /* LEFT turn (the one-piece 180): below full so it
                                   * does not overshoot. 255 overshot, 190 too soft (2026-12-08). */
#define THRUST_TURN_RIGHT 255     /* RIGHT 90 deg turn: full power */
#define LIFT_DUTY         255     /* any value > 0 = fully on (P17 is on/off); 0 = off.
                                   * Off only during SCAN (and WAIT / STOPPED). */

#define PING_PERIOD_MS    60      /* gap between pings (echoes need to die out) */
#define PING_TIMEOUT_MS   40      /* give up on an echo after this long       */
#define TURN_TIMEOUT_MS   4000    /* safety: end a turn even if the IMU never says done */
#define LEFT_UTURN_180    1       /* 1 = a LEFT U-turn is one straight 180 deg turn (no
                                   * gap crossing: it got stuck on the wall there).
                                   * 0 = 90, cross, 90 like the right U-turns.   */
#define TURN_180_TIMEOUT_MS 7000  /* safety timeout for the one-piece 180       */
#define TURN2_SERVO_RIGHT 100     /* 2nd 90 of a right U-turn (turning DOWN the downhill
                                   * lane): gentler, it overturned ~90 deg at 130/255 */
#define THRUST_TURN2_RIGHT 130
#define TURN2_EARLY_DEG   45      /* soft turn ends this far short of south: the slope
                                   * swings the tail the rest of the way          */
#define TURN_SERVO_RIGHT  130     /* servo angle while turning right / left     */
#define TURN_SERVO_LEFT   35      /* 30 turned left too much (2026-12-07) */
#define START_DELAY_MS    2000    /* hands clear before the fans start        */
#define RUN_LIMIT_MS      120000UL /* course time limit: 2 minutes            */

#define IMU_ENABLED       1       /* 0 = ignore the IMU: no calibration, no heading
                                   * hold (servo stays at 90 + LIFT_COMP_DEG in
                                   * CRUISE), turns end after NO_IMU_TURN_MS */
#define NO_IMU_TURN_MS    1000    /* turn length without the IMU: tune on the craft */

/* Stuck-at-the-wall backups, CRUISE only (the front sensor is the main check) */
#define BUMP_ENABLED      0       /* 1 = an IMU-detected impact starts a scan.
                                   * Off: in 50 cm lanes the craft scrapes the side
                                   * walls, and each scrape would start a scan.
                                   * Threshold is IMU_BUMP_G in imu.cpp; tune it
                                   * from the "peak" lines on the monitor. */
#define BUMP_IGNORE_MS    500     /* ignore bumps this long after CRUISE starts
                                   * (thrust kicking in jolts the craft)       */
#define CRUISE_MAX_MS    0       /* >0: scan anyway after this long in CRUISE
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
static bool    g_bar_done = false;        /* bar found once: top sensor off for the rest of the run */

static bool bar_detected()
{
    uint16_t cm;
    if (!TOP_US_ENABLED || g_bar_done) {
        return false;                     /* no more top pings: the front sensor gets every slot */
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

/* Locked heading in degrees, -180..+180 (0 = power-up heading). */
static float heading_deg(uint8_t h)
{
    return wrap180((float)h * 90.0f);
}

/* Point the IMU heading hold at heading h (0..3). */
static void lock_heading(uint8_t h)
{
    IMU_SetTarget(wrap180(heading_deg(h) - IMU_Yaw()));
}

/* --------------------------- state machine --------------------------- */

static State   g_state = ST_WAIT;
static uint32_t g_state_start_ms = 0;
static uint16_t g_state_wait_ms = 0;      /* servo settling time for this state */

static uint8_t  g_wall_hits = 0;
static uint16_t g_hist_cm[HIST_SIZE];     /* recent trusted front readings (closing check) */
static uint32_t g_hist_ms[HIST_SIZE];
static uint32_t g_lane_start_ms = 0;      /* when the current lane began (LANE_MIN_MS) */
static bool     g_wall_confirmed = false; /* end wall already seen closing: stop re-checking */
static uint8_t  g_hist_n = 0;             /* how many are stored */
static uint8_t  g_hist_next = 0;          /* where the next one goes */
static uint8_t  g_scan_index = 0;
static uint8_t  g_scan_samples = 0;
static uint16_t g_scan_sample[3];
static uint16_t g_scan_cm[SCAN_COUNT];
static uint8_t  g_turn_angle = SERVO_CENTRE;
static uint8_t  g_heading = 0;           /* locked heading: 0..3 = 0, 90, 180, 270 deg
                                           * from the power-up heading (+ = right) */
static bool     g_was_spinning = false;
static bool     g_crossing = false;       /* CRUISE between the two halves of a U-turn */
static bool     g_exiting = false;        /* turned into the exit: drive out, then stop */
static uint32_t g_last_peek_ms = 0;       /* when the last peek ended */
static uint8_t  g_peek_n = 0;             /* readings taken in this peek */
static uint16_t g_peek_cm[2];
static bool     g_turn_right = false;     /* side of the U-turn in progress */
static uint8_t  g_uturn_count = 0;        /* U-turns started so far */
static bool     g_imu_ready = false;
static bool     g_spin_logged = false;   /* "SPIN brake" printed once per spin */
static uint32_t g_peak_log_ms = 0;        /* last "peak" line printed */

static void enter(State state)
{
    g_state = state;
    g_state_start_ms = millis();
    if (state == ST_CRUISE) {
        g_hist_n = 0;                     /* closing check starts fresh */
        g_wall_confirmed = false;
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
    lift_set(0);                          /* craft settles on its skirt: stops it gliding into the wall */
    g_crossing = false;
    g_scan_index = 0;
    g_scan_samples = 0;
    aim(SCAN_ANGLES[0]);
    enter(ST_SCAN);
}

/* Lock a new heading 90 deg to one side and turn to it, servo hard over. */
static uint16_t g_turn_timeout_ms = TURN_TIMEOUT_MS;   /* for the turn in progress */
static bool     g_turn_soft = false;     /* turn in progress is the soft 2nd 90 */
static bool     g_second_half = false;   /* the next start_turn is a U-turn's 2nd 90 */

/* Lock a new heading quarters x 90 deg to one side (1 = 90, 2 = 180) and turn
 * to it, servo hard over. */
static void start_turn(bool right, uint8_t quarters)
{
    g_heading = (uint8_t)((g_heading + (right ? quarters : 4 - quarters)) & 3);
    g_turn_timeout_ms = (quarters == 2) ? TURN_180_TIMEOUT_MS : TURN_TIMEOUT_MS;
    lock_heading(g_heading);
    bool soft = right && g_second_half;   /* turning down the downhill lane */
    g_second_half = false;
    g_turn_soft = soft;
    g_turn_angle = soft ? TURN2_SERVO_RIGHT : right ? TURN_SERVO_RIGHT : TURN_SERVO_LEFT;
    LOG(F("TURN ")); LOG(quarters == 2 ? F("180 ") : soft ? F("(soft) ") : F(""));
    LOG(right ? F("right") : F("left"));
    LOG(F(" to heading ")); LOG(heading_deg(g_heading));
    LOG(F(", yaw ")); LOG(IMU_Yaw()); LOG(F("\r\n"));
    aim(g_turn_angle);
    lift_set(LIFT_DUTY);                  /* back up for the turn */
    thrust_set(soft ? THRUST_TURN2_RIGHT : right ? THRUST_TURN_RIGHT : THRUST_TURN);
    enter(ST_TURN);
}

/* Crossing done: fans off for a moment, then the second 90 deg turn. */
static void start_halt(const __FlashStringHelper* why)
{
    LOG(F("HALT (")); LOG(why); LOG(F(")\r\n"));
    thrust_set(0);
    lift_set(0);
    g_crossing = false;
    enter(ST_HALT);
}

/* The 2nd uphill lane: after U-turn 2 (the left 180), not crossing. */
static bool lane3()
{
    return g_heading == 0 && g_uturn_count == 2 && !g_crossing;
}

/* The first downhill lane: after U-turn 1, not crossing. */
static bool downhill1()
{
    return g_heading == 2 && g_uturn_count == 1 && !g_crossing;
}

static bool     g_dh_spin_on = false;     /* sensitive spin brake active */
static uint32_t g_dh_spin_ms = 0;

static uint8_t  g_verify_n = 0;
static uint16_t g_verify_cm[2];

/* 2nd uphill wall stop: fans off, sensor straight down the LANE (servo
 * offset by the craft's heading error), 2 readings decide (ST_VERIFY). */
static void start_verify()
{
    thrust_set(0);
    lift_set(0);
    int16_t err = IMU_ENABLED ? (int16_t)lroundf(IMU_HeadingError()) : 0;
    int16_t a = SERVO_CENTRE + LIFT_COMP_DEG + err;   /* look = off - err = 0 */
    a = constrain(a, 20, 160);
    LOG(F("VERIFY straight, servo ")); LOG(a); LOG(F("\r\n"));
    g_verify_n = 0;
    aim((uint8_t)a);
    enter(ST_VERIFY);
}

/* The last lane: 2nd downhill (heading 180, after U-turn 3), not yet exiting. */
static bool exit_lane()
{
    return g_heading == 2 && g_uturn_count >= 3 && !g_crossing && !g_exiting;
}

/* Turn left 90 into the exit, then drive out (CRUISE with g_exiting). */
static void start_exit(const __FlashStringHelper* why)
{
    LOG(F("EXIT (")); LOG(why); LOG(F(")\r\n"));
    g_exiting = true;
    start_turn(false, 1);
}

/* Last lane: thrust off, point the sensor left, take 2 readings (ST_PEEK). */
static void start_peek()
{
    LOG(F("PEEK left\r\n"));
    thrust_set(0);                        /* the fan swings left with the sensor */
    g_peek_n = 0;
    aim(PEEK_SERVO);
    enter(ST_PEEK);
}

static void finish_scan()
{
    /* The scan readings are only printed. The side comes from the fixed plan:
     * the course always alternates, so right, left, right... (or left first).
     * The new heading is locked 90 deg that way, on the lane grid. */
    uint16_t right_cm = 0, left_cm = 0;
    for (uint8_t i = 0; i < SCAN_COUNT; i++) {
        if (SCAN_ANGLES[i] > SERVO_CENTRE) {
            if (g_scan_cm[i] > right_cm) right_cm = g_scan_cm[i];
        }
        else {
            if (g_scan_cm[i] > left_cm) left_cm = g_scan_cm[i];
        }
    }
    bool right = ((g_uturn_count & 1) == 0) == (UTURN_PLAN_RIGHT_FIRST != 0);
    g_uturn_count++;
    LOG(F("scan: R ")); LOG(right_cm); LOG(F(" / L ")); LOG(left_cm);
    LOG(F(" (not used), U-turn ")); LOG(g_uturn_count);
    LOG(right ? F(": right\r\n") : F(": left\r\n"));
    g_turn_right = right;
    if (!right && LEFT_UTURN_180) {
        start_turn(false, 2);             /* whole U-turn in one go: no crossing */
    }
    else {
        start_turn(right, 1);
        g_crossing = true;                /* first half: next comes the gap crossing */
    }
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
    if (g_state != ST_WAIT && g_state != ST_BAR_STOP && bar_detected()) {
        LOG(F("BAR: stopping for ")); LOG(BAR_STOP_MS); LOG(F(" ms\r\n"));
        thrust_set(0);
        lift_set(0);
        g_bar_done = true;                /* job done: top sensor off from now on */
        g_top.waiting = false;            /* a ping left pending would block the front sensor */
        enter(ST_BAR_STOP);
        return;
    }

    /* When the spin brake lets go after a big overshoot, the IMU driver sets its
     * target to wherever the craft stopped. Put the lock back on the PLANNED
     * heading: the course is fixed, so an overshoot must be steered back, not
     * adopted (snapping to the nearest 90 sent it down the wrong way). */
    if (IMU_ENABLED) {
        bool spinning = IMU_Spinning();
        if (g_was_spinning && !spinning
            && fabsf(wrap180(IMU_Target() - heading_deg(g_heading))) > 1.0f) {
            lock_heading(g_heading);
            LOG(F("heading re-locked to ")); LOG(heading_deg(g_heading)); LOG(F("\r\n"));
        }
        g_was_spinning = spinning;
    }

    if (g_dh_spin_on && now - g_dh_spin_ms >= DH_SPIN_MS) {
        IMU_SetSpinBrake(90.0f, 25.0f, 0.5f);   /* back to normal */
        g_dh_spin_on = false;
        LOG(F("downhill spin brake off\r\n"));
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
            g_heading = 0;                /* first lane: the power-up heading */
            g_lane_start_ms = now;
            if (IMU_ENABLED) lock_heading(g_heading);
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
        if (g_exiting && now - g_lane_start_ms >= EXIT_DRIVE_MS) {
            stop_everything(F("finished"));
            break;
        }
        if (exit_lane() && now - g_lane_start_ms >= PEEK_START_MS
            && now - g_last_peek_ms >= PEEK_INTERVAL_MS) {
            start_peek();
            break;
        }
        if (sonar_update(g_front, cm)) {
            /* The sensor turns with the servo. Right after a turn, or while the
             * heading hold steers hard, it looks at a side wall, not ahead. */
            int16_t off = (int16_t)g_servo_angle - (SERVO_CENTRE + LIFT_COMP_DEG);
            /* Crossing the gap is short and ends close to the wall, so there the
             * servo angle doesn't matter: only the settle time does. */
            /* Judge by where the sensor really points relative to the lane: the
             * servo angle minus the craft's own heading error. A servo turned
             * right to correct a craft angled left still looks down the lane. */
            int16_t look = off - (IMU_ENABLED ? (int16_t)lroundf(IMU_HeadingError()) : 0);
            int16_t alook = look < 0 ? -look : look;
            int16_t tol = (g_heading == 2)     ? LOOK_TRUST_DOWNHILL  /* downhill lanes */
                        : (g_uturn_count >= 2) ? LOOK_TRUST_DEG       /* after the left 180 */
                        :                        SENSOR_TRUST_DEG;    /* first lane */
            bool straight = alook <= tol;
            bool close = (g_uturn_count >= 2)
                ? (cm < LOOK_CLOSE_CM && alook <= LOOK_CLOSE_MAX_DEG)
                : (cm < TURNED_CLOSE_CM);         /* real reading, not no-echo */
            off = look;                           /* the log below shows this angle */
            bool lane_young = !g_crossing && now - g_lane_start_ms
                < (g_heading == 2 ? LANE_MIN_MS_DOWNHILL
                   : lane3() ? LANE_MIN_MS_LANE3 : LANE_MIN_MS);
            bool trusted = in_state >= (g_crossing ? CROSS_SETTLE_MS : CRUISE_SETTLE_MS)
                && !lane_young
                && (g_crossing || straight || close);
            LOG(F("front ")); LOG(cm);
            if (lane_young)    { LOG(F(" ignored (lane start)\r\n")); }
            else if (!trusted) { LOG(F(" ignored (servo ")); LOG(off); LOG(F(")\r\n")); }
            else if (!straight && !g_crossing) { LOG(F(" close, servo ")); LOG(off); LOG(F("\r\n")); }
            else               { LOG(F("\r\n")); }
            if (!trusted) {
                /* don't count it either way */
            }
            else if (cm == NO_ECHO_CM) {
                /* No echo. Right after a close reading this usually means the
                 * wall is too close or at an angle that bounces the ping away,
                 * so count it. Otherwise ignore it: one dropout must not wipe
                 * out a real close reading (35, 400, 33 used to never trigger). */
                /* Crossing the gap: the far wall is always within range, so no
                 * echo means it's too close or the ping bounced off at an angle. */
                if ((g_crossing || g_wall_hits > 0) && g_wall_hits < 255) g_wall_hits++;
            }
            else {
                /* Closing check: compare with the oldest remembered reading that is
                 * CLOSING_MIN_SPAN_MS..CLOSING_WINDOW_MS old. None = can't tell =
                 * counts. Then remember this reading. */
                bool closing = true;
                int16_t drop = 0;
                uint32_t span = 0;
                uint8_t i = (uint8_t)((g_hist_next + HIST_SIZE - g_hist_n) % HIST_SIZE);  /* oldest */
                for (uint8_t k = 0; k < g_hist_n; k++, i = (uint8_t)((i + 1) % HIST_SIZE)) {
                    uint32_t age = now - g_hist_ms[i];
                    if (age <= CLOSING_WINDOW_MS && age >= CLOSING_MIN_SPAN_MS) {
                        drop = (int16_t)g_hist_cm[i] - (int16_t)cm;
                        span = age;
                        closing = drop >= CLOSING_DROP_CM;
                        break;
                    }
                }
                g_hist_cm[g_hist_next] = cm;
                g_hist_ms[g_hist_next] = now;
                g_hist_next = (uint8_t)((g_hist_next + 1) % HIST_SIZE);
                if (g_hist_n < HIST_SIZE) g_hist_n++;

                uint16_t limit = g_crossing ? (g_uturn_count <= 1 ? CROSS_WALL_CM_FIRST : CROSS_WALL_CM)
                               : g_exiting  ? EXIT_WALL_CM
                               : g_heading != 2 ? WALL_CM             /* uphill */
                               : g_uturn_count <= 1 ? WALL_CM_DOWNHILL_FIRST
                               : WALL_CM_LAST_LANE;
                if (cm < limit && !g_crossing) {
                    LOG(F("  drop ")); LOG(drop); LOG(F("/")); LOG(span); LOG(F("ms"));
                    if (!g_wall_confirmed && !closing && cm >= CLOSING_SKIP_CM) {
                        LOG(F(" side wall?"));
                    }
                    LOG(F("\r\n"));
                }
                if (cm < limit && (g_crossing || g_wall_confirmed || closing
                                   || cm < CLOSING_SKIP_CM)) {
                    g_wall_confirmed = true;      /* it's slowing down now: don't re-check */
                    if (g_wall_hits < 255) g_wall_hits++;
                }
                else {
                    if (cm >= limit) g_wall_confirmed = false;
                    g_wall_hits = 0;
                }
            }
            /* First close reading: cut thrust right away instead of pushing on
             * while the second reading confirms it. A clear reading turns it
             * back on (full power). */
            if (trusted) {
                thrust_set(g_wall_hits == 0 ? THRUST_CRUISE : 0);
                /* First downhill lane: full stop, not just thrust off. Drop onto
                 * the skirt now; lift comes back if the next reading is clear. */
                if (g_heading == 2 && g_uturn_count <= 1 && !g_crossing) {
                    if (g_wall_hits == 1) { LOG(F("FULL STOP\r\n")); }
                    lift_set(g_wall_hits == 0 ? LIFT_DUTY : 0);
                }
            }
            if (g_wall_hits >= (g_crossing ? CROSS_HITS : WALL_HITS)) {
                if (g_crossing)      start_halt(F("wall"));
                else if (g_exiting)  stop_everything(F("finished: wall"));
                else if (exit_lane()) start_exit(F("end wall, no opening seen"));
                else if (lane3() || downhill1()) start_verify();
                else                 start_scan(F("wall"));
                break;
            }
        }
        if (g_crossing && in_state >= CROSS_MAX_MS) {
            start_halt(F("cross timeout"));
            break;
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
            lift_set(LIFT_DUTY);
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
        /* Keep turning, ignoring the front sensor, until the IMU says the craft
         * is close to the new locked heading. */
        if ((IMU_ENABLED ? (IMU_TurnFinished()
                            || (g_turn_soft && fabsf(IMU_HeadingError()) <= TURN2_EARLY_DEG))
                         : in_state >= NO_IMU_TURN_MS)
            || in_state >= g_turn_timeout_ms) {
            if (in_state >= g_turn_timeout_ms) {
                LOG(F("turn timeout\r\n"));
            }
            aim(SERVO_CENTRE);
            if (downhill1() && IMU_ENABLED) {
                IMU_SetSpinBrake(DH_SPIN_RATE, DH_SPIN_CLEAR, DH_SPIN_KD);
                g_dh_spin_on = true;
                g_dh_spin_ms = now;
                LOG(F("downhill spin brake on\r\n"));
            }
            if (g_crossing) {
                /* Into the gap crossing: the turn's arc already carries the craft
                 * toward the far wall, so coast while the servo comes back
                 * instead of pushing on at turn thrust. */
                thrust_set(0);
                if (g_uturn_count <= 1) {
                    /* U-turn 1: brake hard too, drop onto the skirt (lift off)
                     * so the turn's momentum doesn't carry it into the wall. */
                    lift_set(0);
                    LOG(F("cross brake\r\n"));
                }
            }
            enter(ST_RECENTRE);
        }
        break;

    case ST_RECENTRE:
        servo_write(heading_hold_angle());   /* brakes a spin right after the turn */
        /* Crossing: watch the far wall already while the servo comes back
         * (it used to be blind here and in the settle time after). */
        if (g_crossing && sonar_update(g_front, cm)) {
            LOG(F("recentre front ")); LOG(cm); LOG(F("\r\n"));
            uint16_t limit = g_uturn_count <= 1 ? CROSS_WALL_CM_FIRST : CROSS_WALL_CM;
            if (cm < limit) {
                start_halt(F("wall while recentring"));
                break;
            }
        }
        if (in_state >= g_state_wait_ms) {
            lift_set(LIFT_DUTY);          /* back up if the cross brake dropped it */
            thrust_set(THRUST_CRUISE);
            g_wall_hits = 0;
            if (!g_crossing) g_lane_start_ms = now;   /* U-turn done: a new lane starts */
            us_restart();
            enter(ST_CRUISE);
        }
        break;

    case ST_VERIFY:
        if (in_state < g_state_wait_ms + 300) {   /* servo moving, craft settling */
            us_restart();
            break;
        }
        if (sonar_update(g_front, cm)) {
            g_verify_cm[g_verify_n++] = cm;
            if (g_verify_n == 2) {
                uint16_t vlim = downhill1() ? VERIFY_CM_DOWNHILL : VERIFY_CM;
                bool wall = g_verify_cm[0] < vlim && g_verify_cm[1] < vlim;
                LOG(F("verify ")); LOG(g_verify_cm[0]); LOG(F(" ")); LOG(g_verify_cm[1]);
                if (wall) {
                    LOG(F(" END WALL\r\n"));
                    start_scan(F("wall, verified"));
                }
                else {
                    LOG(F(" side wall, carry on\r\n"));
                    lift_set(LIFT_DUTY);
                    thrust_set(THRUST_CRUISE);
                    g_wall_hits = 0;
                    us_restart();
                    enter(ST_CRUISE);     /* fresh closing history + settle time */
                }
            }
        }
        break;

    case ST_PEEK:
        if (in_state < g_state_wait_ms) {
            us_restart();                 /* servo still moving: no pings yet */
            break;
        }
        if (sonar_update(g_front, cm)) {
            g_peek_cm[g_peek_n++] = cm;
            if (g_peek_n == 2) {
                bool open = g_peek_cm[0] >= OPENING_CM && g_peek_cm[1] >= OPENING_CM;
                LOG(F("peek ")); LOG(g_peek_cm[0]); LOG(F(" ")); LOG(g_peek_cm[1]);
                LOG(open ? F(" OPEN\r\n") : F("\r\n"));
                g_last_peek_ms = now;
                if (open) {
                    start_exit(F("opening"));
                }
                else {
                    thrust_set(THRUST_CRUISE);
                    g_wall_hits = 0;
                    us_restart();
                    enter(ST_CRUISE);     /* heading hold brings the servo back */
                }
            }
        }
        break;

    case ST_HALT:
        if (in_state >= HALT_MS) {
            g_second_half = true;
            start_turn(g_turn_right, 1);  /* same side again: 180 deg in total */
        }
        break;

    case ST_BAR_STOP:
        /* fans off, servo holds where it was. Then carry on cruising: a scan or
         * turn that the bar interrupted is dropped, the heading hold still
         * steers to the heading the last turn set. */
        if (in_state >= BAR_STOP_MS) {
            lift_set(LIFT_DUTY);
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
