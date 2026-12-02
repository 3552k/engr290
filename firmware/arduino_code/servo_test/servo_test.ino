/*
 * servo_test - bench test for the steering servo, driven from the keyboard.
 * Arduino version of servo_test.c.
 *
 * Build and flash:  make upload-arduino SKETCH=servo_test
 * Then:             make monitor   (type the keys below, Ctrl+C to exit)
 *                   (or the Arduino IDE Serial Monitor at 9600 baud)
 *
 * Servo on P9 = D9, same pulse timing as hovercraft.ino.
 * The fans are forced off for the whole test.
 *
 * Keys:
 *   a / d    10 degrees left / right      A / D   1 degree left / right
 *   c        centre (90)
 *   1 2 3 4  the scan angles 150, 120, 60, 30
 *   s        sweep through the scan angles once, like a real scan
 *   h        help
 *
 * Re-flash the real firmware afterwards with "make upload-arduino".
 */

#include <Servo.h>

/* Keep these the same as hovercraft.ino */
#define SERVO_CENTRE      90
#define SERVO_TRIM        (-7)    /* fan points straight at servo 83: measured 2026-11-25 */
#define SERVO_MIN_ANGLE   20
#define SERVO_MAX_ANGLE   160

static const uint8_t SCAN_ANGLES[] = { 150, 120, 60, 30 };
#define SCAN_COUNT (sizeof(SCAN_ANGLES) / sizeof(SCAN_ANGLES[0]))

const uint8_t PIN_SERVO = 9;
const uint8_t FAN_PINS[] = { 4, 5, 6, 7 };   /* lift D4+D7, thrust D5, unused D6 */

static Servo   steering;
static int16_t g_angle = SERVO_CENTRE;

static void servo_write(int16_t angle, bool report = true)
{
    if (angle < SERVO_MIN_ANGLE) angle = SERVO_MIN_ANGLE;
    if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;
    g_angle = angle;
    uint16_t pulse_us = 600 + (angle + SERVO_TRIM) * 10;   /* trim so 90 = straight */
    steering.writeMicroseconds(pulse_us);

    if (!report) return;
    Serial.print(F("servo "));
    Serial.print(g_angle);
    Serial.print(F(" deg (pulse "));
    Serial.print(pulse_us);
    Serial.print(F(" us)"));
    if (g_angle == SERVO_MIN_ANGLE || g_angle == SERVO_MAX_ANGLE) {
        Serial.print(F("  [limit]"));
    }
    Serial.print(F("\r\n"));
}

static void help()
{
    Serial.print(F("\r\nSERVO TEST (P9). Bigger angle = left.\r\n"
                   "  a/d = 10 deg left/right, A/D = 1 deg\r\n"
                   "  c = centre, 1-4 = 150/120/60/30, s = sweep, h = help\r\n"));
}

void setup()
{
    for (uint8_t p : FAN_PINS) {
        digitalWrite(p, LOW);
        pinMode(p, OUTPUT);
    }
    Serial.begin(9600);
    servo_write(SERVO_CENTRE, false);     /* set the pulse before attach: no jump */
    steering.attach(PIN_SERVO, 500, 2500);
    help();
    servo_write(SERVO_CENTRE);
}

void loop()
{
    if (!Serial.available()) return;
    char k = (char)Serial.read();
    switch (k) {
    case 'a': servo_write(g_angle + 10); break;
    case 'd': servo_write(g_angle - 10); break;
    case 'A': servo_write(g_angle + 1);  break;
    case 'D': servo_write(g_angle - 1);  break;
    case 'c': servo_write(SERVO_CENTRE); break;
    case '1': case '2': case '3': case '4':
        servo_write(SCAN_ANGLES[k - '1']);
        break;
    case 's':
        Serial.print(F("sweep:\r\n"));
        for (uint8_t i = 0; i < SCAN_COUNT; i++) {
            servo_write(SCAN_ANGLES[i]);
            delay(800);
        }
        servo_write(SERVO_CENTRE);
        break;
    case 'h': help(); break;
    default: break;
    }
}
