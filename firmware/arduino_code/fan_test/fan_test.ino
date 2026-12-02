/*
 * fan_test - bench test for the fans, driven from the keyboard.
 * Arduino version of fan_test.c.
 *
 * Build and flash:  make upload-arduino SKETCH=fan_test
 * Then:             make monitor   (type the keys below, Ctrl+C to exit)
 *                   (or the Arduino IDE Serial Monitor at 9600 baud)
 *
 * Thrust fan on P3 (D5, PWM), lift fan on P17 or P18 (on/off).
 * The pinout PDF is unclear whether P17 is switched by D4 or D7, so
 * they have separate keys here: find which one starts the lift fan.
 * Everything starts OFF. Keep hands and loose wires clear of the fans.
 *
 * Keys:
 *   0-9      thrust PWM power: 0 = off ... 9 = 255 (full)
 *   o        thrust fully on, no PWM at all (pin held high)
 *   f        change PWM frequency: 977 Hz (hovercraft.ino) / 61 Hz / 7.8 kHz
 *   l        D4 on / off        k   D7 on / off   (lift fan)
 *   x or space   everything off
 *   h        help
 *
 * Whining lift fan:
 *   spins on one of l / k only   -> that pin controls the connector it's on
 *   whines on both               -> fan wants more than the 1.5 A fuse gives,
 *                                   or the battery is low
 *
 * What it tells you about a whining thrust fan:
 *   spins on "o" but not on "9"  -> the fan does not like PWM: try "f"
 *   does not spin even on "o"    -> not the code: fan, wiring, P3 or battery
 *
 * Note: "f" changes Timer0, which also runs millis() and delay(). This
 * sketch does not use either, but hovercraft.ino must stay at 977 Hz.
 *
 * Re-flash the real firmware afterwards with "make upload-arduino".
 */

const uint8_t PIN_THRUST = 5;   /* P3 */
const uint8_t PIN_LIFT_A = 4;   /* P17 or P18 */
const uint8_t PIN_LIFT_B = 7;
const uint8_t PIN_UNUSED = 6;   /* P4: held low */
const uint8_t PIN_SERVO  = 9;   /* held low so the servo stays quiet */

/* Timer0 prescaler bits (TCCR0B): /64 is the Arduino default. */
static const uint8_t PRESCALE_BITS[] = { _BV(CS01) | _BV(CS00),   /* /64   */
                                         _BV(CS02) | _BV(CS00),   /* /1024 */
                                         _BV(CS01) };             /* /8    */
static const char* const PRESCALE_NAME[] = { "977 Hz (same as hovercraft.ino)",
                                             "61 Hz", "7.8 kHz" };
static uint8_t g_freq = 0;
static uint8_t g_duty = 0;
static bool    g_full = false;          /* true = pin held high, no PWM */
static bool    g_lift_a = false;        /* D4 */
static bool    g_lift_b = false;        /* D7 */

static void apply()
{
    TCCR0B = (TCCR0B & ~(_BV(CS02) | _BV(CS01) | _BV(CS00))) | PRESCALE_BITS[g_freq];
    if (g_full) {
        digitalWrite(PIN_THRUST, HIGH);  /* also disconnects the PWM */
    }
    else {
        analogWrite(PIN_THRUST, g_duty); /* 0 = pin held low */
    }
    digitalWrite(PIN_LIFT_A, g_lift_a ? HIGH : LOW);
    digitalWrite(PIN_LIFT_B, g_lift_b ? HIGH : LOW);

    Serial.print(F("thrust "));
    if (g_full) {
        Serial.print(F("FULL ON (no PWM)"));
    }
    else {
        Serial.print(g_duty);
        Serial.print(F("/255 at "));
        Serial.print(PRESCALE_NAME[g_freq]);
    }
    Serial.print(g_lift_a ? F(", D4 ON") : F(", D4 off"));
    Serial.print(g_lift_b ? F(", D7 ON\r\n") : F(", D7 off\r\n"));
}

static void help()
{
    Serial.print(F("\r\nFAN TEST. Thrust = P3, lift = P17/P18. All off at start.\r\n"
                   "  0-9 = thrust power, o = thrust full on (no PWM), f = PWM frequency\r\n"
                   "  l = D4 on/off, k = D7 on/off (lift), x/space = all off, h = help\r\n"));
}

void setup()
{
    const uint8_t pins[] = { PIN_THRUST, PIN_LIFT_A, PIN_LIFT_B, PIN_UNUSED, PIN_SERVO };
    for (uint8_t p : pins) {
        digitalWrite(p, LOW);
        pinMode(p, OUTPUT);
    }
    Serial.begin(9600);
    help();
    apply();
}

void loop()
{
    if (!Serial.available()) return;
    char k = (char)Serial.read();

    if (k >= '0' && k <= '9') {
        g_full = false;
        g_duty = (uint8_t)(((uint16_t)(k - '0') * 255) / 9);
    }
    else if (k == 'o') {
        g_full = true;
    }
    else if (k == 'f') {
        g_freq = (uint8_t)((g_freq + 1) % 3);
    }
    else if (k == 'l') {
        g_lift_a = !g_lift_a;
    }
    else if (k == 'k') {
        g_lift_b = !g_lift_b;
    }
    else if (k == 'x' || k == ' ') {
        g_full = false;
        g_duty = 0;
        g_lift_a = false;
        g_lift_b = false;
    }
    else if (k == 'h') {
        help();
        return;
    }
    else {
        return;
    }
    apply();
}
