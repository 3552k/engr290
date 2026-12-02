/*
 * top_us_test - bench test for the top (upward) ultrasonic sensor on P13.
 * Arduino version of top_us_test.c.
 *
 * Build and flash:  make upload-arduino SKETCH=top_us_test
 * Then:             make monitor   (Ctrl+C to exit)
 *                   (or the Arduino IDE Serial Monitor at 9600 baud)
 *
 * Top sensor on P13: Echo = D3 (INT1), Trig = D13. Same timing and
 * distance maths as hovercraft.ino. The fans and servo are off for the whole test.
 *
 * It pings 10 times a second and prints the distance. Readings closer than
 * the bar threshold are marked "<-- BAR", which is when hovercraft.ino would
 * stop the craft. Hold something where the bar will be and adjust the
 * threshold until it is marked, then copy the number into BAR_CM.
 *
 * Keys:
 *   + / -    threshold 5 cm up / down
 *   p        switch between P13 (top) and P6 (front). To find out whether
 *            a sensor is dead or the wiring is wrong, try each sensor on
 *            each connector.
 *   h        help
 *
 * Messages that point at a wiring problem:
 *   "NO PULSE"    the sensor never answered: check Vcc, GND, Trig, and that
 *                 it is plugged into P13 (not P10) the right way round
 *   "STUCK HIGH"  the echo line is always high: check the Echo wire
 *
 * Re-flash the real firmware afterwards with "make upload-arduino".
 */

/* Keep these the same as hovercraft.ino */
#define NO_ECHO_CM        400
#define BAR_CM            50
#define PING_TIMEOUT_MS   40

#define PING_PERIOD_MS    100

const uint8_t PIN_TOP_ECHO   = 3;   /* P13 */
const uint8_t PIN_TOP_TRIG   = 13;
const uint8_t PIN_FRONT_ECHO = 2;   /* P6 */
const uint8_t PIN_FRONT_TRIG = 11;
const uint8_t OFF_PINS[] = { 4, 5, 6, 7, 9 };   /* fans and servo line held low */

static bool g_front = false;        /* false = P13, true = P6 */

static volatile uint32_t g_start_us = 0;
static volatile uint32_t g_width_us = 0;
static volatile bool     g_rose = false;   /* echo went high at all */
static volatile bool     g_done = false;

static uint8_t echo_pin() { return g_front ? PIN_FRONT_ECHO : PIN_TOP_ECHO; }
static uint8_t trig_pin() { return g_front ? PIN_FRONT_TRIG : PIN_TOP_TRIG; }

static void echo_edge(uint8_t pin)
{
    uint32_t now = micros();
    if (digitalRead(pin)) {
        g_start_us = now;
        g_rose = true;
    }
    else {
        g_width_us = now - g_start_us;
        g_done = true;
    }
}

static void top_isr()   { if (!g_front) echo_edge(PIN_TOP_ECHO); }
static void front_isr() { if (g_front)  echo_edge(PIN_FRONT_ECHO); }

static uint16_t g_bar_cm = BAR_CM;

static void help()
{
    Serial.print(g_front ? F("\r\nUS TEST on P6 (front: Echo D2, Trig D11). Fans off.\r\n")
                         : F("\r\nUS TEST on P13 (top: Echo D3, Trig D13). Fans off.\r\n"));
    Serial.print(F("  + / - = bar threshold up / down 5 cm, p = switch P13/P6, h = help\r\n"
                   "  bar threshold = "));
    Serial.print(g_bar_cm);
    Serial.print(F(" cm\r\n"));
}

void setup()
{
    for (uint8_t p : OFF_PINS) {
        digitalWrite(p, LOW);
        pinMode(p, OUTPUT);
    }
    pinMode(PIN_TOP_TRIG, OUTPUT);
    pinMode(PIN_FRONT_TRIG, OUTPUT);
    digitalWrite(PIN_TOP_TRIG, LOW);
    digitalWrite(PIN_FRONT_TRIG, LOW);
    pinMode(PIN_TOP_ECHO, INPUT);
    pinMode(PIN_FRONT_ECHO, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_TOP_ECHO), top_isr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_FRONT_ECHO), front_isr, CHANGE);

    Serial.begin(9600);
    help();
}

void loop()
{
    static uint32_t last_ping = 0;

    if (Serial.available()) {
        switch (Serial.read()) {
        case '+':
            if (g_bar_cm <= NO_ECHO_CM - 5) g_bar_cm += 5;
            help();
            break;
        case '-':
            if (g_bar_cm >= 10) g_bar_cm -= 5;
            help();
            break;
        case 'p':
            g_front = !g_front;
            help();
            break;
        case 'h':
            help();
            break;
        default:
            break;
        }
    }

    uint32_t now = millis();
    if (now - last_ping < PING_PERIOD_MS) {
        return;
    }
    last_ping = now;

    if (digitalRead(echo_pin())) {
        Serial.print(F("STUCK HIGH: echo line is high before the ping\r\n"));
        return;
    }

    noInterrupts();
    g_rose = false;
    g_done = false;
    interrupts();
    digitalWrite(trig_pin(), HIGH);
    delayMicroseconds(10);
    digitalWrite(trig_pin(), LOW);
    uint32_t sent = millis();

    while (!g_done && millis() - sent < PING_TIMEOUT_MS) { }

    noInterrupts();
    bool     rose  = g_rose;
    bool     done  = g_done;
    uint32_t width = g_width_us;
    interrupts();

    if (!rose) {
        Serial.print(F("NO PULSE: sensor did not answer, check wiring\r\n"));
    }
    else if (!done) {
        Serial.print(F(">400 cm (nothing in range)\r\n"));
        /* let the long echo finish before the next ping */
        while (digitalRead(echo_pin()) && millis() - sent < 60) { }
    }
    else {
        uint16_t cm = (uint16_t)(width / 58UL);
        if (cm == 0 || cm > NO_ECHO_CM) {
            Serial.print(F(">400 cm (nothing in range)\r\n"));
        }
        else {
            Serial.print(g_front ? F("P6   ") : F("P13  "));
            Serial.print(cm);
            Serial.print(F(" cm"));
            if (cm < g_bar_cm) {
                Serial.print(F("   <-- BAR"));
            }
            Serial.print(F("\r\n"));
        }
    }
}
