/*
 * fan_test.c - bench test for the fans, driven from the keyboard.
 *
 * Build and flash:  make upload-fan-test
 * Then:             make monitor   (type the keys below, Ctrl+C to exit)
 *
 * Thrust fan on P3 (PD5 / OC0B), lift fan on P17 or P18 (on/off).
 * The pinout PDF is unclear whether P17 is switched by PD4 or PD7, so
 * they have separate keys here: find which one starts the lift fan.
 * Everything starts OFF. Keep hands and loose wires clear of the fans.
 *
 * Keys:
 *   0-9      thrust PWM power: 0 = off ... 9 = 255 (full)
 *   o        thrust fully on, no PWM at all (pin held high)
 *   f        change PWM frequency: 977 Hz (main.c) / 61 Hz / 7.8 kHz
 *   l        PD4 on / off        k   PD7 on / off   (lift fan)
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
 * Re-flash the real firmware afterwards with "make upload".
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <stdint.h>

/* ------------------------------- UART ------------------------------- */

static void uart_init(void)
{
    UBRR0  = 103;                          /* 9600 baud at 16 MHz */
    UCSR0B = _BV(TXEN0) | _BV(RXEN0);
    UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
}

static void uart_char(char c)
{
    while (!(UCSR0A & _BV(UDRE0))) { }
    UDR0 = (uint8_t)c;
}

static void uart_text(const char *s)
{
    while (*s) {
        uart_char(*s++);
    }
}

static void uart_number(uint16_t n)
{
    char buf[6];
    uint8_t i = 0;
    do {
        buf[i++] = (char)('0' + n % 10);
        n /= 10;
    } while (n && i < sizeof(buf));
    while (i) {
        uart_char(buf[--i]);
    }
}

static char uart_key(void)
{
    while (!(UCSR0A & _BV(RXC0))) { }
    return (char)UDR0;
}

/* ------------------------------- fans ------------------------------- */

static const uint8_t  PRESCALE_BITS[] = { _BV(CS01) | _BV(CS00),   /* /64   */
                                          _BV(CS02) | _BV(CS00),   /* /1024 */
                                          _BV(CS01) };             /* /8    */
static const char    *PRESCALE_NAME[] = { "977 Hz (same as main.c)",
                                          "61 Hz", "7.8 kHz" };
static uint8_t g_freq = 0;
static uint8_t g_duty = 0;
static uint8_t g_full = 0;                 /* 1 = pin held high, no PWM */
static uint8_t g_lift = 0;                 /* PD4 */
static uint8_t g_lift7 = 0;                /* PD7 */

static void apply(void)
{
    TCCR0B = PRESCALE_BITS[g_freq];
    if (g_full) {
        TCCR0A &= (uint8_t)~_BV(COM0B1);
        PORTD |= _BV(PD5);
    }
    else if (g_duty == 0) {
        TCCR0A &= (uint8_t)~_BV(COM0B1);
        PORTD &= (uint8_t)~_BV(PD5);
    }
    else {
        OCR0B = g_duty;
        TCCR0A |= _BV(COM0B1);
    }
    if (g_lift) PORTD |= _BV(PD4);
    else        PORTD &= (uint8_t)~_BV(PD4);
    if (g_lift7) PORTD |= _BV(PD7);
    else         PORTD &= (uint8_t)~_BV(PD7);

    uart_text("thrust ");
    if (g_full) {
        uart_text("FULL ON (no PWM)");
    }
    else {
        uart_number(g_duty);
        uart_text("/255 at ");
        uart_text(PRESCALE_NAME[g_freq]);
    }
    uart_text(g_lift  ? ", PD4 ON"  : ", PD4 off");
    uart_text(g_lift7 ? ", PD7 ON\r\n" : ", PD7 off\r\n");
}

static void help(void)
{
    uart_text("\r\nFAN TEST. Thrust = P3, lift = P17/P18. All off at start.\r\n"
              "  0-9 = thrust power, o = thrust full on (no PWM), f = PWM frequency\r\n"
              "  l = PD4 on/off, k = PD7 on/off (lift), x/space = all off, h = help\r\n");
}

int main(void)
{
    /* thrust PD5 (P3), lift PD4 + PD7 (P17/P18), unused PD6 (P4): outputs, low */
    DDRD  |= _BV(PD7) | _BV(PD6) | _BV(PD5) | _BV(PD4);
    PORTD &= (uint8_t)~(_BV(PD7) | _BV(PD6) | _BV(PD5) | _BV(PD4));
    /* servo line held low so the servo stays quiet */
    DDRB  |= _BV(PB1);
    PORTB &= (uint8_t)~_BV(PB1);

    TCCR0A = _BV(WGM01) | _BV(WGM00);      /* fast PWM */
    uart_init();
    help();
    apply();

    for (;;) {
        char k = uart_key();
        if (k >= '0' && k <= '9') {
            g_full = 0;
            g_duty = (uint8_t)(((uint16_t)(k - '0') * 255) / 9);
        }
        else if (k == 'o') {
            g_full = 1;
        }
        else if (k == 'f') {
            g_freq = (uint8_t)((g_freq + 1) % 3);
        }
        else if (k == 'l') {
            g_lift = !g_lift;
        }
        else if (k == 'k') {
            g_lift7 = !g_lift7;
        }
        else if (k == 'x' || k == ' ') {
            g_full = 0;
            g_duty = 0;
            g_lift = 0;
            g_lift7 = 0;
        }
        else if (k == 'h') {
            help();
            continue;
        }
        else {
            continue;
        }
        apply();
    }
}
