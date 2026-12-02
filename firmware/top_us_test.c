/*
 * top_us_test.c - bench test for the top (upward) ultrasonic sensor on P13.
 *
 * Build and flash:  make upload-top-us-test
 * Then:             make monitor   (Ctrl+C to exit)
 *
 * Top sensor on P13: Echo = PD3 (INT1), Trig = PB5. Same timing and
 * distance maths as main.c. The fans and servo are off for the whole test.
 *
 * It pings 10 times a second and prints the distance. Readings closer than
 * the bar threshold are marked "<-- BAR", which is when main.c would stop
 * the craft. Hold something where the bar will be and adjust the threshold
 * until it is marked, then copy the number into BAR_CM in main.c.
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
 * Re-flash the real firmware afterwards with "make upload".
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdint.h>

/* Keep these the same as main.c */
#define NO_ECHO_CM        400
#define BAR_CM            50
#define PING_TIMEOUT_MS   40

#define PING_PERIOD_MS    100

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

/* Returns the key pressed, or 0 if none (does not wait). */
static char uart_key(void)
{
    if (UCSR0A & _BV(RXC0)) {
        return (char)UDR0;
    }
    return 0;
}

/* --------------------------- system tick ---------------------------- */
/* Same Timer2 tick as main.c: 1 ms, and 4 us steps for the echo. */

static volatile uint32_t g_ms = 0;

ISR(TIMER2_COMPA_vect)
{
    g_ms++;
}

static void tick_init(void)
{
    TCCR2A = _BV(WGM21);
    TCCR2B = _BV(CS22);
    OCR2A  = 249;
    TIMSK2 = _BV(OCIE2A);
}

static uint32_t millis_now(void)
{
    uint32_t ms;
    uint8_t sreg = SREG;
    cli();
    ms = g_ms;
    SREG = sreg;
    return ms;
}

static uint32_t micros_locked(void)
{
    uint32_t ms = g_ms;
    uint8_t  t = TCNT2;
    if ((TIFR2 & _BV(OCF2A)) && t < 125) {
        ms++;
    }
    return ms * 1000UL + (uint32_t)t * 4UL;
}

/* ---------------------------- ultrasonic ---------------------------- */
/* g_front = 0: P13, Echo PD3 (INT1), Trig PB5
 * g_front = 1: P6,  Echo PD2 (INT0), Trig PB3 */

static uint8_t g_front = 0;
#define ECHO_BIT  (g_front ? _BV(PD2) : _BV(PD3))
#define TRIG_BIT  (g_front ? _BV(PB3) : _BV(PB5))

static volatile uint32_t g_top_start_us = 0;
static volatile uint32_t g_top_width_us = 0;
static volatile uint8_t  g_top_rose = 0;   /* echo went high at all */
static volatile uint8_t  g_top_done = 0;

static void echo_edge(uint8_t pin_bit)
{
    uint32_t now = micros_locked();
    if (PIND & pin_bit) {
        g_top_start_us = now;
        g_top_rose = 1;
    }
    else {
        g_top_width_us = now - g_top_start_us;
        g_top_done = 1;
    }
}

ISR(INT1_vect) { if (!g_front) echo_edge(_BV(PD3)); }
ISR(INT0_vect) { if (g_front)  echo_edge(_BV(PD2)); }

static void top_us_init(void)
{
    DDRB  |= _BV(PB5) | _BV(PB3);          /* both trigs = output, low */
    PORTB &= (uint8_t)~(_BV(PB5) | _BV(PB3));
    DDRD  &= (uint8_t)~(_BV(PD3) | _BV(PD2)); /* both echoes = input */
    EICRA |= _BV(ISC10) | _BV(ISC00);      /* INT1 and INT0 on any edge */
    EIMSK |= _BV(INT1) | _BV(INT0);
}

/* ------------------------------- main ------------------------------- */

static uint16_t g_bar_cm = BAR_CM;

static void help(void)
{
    uart_text(g_front ? "\r\nUS TEST on P6 (front: Echo PD2, Trig PB3). Fans off.\r\n"
                      : "\r\nUS TEST on P13 (top: Echo PD3, Trig PB5). Fans off.\r\n");
    uart_text("  + / - = bar threshold up / down 5 cm, p = switch P13/P6, h = help\r\n"
              "  bar threshold = ");
    uart_number(g_bar_cm);
    uart_text(" cm\r\n");
}

int main(void)
{
    uint32_t last_ping = 0;

    /* fans off: thrust PD5 (P3), lift PD4 + PD7 (P17/P18), unused PD6 (P4). Servo line (PB1) held low. */
    DDRD  |= _BV(PD7) | _BV(PD6) | _BV(PD5) | _BV(PD4);
    PORTD &= (uint8_t)~(_BV(PD7) | _BV(PD6) | _BV(PD5) | _BV(PD4));
    DDRB  |= _BV(PB1);
    PORTB &= (uint8_t)~_BV(PB1);

    uart_init();
    tick_init();
    top_us_init();
    sei();
    help();

    for (;;) {
        uint32_t now = millis_now();
        uint32_t sent;
        uint8_t  rose, done;
        uint32_t width = 0;

        switch (uart_key()) {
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

        if (now - last_ping < PING_PERIOD_MS) {
            continue;
        }
        last_ping = now;

        if (PIND & ECHO_BIT) {
            uart_text("STUCK HIGH: echo line is high before the ping\r\n");
            continue;
        }

        cli();
        g_top_rose = 0;
        g_top_done = 0;
        sei();
        PORTB |= TRIG_BIT;
        _delay_us(10);
        PORTB &= (uint8_t)~TRIG_BIT;
        sent = millis_now();

        do {
            cli();
            done = g_top_done;
            sei();
        } while (!done && millis_now() - sent < PING_TIMEOUT_MS);

        cli();
        rose  = g_top_rose;
        done  = g_top_done;
        width = g_top_width_us;
        sei();

        if (!rose) {
            uart_text("NO PULSE: sensor did not answer, check wiring\r\n");
        }
        else if (!done) {
            uart_text(">400 cm (nothing in range)\r\n");
            /* let the long echo finish before the next ping */
            while ((PIND & ECHO_BIT) && millis_now() - sent < 60) { }
        }
        else {
            uint16_t cm = (uint16_t)(width / 58UL);
            if (cm == 0 || cm > NO_ECHO_CM) {
                uart_text(">400 cm (nothing in range)\r\n");
            }
            else {
                uart_text(g_front ? "P6   " : "P13  ");
                uart_number(cm);
                uart_text(" cm");
                if (cm < g_bar_cm) {
                    uart_text("   <-- BAR");
                }
                uart_text("\r\n");
            }
        }
    }
}
