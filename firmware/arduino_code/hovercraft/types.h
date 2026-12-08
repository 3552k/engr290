// types.h - types used by hovercraft.ino.
// They live in a header because the Arduino IDE puts its generated function
// prototypes above everything in the .ino, before any struct/enum defined there.

#ifndef TYPES_H
#define TYPES_H

#include <Arduino.h>

/* One HC-SR04-style ultrasonic sensor, timed by a pin-change interrupt. */
struct Sonar {
    uint8_t trig;
    uint8_t echo;
    volatile uint32_t rise_us;
    volatile uint32_t width_us;
    volatile bool     done;
    bool     waiting;
    uint32_t sent_ms;
};

enum State : uint8_t { ST_WAIT, ST_CRUISE, ST_SCAN, ST_TURN, ST_RECENTRE, ST_BAR_STOP, ST_HALT, ST_PEEK, ST_VERIFY, ST_STOPPED };

#endif
