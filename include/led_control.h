#pragma once

#include <stdint.h>

/// Initialize configured LED pins (37, 36, 33) as OUTPUT and turn all OFF.
void ledInit();

/// Single digitalWrite core setter for a configured LED pin (37, 36, 33).
void ledSet(uint8_t pin, bool on);
void ledOn(uint8_t pin);
void ledOff(uint8_t pin);
bool ledIsOn(uint8_t pin);

/// Convenience wrapper functions for each LED (pins 37, 36, 33).
void led1On();   // Pin 37 ON
void led1Off();  // Pin 37 OFF
void led2On();   // Pin 36 ON
void led2Off();  // Pin 36 OFF
void led3On();   // Pin 33 ON
void led3Off();  // Pin 33 OFF

/// Control all LEDs together.
void ledAllOn();
void ledAllOff();
