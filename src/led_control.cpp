#include "led_control.h"

#include <stddef.h>

#ifdef ARDUINO
#include <Arduino.h>
#endif

#include "config.h"

namespace {
constexpr size_t LED_COUNT = sizeof(cfg::LED_PINS) / sizeof(cfg::LED_PINS[0]);
bool s_ledStates[LED_COUNT] = {false, false, false};

int findLedIndex(uint8_t pin) {
  for (size_t i = 0; i < LED_COUNT; ++i) {
    if (cfg::LED_PINS[i] == pin) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

void writeLedIndex(size_t idx, bool on) {
  if (idx >= LED_COUNT) {
    return;
  }
  s_ledStates[idx] = on;
  const bool pinHigh = (on == cfg::LED_ACTIVE_HIGH);
#ifdef ARDUINO
  digitalWrite(cfg::LED_PINS[idx], pinHigh ? HIGH : LOW);
#else
  (void)pinHigh;
#endif
}
}  // namespace

void ledInit() {
#ifdef ARDUINO
  for (size_t i = 0; i < LED_COUNT; ++i) {
    pinMode(cfg::LED_PINS[i], OUTPUT);
  }
#endif
  ledAllOff();
}

void ledSet(uint8_t pin, bool on) {
  const int idx = findLedIndex(pin);
  if (idx >= 0) {
    writeLedIndex(static_cast<size_t>(idx), on);
  }
}

void ledOn(uint8_t pin) {
  ledSet(pin, true);
}

void ledOff(uint8_t pin) {
  ledSet(pin, false);
}

bool ledIsOn(uint8_t pin) {
  const int idx = findLedIndex(pin);
  return (idx >= 0) ? s_ledStates[idx] : false;
}

void led1On() {
  writeLedIndex(0, true);
}

void led1Off() {
  writeLedIndex(0, false);
}

void led2On() {
  writeLedIndex(1, true);
}

void led2Off() {
  writeLedIndex(1, false);
}

void led3On() {
  writeLedIndex(2, true);
}

void led3Off() {
  writeLedIndex(2, false);
}

void ledAllOn() {
  for (size_t i = 0; i < LED_COUNT; ++i) {
    writeLedIndex(i, true);
  }
}

void ledAllOff() {
  for (size_t i = 0; i < LED_COUNT; ++i) {
    writeLedIndex(i, false);
  }
}
