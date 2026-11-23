#include "LedOutput.h"

LedOutput::LedOutput(uint8_t pin, bool activeHigh)
    : pin_(pin), activeHigh_(activeHigh), isOn_(false) {}

void LedOutput::begin() {
#ifdef ARDUINO
  pinMode(pin_, OUTPUT);
#endif
  set(false);
}

void LedOutput::set(bool on) {
  isOn_ = on;
  const bool pinHigh = (on == activeHigh_);
#ifdef ARDUINO
  digitalWrite(pin_, pinHigh ? HIGH : LOW);
#else
  lastPinHigh_ = pinHigh;
#endif
}
