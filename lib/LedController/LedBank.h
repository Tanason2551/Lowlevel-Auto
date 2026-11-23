#pragma once

#include <stddef.h>
#include <stdint.h>

#include "LedOutput.h"

#ifdef ARDUINO
#include <Arduino.h>
#else
#include <stdio.h>
#endif

/// Manages a fixed array of LedOutput pins cleanly for Serial & runtime control.
class LedBank {
 public:
  LedBank(LedOutput* leds, size_t count);

  void begin();

  size_t count() const { return count_; }
  LedOutput* at(size_t idx);
  const LedOutput* at(size_t idx) const;

  LedOutput* findByPin(uint8_t pin);
  const LedOutput* findByPin(uint8_t pin) const;

  bool setByPin(uint8_t pin, bool on);
  bool toggleByPin(uint8_t pin);

  bool setByIndex(size_t idx, bool on);
  bool toggleByIndex(size_t idx);

  void setAll(bool on);
  void toggleAll();

#ifdef ARDUINO
  void printStatus(Print& out) const;
#endif

 private:
  LedOutput* leds_;
  size_t count_;
};
