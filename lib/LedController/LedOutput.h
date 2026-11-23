#pragma once

#include <stdint.h>

#ifdef ARDUINO
#include <Arduino.h>
#endif

/**
 * @brief Digital LED output with configurable active polarity.
 * Ported from testButton-LED-Auto with host-test support.
 */
class LedOutput {
 public:
  explicit LedOutput(uint8_t pin, bool activeHigh = true);

  /// Configure pin as OUTPUT and initialize LED to OFF.
  void begin();

  void set(bool on);
  void on() { set(true); }
  void off() { set(false); }
  void toggle() { set(!isOn_); }

  bool isOn() const { return isOn_; }
  uint8_t pin() const { return pin_; }
  bool activeHigh() const { return activeHigh_; }
#ifndef ARDUINO
  bool lastPinHigh() const { return lastPinHigh_; }
#endif

 private:
  uint8_t pin_;
  bool activeHigh_;
  bool isOn_;
#ifndef ARDUINO
  bool lastPinHigh_ = false;
#endif
};
