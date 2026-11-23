#include "LedBank.h"

LedBank::LedBank(LedOutput* leds, size_t count) : leds_(leds), count_(count) {}

void LedBank::begin() {
  if (leds_ == nullptr) {
    return;
  }
  for (size_t i = 0; i < count_; ++i) {
    leds_[i].begin();
  }
}

LedOutput* LedBank::at(size_t idx) {
  if (leds_ == nullptr || idx >= count_) {
    return nullptr;
  }
  return &leds_[idx];
}

const LedOutput* LedBank::at(size_t idx) const {
  if (leds_ == nullptr || idx >= count_) {
    return nullptr;
  }
  return &leds_[idx];
}

LedOutput* LedBank::findByPin(uint8_t pin) {
  if (leds_ == nullptr) {
    return nullptr;
  }
  for (size_t i = 0; i < count_; ++i) {
    if (leds_[i].pin() == pin) {
      return &leds_[i];
    }
  }
  return nullptr;
}

const LedOutput* LedBank::findByPin(uint8_t pin) const {
  if (leds_ == nullptr) {
    return nullptr;
  }
  for (size_t i = 0; i < count_; ++i) {
    if (leds_[i].pin() == pin) {
      return &leds_[i];
    }
  }
  return nullptr;
}

bool LedBank::setByPin(uint8_t pin, bool on) {
  LedOutput* led = findByPin(pin);
  if (led == nullptr) {
    return false;
  }
  led->set(on);
  return true;
}

bool LedBank::toggleByPin(uint8_t pin) {
  LedOutput* led = findByPin(pin);
  if (led == nullptr) {
    return false;
  }
  led->toggle();
  return true;
}

bool LedBank::setByIndex(size_t idx, bool on) {
  LedOutput* led = at(idx);
  if (led == nullptr) {
    return false;
  }
  led->set(on);
  return true;
}

bool LedBank::toggleByIndex(size_t idx) {
  LedOutput* led = at(idx);
  if (led == nullptr) {
    return false;
  }
  led->toggle();
  return true;
}

void LedBank::setAll(bool on) {
  if (leds_ == nullptr) {
    return;
  }
  for (size_t i = 0; i < count_; ++i) {
    leds_[i].set(on);
  }
}

void LedBank::toggleAll() {
  if (leds_ == nullptr) {
    return;
  }
  for (size_t i = 0; i < count_; ++i) {
    leds_[i].toggle();
  }
}

#ifdef ARDUINO
void LedBank::printStatus(Print& out) const {
  out.print(F("[LED] "));
  if (leds_ == nullptr || count_ == 0) {
    out.println(F("none"));
    return;
  }
  for (size_t i = 0; i < count_; ++i) {
    out.print(F("LED("));
    out.print(leds_[i].pin());
    out.print(F("): "));
    out.print(leds_[i].isOn() ? F("ON") : F("OFF"));
    if (i + 1 < count_) {
      out.print(F(" | "));
    }
  }
  out.println();
}
#endif
