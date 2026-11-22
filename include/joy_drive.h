#pragma once

#include <stdint.h>

#include "heading_control.h"
#include "kinematics.h"

struct JoyAxesInput {
  int8_t lx = 0;    // Joystick Lx (-127..127) -> forward/back vx
  int8_t ly = 0;    // Joystick Ly (-127..127) -> strafe vy
  int8_t ry = 0;    // Joystick Ry (-127..127) -> rotate omega
  bool l1 = false;
  bool r1 = false;
  bool linkAlive = false;
  uint8_t l2 = 0;   // Analog trigger L2 (0..255) -> linear speed/accel boost
  uint8_t r2 = 0;   // Analog trigger R2 (0..255) -> angular speed/accel boost
};

struct JoyDriveOutput {
  RobotVelocity vel{};
  float targetYawRad = 0.0f;
  float yawErrorDeg = 0.0f;
  bool headingActive = false;
};

/// Maps PS4 joystick axes & L1/R1 buttons to (Vx, Vy, omega).
/// When High-level yaw is available, _Ry spins open-loop and auto-locks
/// HeadingController at the resting yaw once stopped; L1/R1 step ±90 deg.
/// Falls back to open-loop _Ry if High-level link is offline.
class JoyDriveController {
 public:
  JoyDriveController(float maxLinearVel, float maxAngularVel,
                     float btnAngularVel, float linearAccel,
                     float angularAccel, int8_t signVx, int8_t signVy,
                     int8_t signOmega);

  void setBoostLimits(float boostLinearVel, float boostAngularVel,
                      float boostLinearAccel, float boostAngularAccel,
                      uint8_t triggerOffset = 10);
  void reset();
  RobotVelocity compute(const JoyAxesInput& input, float dt);
  JoyDriveOutput computeWithHeading(const JoyAxesInput& input,
                                    float currentYawRad, bool hlAlive,
                                    HeadingController& headingCtrl, float dt);

 private:
  void updateLinearVelocity(const JoyAxesInput& input, float dt);
  void computeAngularLimits(uint8_t r2Raw, float& outMaxVel,
                            float& outAccel) const;

  float maxLinearVel_;
  float maxAngularVel_;
  float btnAngularVel_;
  float linearAccel_;
  float angularAccel_;
  float boostLinearVel_;
  float boostAngularVel_;
  float boostLinearAccel_;
  float boostAngularAccel_;
  uint8_t triggerOffset_ = 10;
  int8_t signVx_;
  int8_t signVy_;
  int8_t signOmega_;

  RobotVelocity lastVel_{};
  bool headingInitialized_ = false;
  bool manualSpin_ = false;
  float stopSettleTimer_ = 0.0f;
  float targetYawRad_ = 0.0f;
  bool prevL1_ = false;
  bool prevR1_ = false;
};
