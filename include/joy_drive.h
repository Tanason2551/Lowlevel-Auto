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
  uint8_t l2 = 0;   // Analog trigger L2 (0..255) -> linear speed boost
  uint8_t r2 = 0;   // Analog trigger R2 (0..255) -> angular speed boost
};

struct JoyDriveOutput {
  RobotVelocity vel{};
  float targetYawRad = 0.0f;
  float yawErrorDeg = 0.0f;
  bool headingActive = false;
};

/// Maps PS4 joystick axes & L1/R1/L2/R2 to (Vx, Vy, omega).
/// Outputs direct target velocities (motor-level acceleration is handled by
/// MotorCanDriver). Auto-locks HeadingController once settled after _Ry stop.
class JoyDriveController {
 public:
  JoyDriveController(float maxLinearVel, float maxAngularVel,
                     float btnAngularVel, int8_t signVx, int8_t signVy,
                     int8_t signOmega);

  void setBoostLimits(float boostLinearVel, float boostAngularVel,
                      uint8_t triggerOffset = 10);
  void setStopSettleSec(float settleSec);
  void setHeadingHoldToleranceDeg(float tolDeg);
  void reset();
  RobotVelocity compute(const JoyAxesInput& input, float dt);
  JoyDriveOutput computeWithHeading(const JoyAxesInput& input,
                                    float currentYawRad, bool hlAlive,
                                    HeadingController& headingCtrl, float dt,
                                    bool motorsSettled = true,
                                    bool fieldCentric = false);

 private:
  void updateLinearVelocity(const JoyAxesInput& input, float currentYawRad,
                            bool fieldCentric);
  float computeMaxAngularVel(uint8_t r2Raw) const;

  float maxLinearVel_;
  float maxAngularVel_;
  float btnAngularVel_;
  float boostLinearVel_;
  float boostAngularVel_;
  float stopSettleSec_ = 0.08f;
  float headHoldTolDeg_ = -1.0f;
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
