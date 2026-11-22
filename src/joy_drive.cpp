#include "joy_drive.h"

#include <math.h>

#include "math_utils.h"

namespace {
constexpr float STOP_SETTLE_SEC = 0.08f;
constexpr float OMEGA_STOP_EPS = 1e-4f;

float normalizeAxis(int8_t raw) {
  return math_utils::clamp(static_cast<float>(raw) / 127.0f, -1.0f, 1.0f);
}

float normalizeTrigger(uint8_t raw, uint8_t offset) {
  if (raw <= offset || offset >= 255) {
    return 0.0f;
  }
  return math_utils::clamp(
      static_cast<float>(raw - offset) / static_cast<float>(255 - offset),
      0.0f, 1.0f);
}

float lerp(float a, float b, float t) {
  return a + (b - a) * t;
}
}  // namespace

JoyDriveController::JoyDriveController(float maxLinearVel, float maxAngularVel,
                                       float btnAngularVel, float linearAccel,
                                       float angularAccel, int8_t signVx,
                                       int8_t signVy, int8_t signOmega)
    : maxLinearVel_(fabsf(maxLinearVel)),
      maxAngularVel_(fabsf(maxAngularVel)),
      btnAngularVel_(fabsf(btnAngularVel)),
      linearAccel_(fabsf(linearAccel)),
      angularAccel_(fabsf(angularAccel)),
      boostLinearVel_(fabsf(maxLinearVel)),
      boostAngularVel_(fabsf(maxAngularVel)),
      boostLinearAccel_(fabsf(linearAccel)),
      boostAngularAccel_(fabsf(angularAccel)),
      signVx_(signVx >= 0 ? 1 : -1),
      signVy_(signVy >= 0 ? 1 : -1),
      signOmega_(signOmega >= 0 ? 1 : -1) {}

void JoyDriveController::setBoostLimits(float boostLinearVel,
                                        float boostAngularVel,
                                        float boostLinearAccel,
                                        float boostAngularAccel,
                                        uint8_t triggerOffset) {
  boostLinearVel_ = fmaxf(maxLinearVel_, fabsf(boostLinearVel));
  boostAngularVel_ = fmaxf(maxAngularVel_, fabsf(boostAngularVel));
  boostLinearAccel_ = fmaxf(linearAccel_, fabsf(boostLinearAccel));
  boostAngularAccel_ = fmaxf(angularAccel_, fabsf(boostAngularAccel));
  triggerOffset_ = triggerOffset;
}

void JoyDriveController::updateLinearVelocity(const JoyAxesInput& input,
                                              float dt) {
  const float boost = normalizeTrigger(input.l2, triggerOffset_);
  const float effMaxVel = lerp(maxLinearVel_, boostLinearVel_, boost);
  const float effAccel = lerp(linearAccel_, boostLinearAccel_, boost);
  const float targetVx =
      normalizeAxis(input.lx) * static_cast<float>(signVx_) * effMaxVel;
  const float targetVy =
      normalizeAxis(input.ly) * static_cast<float>(signVy_) * effMaxVel;

  lastVel_.vx = math_utils::slewRateLimit(lastVel_.vx, targetVx, effAccel, dt);
  lastVel_.vy = math_utils::slewRateLimit(lastVel_.vy, targetVy, effAccel, dt);
  // lastVel_.vx =targetVx;
  // lastVel_.vy =targetVy;
}

void JoyDriveController::computeAngularLimits(uint8_t r2Raw, float& outMaxVel,
                                              float& outAccel) const {
  const float boost = normalizeTrigger(r2Raw, triggerOffset_);
  outMaxVel = lerp(maxAngularVel_, boostAngularVel_, boost);
  outAccel = lerp(angularAccel_, boostAngularAccel_, boost);
}

void JoyDriveController::reset() {
  lastVel_ = RobotVelocity{};
  headingInitialized_ = false;
  manualSpin_ = false;
  stopSettleTimer_ = 0.0f;
  targetYawRad_ = 0.0f;
  prevL1_ = false;
  prevR1_ = false;
}

RobotVelocity JoyDriveController::compute(const JoyAxesInput& input, float dt) {
  if (!input.linkAlive) {
    reset();
    return RobotVelocity{};
  }

  updateLinearVelocity(input, dt);

  float effMaxAngVel = maxAngularVel_;
  float effAngAccel = angularAccel_;
  computeAngularLimits(input.r2, effMaxAngVel, effAngAccel);

  float targetOmega = 0.0f;
  if (input.l1 && !input.r1) {
    targetOmega = btnAngularVel_;   // L1: rotate left (+CCW)
  } else if (input.r1 && !input.l1) {
    targetOmega = -btnAngularVel_;  // R1: rotate right (-CW)
  } else if (!input.l1 && !input.r1) {
    targetOmega = normalizeAxis(input.ry) * static_cast<float>(signOmega_) *
                  effMaxAngVel;
  }

  lastVel_.omega =
      math_utils::slewRateLimit(lastVel_.omega, targetOmega, effAngAccel, dt);

  return lastVel_;
}

JoyDriveOutput JoyDriveController::computeWithHeading(
    const JoyAxesInput& input, float currentYawRad, bool hlAlive,
    HeadingController& headingCtrl, float dt) {
  JoyDriveOutput out;
  if (!input.linkAlive) {
    reset();
    headingCtrl.reset();
    return out;
  }

  updateLinearVelocity(input, dt);

  float effMaxAngVel = maxAngularVel_;
  float effAngAccel = angularAccel_;
  computeAngularLimits(input.r2, effMaxAngVel, effAngAccel);

  if (!hlAlive) {
    // Open-loop _Ry fallback; lock L1/R1 ±90 deg turns while yaw is offline.
    if (headingInitialized_) {
      headingCtrl.reset();
      headingInitialized_ = false;
    }
    manualSpin_ = false;
    stopSettleTimer_ = 0.0f;
    prevL1_ = input.l1;
    prevR1_ = input.r1;

    const float targetOmega = normalizeAxis(input.ry) *
                              static_cast<float>(signOmega_) * effMaxAngVel;
    lastVel_.omega =
        math_utils::slewRateLimit(lastVel_.omega, targetOmega, effAngAccel, dt);
    out.vel = lastVel_;
    out.headingActive = false;
    return out;
  }

  if (!headingInitialized_) {
    targetYawRad_ = math_utils::wrapAngle(currentYawRad);
    headingInitialized_ = true;
    manualSpin_ = false;
    stopSettleTimer_ = 0.0f;
    headingCtrl.reset();
  }

  const bool l1Edge = input.l1 && !prevL1_;
  const bool r1Edge = input.r1 && !prevR1_;
  prevL1_ = input.l1;
  prevR1_ = input.r1;

  const float stickRateRad =
      normalizeAxis(input.ry) * static_cast<float>(signOmega_) * effMaxAngVel;

  // Active _Ry stick overrides heading hold and rotates directly (open-loop).
  if (fabsf(stickRateRad) > 0.0f) {
    manualSpin_ = true;
    stopSettleTimer_ = 0.0f;
    lastVel_.omega =
        math_utils::slewRateLimit(lastVel_.omega, stickRateRad, effAngAccel, dt);
    targetYawRad_ = math_utils::wrapAngle(currentYawRad);
    out.vel = lastVel_;
    out.targetYawRad = targetYawRad_;
    out.headingActive = false;
    return out;
  }

  // After _Ry release, decelerate to rest and settle before locking heading.
  if (manualSpin_) {
    if (!l1Edge && !r1Edge) {
      lastVel_.omega =
          math_utils::slewRateLimit(lastVel_.omega, 0.0f, angularAccel_, dt);
      if (fabsf(lastVel_.omega) <= OMEGA_STOP_EPS && dt > 0.0f) {
        lastVel_.omega = 0.0f;
        stopSettleTimer_ += dt;
      } else {
        stopSettleTimer_ = 0.0f;
      }

      if (stopSettleTimer_ < STOP_SETTLE_SEC) {
        targetYawRad_ = math_utils::wrapAngle(currentYawRad);
        out.vel = lastVel_;
        out.targetYawRad = targetYawRad_;
        out.headingActive = false;
        return out;
      }
    }

    manualSpin_ = false;
    stopSettleTimer_ = 0.0f;
    targetYawRad_ = math_utils::wrapAngle(currentYawRad);
    headingCtrl.reset();
  }

  // Rising-edge L1 (+90 deg) / R1 (-90 deg) step turns.
  if (l1Edge) {
    targetYawRad_ =
        math_utils::wrapAngle(targetYawRad_ + math_utils::degToRad(90.0f));
  }
  if (r1Edge) {
    targetYawRad_ =
        math_utils::wrapAngle(targetYawRad_ - math_utils::degToRad(90.0f));
  }

  const HeadingControlOutput hOut =
      headingCtrl.compute(currentYawRad, targetYawRad_, dt);
  lastVel_.omega = hOut.omegaRad;

  out.vel = lastVel_;
  out.targetYawRad = targetYawRad_;
  out.yawErrorDeg = hOut.yawErrorDeg;
  out.headingActive = true;
  return out;
}
