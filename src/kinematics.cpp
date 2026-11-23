#include "kinematics.h"

#include <math.h>

#include "math_utils.h"

MecanumKinematics::MecanumKinematics(float wheelRadiusM, float halfLengthXM,
                                     float halfWidthYM, float maxWheelRpm)
    : wheelRadiusM_(wheelRadiusM),
      halfLengthXM_(halfLengthXM),
      halfWidthYM_(halfWidthYM),
      maxWheelRpm_(fabsf(maxWheelRpm)) {}

void MecanumKinematics::setCompensation(const KinematicCompensation& comp) {
  comp_ = comp;
}

RobotVelocity MecanumKinematics::movingSystem(float vr, float phiRad,
                                              float omega) const {
  RobotVelocity vel;
  vel.vx = vr * cosf(phiRad);
  vel.vy = vr * sinf(phiRad);
  vel.omega = omega;
  return vel;
}

WheelRPM MecanumKinematics::inverseKinematics(const RobotVelocity& vel) const {
  if (wheelRadiusM_ <= 0.0f) {
    return WheelRPM{};
  }

  // 1. Pre-rotate translation by rotational phase lead when moving + spinning.
  float vxLead = vel.vx;
  float vyLead = vel.vy;
  if (comp_.rotLeadSec != 0.0f && vel.omega != 0.0f) {
    const float leadRad = vel.omega * comp_.rotLeadSec;
    const float c = cosf(leadRad);
    const float s = sinf(leadRad);
    vxLead = vel.vx * c + vel.vy * s;
    vyLead = -vel.vx * s + vel.vy * c;
  }

  // 2. Apply per-axis slip/scrub scale compensation.
  const float vx = vxLead * comp_.scaleVx;
  const float vy = vyLead * comp_.scaleVy;
  const float omega = vel.omega * comp_.scaleOmega;


  const float kFl =
      (halfLengthXM_ - comp_.corOffsetXM) + (halfWidthYM_ - comp_.corOffsetYM);
  const float kFr =
      (halfLengthXM_ - comp_.corOffsetXM) + (halfWidthYM_ + comp_.corOffsetYM);
  const float kRl =
      (halfLengthXM_ + comp_.corOffsetXM) + (halfWidthYM_ - comp_.corOffsetYM);
  const float kRr =
      (halfLengthXM_ + comp_.corOffsetXM) + (halfWidthYM_ + comp_.corOffsetYM);

  const float radPerSecToRpm = 60.0f / math_utils::TWO_PI_F;

  WheelRPM rpm;
  rpm.fl = (((vx - vy - kFl * omega) / wheelRadiusM_) * radPerSecToRpm) *
           comp_.wheelScale[0];
  rpm.fr = (((vx + vy + kFr * omega) / wheelRadiusM_) * radPerSecToRpm) *
           comp_.wheelScale[1];
  rpm.rl = (((vx + vy - kRl * omega) / wheelRadiusM_) * radPerSecToRpm) *
           comp_.wheelScale[2];
  rpm.rr = (((vx - vy + kRr * omega) / wheelRadiusM_) * radPerSecToRpm) *
           comp_.wheelScale[3];

  if (maxWheelRpm_ > 0.0f) {
    float maxAbs = fabsf(rpm.fl);
    maxAbs = fmaxf(maxAbs, fabsf(rpm.fr));
    maxAbs = fmaxf(maxAbs, fabsf(rpm.rl));
    maxAbs = fmaxf(maxAbs, fabsf(rpm.rr));

    if (maxAbs > maxWheelRpm_) {
      const float scale = maxWheelRpm_ / maxAbs;
      rpm.fl *= scale;
      rpm.fr *= scale;
      rpm.rl *= scale;
      rpm.rr *= scale;
    }
  }

  return rpm;
}
