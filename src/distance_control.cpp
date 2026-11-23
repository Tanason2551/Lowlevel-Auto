#include "distance_control.h"

#include <math.h>

#include "math_utils.h"

DistanceController::DistanceController(float kp, float ki, float kd,
                                       float integralLimit, float maxLinearVel,
                                       float posToleranceM)
    : pid_(kp, ki, kd, 0.0f, fabsf(maxLinearVel), integralLimit),
      maxLinearVel_(fabsf(maxLinearVel)),
      posToleranceM_(fabsf(posToleranceM)) {}

void DistanceController::reset() {
  pid_.reset();
}

void DistanceController::setGains(float kp, float ki, float kd) {
  pid_.setGains(kp, ki, kd);
}

namespace {

DistanceControlOutput makeDistanceGeometry(const Pose2D& pose,
                                           const Goal2D& goal) {
  DistanceControlOutput out;
  const float dx = goal.x - pose.x;
  const float dy = goal.y - pose.y;
  out.distanceError = hypotf(dx, dy);
  out.worldAngleRad = atan2f(dy, dx);
  out.phiRad = math_utils::wrapAngle(out.worldAngleRad - pose.yawRad);
  return out;
}

}  // namespace

DistanceControlOutput DistanceController::compute(const Pose2D& pose,
                                                  const Goal2D& goal,
                                                  float dt) {
  return computeWithTolerance(pose, goal, dt, posToleranceM_);
}

DistanceControlOutput DistanceController::computeWithTolerance(
    const Pose2D& pose, const Goal2D& goal, float dt, float posToleranceM) {
  DistanceControlOutput out = makeDistanceGeometry(pose, goal);
  const float tol = (posToleranceM >= 0.0f) ? posToleranceM : posToleranceM_;

  if (out.distanceError <= tol) {
    out.atGoal = true;
    out.vr = 0.0f;
    pid_.reset();
    return out;
  }

  out.atGoal = false;
  out.vr = math_utils::clamp(pid_.compute(out.distanceError, dt), 0.0f,
                             maxLinearVel_);
  return out;
}

DistanceControlOutput DistanceController::computeCruise(const Pose2D& pose,
                                                        const Goal2D& goal,
                                                        float posToleranceM) {
  DistanceControlOutput out = makeDistanceGeometry(pose, goal);
  const float tol = (posToleranceM >= 0.0f) ? posToleranceM : posToleranceM_;

  if (out.distanceError <= tol) {
    out.atGoal = true;
    out.vr = 0.0f;
    return out;
  }

  out.atGoal = false;
  out.vr = maxLinearVel_;
  return out;
}
