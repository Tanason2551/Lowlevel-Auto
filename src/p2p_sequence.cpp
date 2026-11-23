#include "p2p_sequence.h"

#include <math.h>

#include "config.h"
#include "led_control.h"
#include "math_utils.h"

P2PStepOutput runP2PStep(DistanceController& distCtrl,
                         HeadingController& headCtrl,
                         const MecanumKinematics& kinematics,
                         const Pose2D& pose, const Goal2D& goal,
                         float goalYawRad, float dt) {
  return runP2PStepWithTolerance(distCtrl, headCtrl, kinematics, pose, goal,
                                 goalYawRad, dt, -1.0f, -1.0f);
}

P2PStepOutput runP2PStepWithTolerance(DistanceController& distCtrl,
                                      HeadingController& headCtrl,
                                      const MecanumKinematics& kinematics,
                                      const Pose2D& pose, const Goal2D& goal,
                                      float goalYawRad, float dt,
                                      float posToleranceM,
                                      float yawToleranceDeg) {
  P2PStepOutput out;
  out.distOut =
      distCtrl.computeWithTolerance(pose, goal, dt, posToleranceM);
  out.headOut =
      headCtrl.computeWithTolerance(pose.yawRad, goalYawRad, dt, yawToleranceDeg);
  out.vel = kinematics.movingSystem(out.distOut.vr, out.distOut.phiRad,
                                    out.headOut.omegaRad);
  out.atStepGoal = out.distOut.atGoal && out.headOut.atGoal;
  return out;
}

void P2PMission::reset() {
  distCtrl_ = nullptr;
  headCtrl_ = nullptr;
  kinematics_ = nullptr;
  pose_ = Pose2D{};
  dt_ = 0.0f;
  tickActive_ = false;
  cursor_ = 0;
  activeStep_ = 0;
  stepEntered_ = false;
  stepGoal_ = Goal2D{};
  waitTimer_ = 0.0f;
  nearTimer_ = 0.0f;
  hasLastGoal_ = false;
  lastGoal_ = Goal2D{};
  lastYawRad_ = 0.0f;
  finished_ = false;
  lastOut_ = P2PStepOutput{};
}

void P2PMission::beginTick(const Pose2D& pose, DistanceController& distCtrl,
                           HeadingController& headCtrl,
                           const MecanumKinematics& kinematics, float dt) {
  pose_ = pose;
  distCtrl_ = &distCtrl;
  headCtrl_ = &headCtrl;
  kinematics_ = &kinematics;
  dt_ = dt;
  tickActive_ = true;
  cursor_ = 0;
  lastOut_ = P2PStepOutput{};
  lastOut_.currentStep = activeStep_;
}

bool P2PMission::enterStep(size_t& outIdx) {
  if (!tickActive_ || distCtrl_ == nullptr || headCtrl_ == nullptr ||
      kinematics_ == nullptr) {
    return false;
  }
  outIdx = cursor_++;
  return outIdx == activeStep_;
}

void P2PMission::advanceStep() {
  activeStep_++;
  stepEntered_ = false;
  waitTimer_ = 0.0f;
  nearTimer_ = 0.0f;
  distCtrl_->reset();
  headCtrl_->reset();
}

void P2PMission::advanceCruiseStep() {
  activeStep_++;
  stepEntered_ = false;
  waitTimer_ = 0.0f;
  nearTimer_ = 0.0f;
  distCtrl_->reset();
}

void P2PMission::evaluateTarget(const Goal2D& goal, float goalYawRad) {
  evaluateTargetWithTolerance(goal, goalYawRad, -1.0f, -1.0f);
}

void P2PMission::evaluateTargetWithTolerance(const Goal2D& goal,
                                             float goalYawRad, float posTolM,
                                             float yawTolDeg) {
  lastGoal_ = goal;
  lastYawRad_ = goalYawRad;
  hasLastGoal_ = true;

  lastOut_ = runP2PStepWithTolerance(*distCtrl_, *headCtrl_, *kinematics_, pose_,
                                     goal, goalYawRad, dt_, posTolM, yawTolDeg);
  lastOut_.currentStep = activeStep_;
  lastOut_.sequenceDone = false;
}

bool P2PMission::moveP2P(float x, float y, float yawDeg) {
  size_t idx = 0;
  if (!enterStep(idx)) {
    return idx < activeStep_;
  }

  const Goal2D goal{x, y};
  const float goalYawRad = math_utils::wrapAngle(math_utils::degToRad(yawDeg));
  evaluateTarget(goal, goalYawRad);

  if (lastOut_.atStepGoal) {
    advanceStep();
    return true;
  }
  return false;
}

bool P2PMission::moveP2PTol(float x, float y, float yawDeg, float posTolM,
                            float yawTolDeg) {
  size_t idx = 0;
  if (!enterStep(idx)) {
    return idx < activeStep_;
  }

  const Goal2D goal{x, y};
  const float goalYawRad = math_utils::wrapAngle(math_utils::degToRad(yawDeg));
  evaluateTargetWithTolerance(goal, goalYawRad, posTolM, yawTolDeg);

  if (lastOut_.atStepGoal) {
    advanceStep();
    return true;
  }
  return false;
}

bool P2PMission::moveP2PCruise(float x, float y, float yawDeg, float posTolM) {
  size_t idx = 0;
  if (!enterStep(idx)) {
    return idx < activeStep_;
  }

  const Goal2D goal{x, y};
  const float goalYawRad = math_utils::wrapAngle(math_utils::degToRad(yawDeg));
  lastGoal_ = goal;
  lastYawRad_ = goalYawRad;
  hasLastGoal_ = true;

  lastOut_.distOut = distCtrl_->computeCruise(pose_, goal, posTolM);
  lastOut_.headOut = headCtrl_->compute(pose_.yawRad, goalYawRad, dt_);
  lastOut_.vel = kinematics_->movingSystem(
      lastOut_.distOut.vr, lastOut_.distOut.phiRad, lastOut_.headOut.omegaRad);
  lastOut_.atStepGoal = lastOut_.distOut.atGoal;
  lastOut_.currentStep = activeStep_;
  lastOut_.sequenceDone = false;

  if (lastOut_.atStepGoal) {
    advanceCruiseStep();
    return true;
  }
  return false;
}

bool P2PMission::evaluateTimedP2P(float x, float y, float yawDeg, float posTolM,
                                  float yawTolDeg) {
  size_t idx = 0;
  if (!enterStep(idx)) {
    return idx < activeStep_;
  }

  const Goal2D goal{x, y};
  const float goalYawRad = math_utils::wrapAngle(math_utils::degToRad(yawDeg));
  // Keep running closed-loop Distance + Heading control toward the target so
  // the robot drives as close as possible while the near-goal timer counts.
  evaluateTargetWithTolerance(goal, goalYawRad, posTolM, yawTolDeg);

  if (lastOut_.atStepGoal) {
    advanceStep();
    return true;
  }

  if (cfg::P2P_NEAR_TIMEOUT_SEC > 0.0f &&
      lastOut_.distOut.distanceError <= cfg::P2P_NEAR_TIMEOUT_POS_M) {
    if (dt_ > 0.0f) {
      nearTimer_ += dt_;
    }
    if (nearTimer_ >= cfg::P2P_NEAR_TIMEOUT_SEC) {
      // Latch the actual settled pose so any trailing holdLast()/waitSec()
      // stays stopped instead of fighting the stalled goal error again.
      lastGoal_ = Goal2D{pose_.x, pose_.y};
      lastYawRad_ = pose_.yawRad;
      hasLastGoal_ = true;
      lastOut_.vel = RobotVelocity{};
      lastOut_.distOut.vr = 0.0f;
      lastOut_.distOut.atGoal = true;
      lastOut_.headOut.omegaDeg = 0.0f;
      lastOut_.headOut.omegaRad = 0.0f;
      lastOut_.headOut.atGoal = true;
      lastOut_.atStepGoal = true;
      advanceStep();
      return true;
    }
  } else {
    nearTimer_ = 0.0f;
  }

  return false;
}

bool P2PMission::moveP2PTimed(float x, float y, float yawDeg) {
  return evaluateTimedP2P(x, y, yawDeg, -1.0f, -1.0f);
}

bool P2PMission::moveP2PTolTimed(float x, float y, float yawDeg, float posTolM,
                                 float yawTolDeg) {
  return evaluateTimedP2P(x, y, yawDeg, posTolM, yawTolDeg);
}

bool P2PMission::rotateTo(float yawDeg) {
  size_t idx = 0;
  if (!enterStep(idx)) {
    return idx < activeStep_;
  }

  if (!stepEntered_) {
    stepGoal_ = Goal2D{pose_.x, pose_.y};
    stepEntered_ = true;
  }

  const float goalYawRad = math_utils::wrapAngle(math_utils::degToRad(yawDeg));
  evaluateTarget(stepGoal_, goalYawRad);

  if (lastOut_.atStepGoal) {
    advanceStep();
    return true;
  }
  return false;
}

bool P2PMission::waitSec(float seconds) {
  size_t idx = 0;
  if (!enterStep(idx)) {
    return idx < activeStep_;
  }

  if (hasLastGoal_) {
    evaluateTarget(lastGoal_, lastYawRad_);
  } else {
    lastOut_ = P2PStepOutput{};
    lastOut_.currentStep = activeStep_;
    lastOut_.atStepGoal = true;
  }

  if (dt_ > 0.0f) {
    waitTimer_ += dt_;
  }
  if (seconds <= 0.0f || waitTimer_ >= seconds) {
    advanceStep();
    return true;
  }
  return false;
}

bool P2PMission::doOnce(void (*action)()) {
  size_t idx = 0;
  if (!enterStep(idx)) {
    return idx < activeStep_;
  }
  if (action != nullptr) {
    action();
  }
  activeStep_++;
  return true;
}

bool P2PMission::led1On() { return doOnce(::led1On); }
bool P2PMission::led1Off() { return doOnce(::led1Off); }
bool P2PMission::led2On() { return doOnce(::led2On); }
bool P2PMission::led2Off() { return doOnce(::led2Off); }
bool P2PMission::led3On() { return doOnce(::led3On); }
bool P2PMission::led3Off() { return doOnce(::led3Off); }
bool P2PMission::ledAllOn() { return doOnce(::ledAllOn); }
bool P2PMission::ledAllOff() { return doOnce(::ledAllOff); }

void P2PMission::holdLast() {
  if (!tickActive_) {
    return;
  }
  finished_ = true;
  if (hasLastGoal_) {
    evaluateTarget(lastGoal_, lastYawRad_);
  } else {
    lastOut_ = P2PStepOutput{};
  }
  lastOut_.currentStep = activeStep_;
  lastOut_.sequenceDone = true;
}

void P2PMission::endTick() {
  if (tickActive_ && !finished_ && cursor_ == activeStep_) {
    finished_ = true;
    lastOut_ = P2PStepOutput{};
    lastOut_.currentStep = activeStep_;
    lastOut_.sequenceDone = true;
  }
  tickActive_ = false;
}
