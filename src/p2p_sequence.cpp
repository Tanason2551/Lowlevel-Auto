#include "p2p_sequence.h"

#include "math_utils.h"

P2PStepOutput runP2PStep(DistanceController& distCtrl,
                         HeadingController& headCtrl,
                         const MecanumKinematics& kinematics,
                         const Pose2D& pose, const Goal2D& goal,
                         float goalYawRad, float dt) {
  P2PStepOutput out;
  out.distOut = distCtrl.compute(pose, goal, dt);
  out.headOut = headCtrl.compute(pose.yawRad, goalYawRad, dt);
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
  distCtrl_->reset();
  headCtrl_->reset();
}

void P2PMission::evaluateTarget(const Goal2D& goal, float goalYawRad) {
  lastGoal_ = goal;
  lastYawRad_ = goalYawRad;
  hasLastGoal_ = true;

  lastOut_ = runP2PStep(*distCtrl_, *headCtrl_, *kinematics_, pose_, goal,
                        goalYawRad, dt_);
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
