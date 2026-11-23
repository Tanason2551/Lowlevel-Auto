#pragma once

#include <stddef.h>

#include "distance_control.h"
#include "heading_control.h"
#include "kinematics.h"

struct P2PStepOutput {
  RobotVelocity vel{};
  DistanceControlOutput distOut{};
  HeadingControlOutput headOut{};
  size_t currentStep = 0;  // 0-based active step index
  bool atStepGoal = false;
  bool sequenceDone = false;
};

/// Single-goal P2P evaluation (reused by both DISTANCE mode and P2PMission).
P2PStepOutput runP2PStep(DistanceController& distCtrl,
                         HeadingController& headCtrl,
                         const MecanumKinematics& kinematics,
                         const Pose2D& pose, const Goal2D& goal,
                         float goalYawRad, float dt);

/// Single-goal P2P evaluation with custom stop tolerances (m, deg; < 0 uses controller defaults).
P2PStepOutput runP2PStepWithTolerance(DistanceController& distCtrl,
                                      HeadingController& headCtrl,
                                      const MecanumKinematics& kinematics,
                                      const Pose2D& pose, const Goal2D& goal,
                                      float goalYawRad, float dt,
                                      float posToleranceM,
                                      float yawToleranceDeg);

/// Non-blocking sequential P2P mission runner with no fixed waypoint cap.
/// Users write or chain moveP2P() / rotateTo() / waitSec() calls in order
/// inside a 100 Hz runtime function such as RobotRuntime().
class P2PMission {
 public:
  void reset();
  void beginTick(const Pose2D& pose, DistanceController& distCtrl,
                 HeadingController& headCtrl,
                 const MecanumKinematics& kinematics, float dt);

  /// Move and rotate to (x, y, yawDeg). Returns true once reached.
  bool moveP2P(float x, float y, float yawDeg);

  /// Move and rotate to (x, y, yawDeg) with custom stop tolerances (m, deg)
  /// using the configured controller speeds. Returns true once reached.
  bool moveP2PTol(float x, float y, float yawDeg, float posTolM,
                  float yawTolDeg);

  /// Cruise through (x, y, yawDeg) at configured speed without decelerating on
  /// approach; advances immediately once distanceError <= posTolM (< 0 uses default).
  bool moveP2PCruise(float x, float y, float yawDeg, float posTolM = -1.0f);

  /// Move and rotate to (x, y, yawDeg) while actively driving as close as possible;
  /// cuts off and advances if stuck within cfg::P2P_NEAR_TIMEOUT_POS_M for
  /// cfg::P2P_NEAR_TIMEOUT_SEC.
  bool moveP2PTimed(float x, float y, float yawDeg);

  /// Custom-tolerance P2P with the same near-goal cut-off timer from config.h.
  bool moveP2PTolTimed(float x, float y, float yawDeg, float posTolM,
                       float yawTolDeg);

  /// Rotate in place at the pose captured on entry to this step.
  bool rotateTo(float yawDeg);

  /// Hold current target for seconds before advancing to the next step.
  bool waitSec(float seconds);

  /// Run an instant one-shot action once at this exact sequence position.
  bool doOnce(void (*action)());

  /// One-shot LED step wrappers for sequential use inside RobotRuntime().
  bool led1On();
  bool led1Off();
  bool led2On();
  bool led2Off();
  bool led3On();
  bool led3Off();
  bool ledAllOn();
  bool ledAllOff();

  /// Hold the final target once all previous steps have completed.
  void holdLast();

  /// Finalize the current tick (marks done if all steps completed without holdLast).
  void endTick();

  const P2PStepOutput& output() const { return lastOut_; }
  size_t activeStep() const { return activeStep_; }
  bool isFinished() const { return finished_; }

 private:
  bool enterStep(size_t& outIdx);
  void advanceStep();
  void advanceCruiseStep();
  void evaluateTarget(const Goal2D& goal, float goalYawRad);
  void evaluateTargetWithTolerance(const Goal2D& goal, float goalYawRad,
                                   float posTolM, float yawTolDeg);
  bool evaluateTimedP2P(float x, float y, float yawDeg, float posTolM,
                        float yawTolDeg);

  DistanceController* distCtrl_ = nullptr;
  HeadingController* headCtrl_ = nullptr;
  const MecanumKinematics* kinematics_ = nullptr;
  Pose2D pose_{};
  float dt_ = 0.0f;

  bool tickActive_ = false;
  size_t cursor_ = 0;
  size_t activeStep_ = 0;
  bool stepEntered_ = false;
  Goal2D stepGoal_{};
  float waitTimer_ = 0.0f;
  float nearTimer_ = 0.0f;

  bool hasLastGoal_ = false;
  Goal2D lastGoal_{};
  float lastYawRad_ = 0.0f;
  bool finished_ = false;
  P2PStepOutput lastOut_{};
};
