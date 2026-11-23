#include <Arduino.h>

#include <LedBank.h>
#include <joy.h>
#include <motor_can_driver.h>
#include <ros1_serial_rx.h>

#include "config.h"
#include "debug_serial.h"
#include "distance_control.h"
#include "heading_control.h"
#include "joy_drive.h"
#include "kinematics.h"
#include "math_utils.h"
#include "p2p_sequence.h"
#include "robot_runtime.h"

// ============================================================================
// Core Modules (Separated into dedicated files)
// ============================================================================
static DistanceController distanceCtrl(cfg::DIST_KP, cfg::DIST_KI, cfg::DIST_KD,
                                       cfg::DIST_INTEGRAL_LIMIT,
                                       cfg::MAX_LINEAR_VEL,
                                       cfg::POS_TOLERANCE_M);

static HeadingController headingCtrl(cfg::HEAD_KP, cfg::HEAD_KI, cfg::HEAD_KD,
                                     cfg::HEAD_INTEGRAL_LIMIT_DEG,
                                     cfg::MAX_ANGULAR_VEL_DEG,
                                     cfg::YAW_TOLERANCE_DEG);

static JoyDriveController joyDrive(
    cfg::JOY_MAX_LINEAR_VEL,
    math_utils::degToRad(cfg::JOY_MAX_ANGULAR_VEL_DEG),
    math_utils::degToRad(cfg::JOY_BTN_ANGULAR_VEL_DEG), cfg::JOY_SIGN_VX,
    cfg::JOY_SIGN_VY, cfg::JOY_SIGN_OMEGA);

static MecanumKinematics kinematics(cfg::WHEEL_RADIUS, cfg::HALF_LENGTH_X,
                                    cfg::HALF_WIDTH_Y, cfg::MAX_WHEEL_RPM);

static MotorCanDriver canMotor;
static Ros1SerialRx rosRx;
static LedOutput ledOutputs[] = {
    LedOutput(cfg::LED_PINS[0], cfg::LED_ACTIVE_HIGH),
    LedOutput(cfg::LED_PINS[1], cfg::LED_ACTIVE_HIGH),
    LedOutput(cfg::LED_PINS[2], cfg::LED_ACTIVE_HIGH),
};
static LedBank ledBank(ledOutputs, sizeof(ledOutputs) / sizeof(ledOutputs[0]));

static DriveMode driveMode = DriveMode::JOY;
static P2PInputState inputState;
static SerialContext serialCtx;
static P2PMission squareMission;
static bool joyFieldCentric = cfg::JOY_FIELD_CENTRIC_DEFAULT;

static bool isWheelRpmZero(const WheelRPM& rpm) {
  return fabsf(rpm.fl) < 1e-3f && fabsf(rpm.fr) < 1e-3f &&
         fabsf(rpm.rl) < 1e-3f && fabsf(rpm.rr) < 1e-3f;
}

static void resetP2PControllers() {
  distanceCtrl.reset();
  headingCtrl.reset();
}

static void stopAllMotion() {
  inputState.motionEnabled = false;
  squareMission.reset();
  resetP2PControllers();
  joyDrive.reset();
  canMotor.stopAll();
}

static void setDriveMode(DriveMode nextMode) {
  if (driveMode == nextMode) {
    return;
  }
  driveMode = nextMode;
  stopAllMotion();
  debug_serial::printModeChanged(Serial, driveMode);
}

static bool readHighLevelPose(uint32_t nowMs, Pose2D& poseOut) {
  if (!rosRx.isLinkAlive(nowMs, cfg::HL_TIMEOUT_MS)) {
    return false;
  }
  float xM = 0.0f;
  float yM = 0.0f;
  float yawRad = 0.0f;
  rosRx.robotPose(xM, yM, yawRad);
  poseOut.x = xM;
  poseOut.y = yM;
  poseOut.yawRad =
      math_utils::wrapAngle(yawRad * static_cast<float>(cfg::HL_YAW_SIGN));
  return true;
}

static void initPoseAndGoalSource() {
  inputState = P2PInputState{};
  rosRx.begin(Serial1, cfg::HL_SERIAL_BAUD);
}

static void updatePoseAndGoal(uint32_t nowMs, Pose2D& poseOut, Goal2D& goalOut,
                              float& goalYawOut, bool& enabledOut) {
  const bool hlAlive = readHighLevelPose(nowMs, inputState.pose);
  poseOut = inputState.pose;
  goalOut = inputState.goal;
  goalYawOut = inputState.goalYawRad;
  enabledOut = inputState.motionEnabled && hlAlive;
}

static void handleJoyModeButtons(uint32_t nowMs) {
  static bool prevOption = false;
  const bool alive = joy.isLinkAlive(nowMs);
  const bool optionNow = alive && (driveMode == DriveMode::JOY) && joy.option;

  if (optionNow && !prevOption) {
    joyFieldCentric = !joyFieldCentric;
    debug_serial::printJoyFrameChanged(Serial, joyFieldCentric);
  }
  prevOption = optionNow;

  if (alive && joy.cross && driveMode == DriveMode::DISTANCE &&
      inputState.motionEnabled) {
    inputState.motionEnabled = false;
    resetP2PControllers();
    canMotor.stopAll();
    debug_serial::printJoyStoppedDistance(Serial);
  }
}

// ============================================================================
// Setup & 100 Hz Control Loop
// ============================================================================
void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  Serial.begin(115200);
  const uint32_t startMs = millis();
  while (!Serial && (millis() - startMs < 1500)) {
  }

  debug_serial::printBootBanner(Serial);

  JoyConfig joyCfg;
  joyCfg.baud = cfg::JOY_BAUD;
  joyCfg.timeoutMs = cfg::JOY_TIMEOUT_MS;
  joyCfg.lxOffset = cfg::JOY_LX_OFFSET;
  joyCfg.lyOffset = cfg::JOY_LY_OFFSET;
  joyCfg.rxOffset = cfg::JOY_RX_OFFSET;
  joyCfg.ryOffset = cfg::JOY_RY_OFFSET;
  joy.init(joyCfg);

  joyDrive.setBoostLimits(
      cfg::JOY_BOOST_MAX_LINEAR_VEL,
      math_utils::degToRad(cfg::JOY_BOOST_MAX_ANGULAR_VEL_DEG),
      cfg::JOY_TRIGGER_OFFSET);
  joyDrive.setStopSettleSec(cfg::JOY_STOP_SETTLE_SEC);

  KinematicCompensation kinComp;
  kinComp.scaleVx = cfg::KIN_SCALE_VX;
  kinComp.scaleVy = cfg::KIN_SCALE_VY;
  kinComp.scaleOmega = cfg::KIN_SCALE_OMEGA;
  kinComp.corOffsetXM = cfg::KIN_COR_OFFSET_X_M;
  kinComp.corOffsetYM = cfg::KIN_COR_OFFSET_Y_M;
  kinComp.rotLeadSec = cfg::KIN_ROT_LEAD_SEC;
  for (uint8_t i = 0; i < 4; i++) {
    kinComp.wheelScale[i] = cfg::KIN_WHEEL_SCALE[i];
  }
  kinematics.setCompensation(kinComp);

  MotorCanConfig canCfg;
  canCfg.canBaud = cfg::CAN_BAUD;
  canCfg.boardIdRear = cfg::BOARD_ID_REAR;
  canCfg.boardIdFront = cfg::BOARD_ID_FRONT;
  canCfg.maxSafeRpm = cfg::MAX_SAFE_CAN_RPM;
  canCfg.gearRatio = cfg::GEAR_RATIO;
  canCfg.wheelRadiusM = cfg::WHEEL_RADIUS;
  canCfg.accelMps2 = cfg::MOTOR_CAN_ACCEL_MPS2;
  for (uint8_t i = 0; i < 4; i++) {
    canCfg.wheelSign[i] = cfg::WHEEL_SIGN[i];
  }
  canCfg.txIntervalMs = cfg::CAN_TX_INTERVAL_MS;
  canCfg.interframeGapUs = cfg::MIN_INTERFRAME_GAP_US;
  canCfg.rxTimeoutMs = cfg::CAN_RX_TIMEOUT_MS;
  canCfg.debugPrintMs = cfg::DEBUG_PRINT_MS;
  canMotor.begin(canCfg);
  ledBank.begin();

  initPoseAndGoalSource();

  serialCtx.inputState = &inputState;
  serialCtx.driveMode = &driveMode;
  serialCtx.joy = &joy;
  serialCtx.rosRx = &rosRx;
  serialCtx.headingCtrl = &headingCtrl;
  serialCtx.leds = &ledBank;
  serialCtx.setDriveMode = setDriveMode;
  serialCtx.stopAll = stopAllMotion;
  serialCtx.resetP2P = resetP2PControllers;

  debug_serial::printBootComplete(Serial);
}

void loop() {
  canMotor.update();
  rosRx.update();
  debug_serial::pollCommands(Serial, Serial, serialCtx);

  static uint32_t lastControlUs = micros();
  static uint32_t lastCanTxMs = 0;
  static RobotVelocity lastVel{};
  static DistanceControlOutput lastDistOut{};
  static HeadingControlOutput lastHeadOut{};
  static JoyDriveOutput lastJoyOut{};
  static WheelRPM lastRpm{};
  static bool wasSquareP2P = false;
  static bool wasJoyZero = true;

  const uint32_t nowUs = micros();
  const uint32_t nowMs = millis();

  handleJoyModeButtons(nowMs);
  const bool joyAlive = joy.isLinkAlive(nowMs);
  const bool squareP2PActive =
      (driveMode == DriveMode::JOY) && joyAlive && joy.square;

  if (nowUs - lastControlUs >= cfg::CONTROL_PERIOD_US) {
    const float dt = static_cast<float>(nowUs - lastControlUs) * 1e-6f;
    lastControlUs = nowUs;

    if (driveMode == DriveMode::JOY) {
      if (squareP2PActive) {
        if (!wasSquareP2P) {
          squareMission.reset();
          resetP2PControllers();
          joyDrive.reset();
        }
        if (readHighLevelPose(nowMs, inputState.pose)) {
          squareMission.beginTick(inputState.pose, distanceCtrl, headingCtrl,
                                  kinematics, dt);
          RobotRuntime(squareMission, &ledBank);
          squareMission.endTick();
          const P2PStepOutput& p2pOut = squareMission.output();
          lastVel = p2pOut.vel;
          lastDistOut = p2pOut.distOut;
          lastHeadOut = p2pOut.headOut;
          lastRpm = kinematics.inverseKinematics(lastVel);
        } else {
          lastVel = RobotVelocity{};
          lastDistOut = DistanceControlOutput{};
          lastHeadOut = HeadingControlOutput{};
          lastRpm = WheelRPM{};
          resetP2PControllers();
        }
      } else {
        if (wasSquareP2P) {
          squareMission.reset();
          resetP2PControllers();
          joyDrive.reset();
        }
        Pose2D hlPose;
        const bool hlAlive = readHighLevelPose(nowMs, hlPose);
        const JoyAxesInput joyIn{joy._Lx, joy._Ly, joy._Ry, joy.L1,
                                 joy.R1,  joyAlive, joy.L2,  joy.R2};
        lastJoyOut = joyDrive.computeWithHeading(
            joyIn, hlPose.yawRad, hlAlive, headingCtrl, dt,
            canMotor.isRampSettled(), joyFieldCentric);
        lastVel = lastJoyOut.vel;
        lastRpm = kinematics.inverseKinematics(lastVel);
      }
      wasSquareP2P = squareP2PActive;
    } else {
      wasSquareP2P = false;
      Pose2D pose;
      Goal2D goal;
      float goalYawRad = 0.0f;
      bool motionEnabled = false;
      updatePoseAndGoal(nowMs, pose, goal, goalYawRad, motionEnabled);

      if (!motionEnabled) {
        lastVel = RobotVelocity{};
        lastDistOut = DistanceControlOutput{};
        lastHeadOut = HeadingControlOutput{};
        lastRpm = WheelRPM{};
        resetP2PControllers();
      } else {
        const P2PStepOutput stepOut =
            runP2PStep(distanceCtrl, headingCtrl, kinematics, pose, goal,
                       goalYawRad, dt);
        lastDistOut = stepOut.distOut;
        lastHeadOut = stepOut.headOut;
        lastVel = stepOut.vel;
        lastRpm = kinematics.inverseKinematics(lastVel);
      }
    }

    const bool joyZeroStop = (driveMode == DriveMode::JOY) &&
                             !squareP2PActive && isWheelRpmZero(lastRpm);
    if (joyZeroStop) {
      if (!wasJoyZero) {
        canMotor.stopAll();
        lastCanTxMs = nowMs;
      } else {
        canMotor.setWheelRpms(0.0f, 0.0f, 0.0f, 0.0f);
      }
      wasJoyZero = true;
    } else {
      wasJoyZero = false;
      canMotor.setWheelRpms(lastRpm.fl, lastRpm.fr, lastRpm.rl, lastRpm.rr);
    }
  }

  if (nowMs - lastCanTxMs >= cfg::CAN_TX_INTERVAL_MS) {
    lastCanTxMs = nowMs;
    canMotor.sendSpeeds();
  }

  TelemetrySnapshot snap;
  snap.driveMode = driveMode;
  snap.joyLinkAlive = joyAlive;
  snap.hlLinkAlive = rosRx.isLinkAlive(nowMs, cfg::HL_TIMEOUT_MS);
  snap.motionEnabled = inputState.motionEnabled;
  snap.squareP2PActive = squareP2PActive;
  snap.joyFieldCentric = joyFieldCentric;
  snap.p2pStep = squareMission.activeStep();
  snap.p2pDone = squareMission.isFinished();
  snap.pose = inputState.pose;
  snap.vel = lastVel;
  snap.distOut = lastDistOut;
  snap.headOut = lastHeadOut;
  snap.joyOut = lastJoyOut;

  if (debug_serial::printPeriodicStatus(Serial, nowMs, snap, canMotor)) {
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }
}
