#pragma once

#include <Arduino.h>
#include <stdint.h>

#include "motor_can.h"

struct MotorCanConfig {
  uint32_t canBaud = 1000000;
  uint8_t boardIdRear = 0x65;
  uint8_t boardIdFront = 0x66;
  float maxSafeRpm = 8000.0f;
  float gearRatio = 19.2f;
  float wheelRadiusM = 0.050f;
  float accelMps2 = 7.0f;
  int8_t wheelSign[4] = {-1, 1, -1, 1};  // FL, FR, RL, RR
  uint32_t txIntervalMs = 20;
  uint32_t interframeGapUs = 350;
  uint32_t rxTimeoutMs = 500;
  uint32_t debugPrintMs = 500;
};

/// FlexCAN_T4 driver for 2 MTDriver Set-A boards (4 wheels) with
/// exponential m/s^2 velocity ramping on the CAN output.
class MotorCanDriver {
 public:
  static constexpr uint8_t NUM_BOARDS = 2;
  static constexpr uint8_t NUM_MOTORS = 4;

  MotorCanDriver();

  void begin(const MotorCanConfig& cfg = MotorCanConfig{});
  void update();

  /// Set target wheel RPMs (before gear ratio & polarity) for exponential ramp.
  void setWheelRpms(float fl, float fr, float rl, float rr);

  /// Advance exponential velocity ramp, update board RPMs, and transmit CAN.
  void sendSpeeds();

  /// Zero all target/current velocities and transmit 0 RPM immediately (E-stop).
  void stopAll();

  /// Check CAN link liveness for a single board (0=Rear, 1=Front).
  bool isBoardConnected(uint8_t boardIdx, uint32_t nowMs) const;

  /// Check CAN link liveness for all configured boards.
  bool isAllConnected(uint32_t nowMs) const;

  /// True when all 4 wheels have settled onto their target velocities.
  bool isRampSettled() const;

  const MotorBoardState& boardState(uint8_t boardIdx) const;

  /// Throttled CAN link & RPM debug print.
  void printDebug(Print& out, uint32_t nowMs);

 private:
  void updateMotorTarget(uint8_t idx, float newMps);
  void stepExponentialVelocity(float dtSec);
  void syncBoardTargetRpms();
  void transmitCurrentSpeeds();
  void sendCanFrame(const CAN_message_t& msg);
  void handleRxFrame(const CAN_message_t& msg);
  static void onCanRxTrampoline(const CAN_message_t& msg);

  static MotorCanDriver* s_instance_;

  MotorCanConfig cfg_{};
  MotorBoardState boards_[NUM_BOARDS];
  float targetMps_[NUM_MOTORS] = {0.0f, 0.0f, 0.0f, 0.0f};
  float currentMps_[NUM_MOTORS] = {0.0f, 0.0f, 0.0f, 0.0f};
  float stepTauS_[NUM_MOTORS] = {0.02f, 0.02f, 0.02f, 0.02f};
  float maxSafeMps_ = 2.18166f;
  uint32_t lastRampUs_ = 0;
  bool hasRampTimestamp_ = false;
  uint32_t lastTxUs_ = 0;
  bool hasSentFrame_ = false;
  uint32_t lastDebugMs_ = 0;
};
