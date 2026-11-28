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
  int8_t wheelSign[4] = {-1, 1, -1, 1};  // FL, FR, RL, RR
  uint32_t txIntervalMs = 20;
  uint32_t interframeGapUs = 350;
  uint32_t rxTimeoutMs = 500;
  uint32_t debugPrintMs = 500;
};

/// FlexCAN_T4 driver for 2 MTDriver Set-A boards (4 wheels) sending direct
/// wheel RPM commands (velocity ramping lives in robot frame before IK).
class MotorCanDriver {
 public:
  static constexpr uint8_t NUM_BOARDS = 2;
  static constexpr uint8_t NUM_MOTORS = 4;

  MotorCanDriver();

  void begin(const MotorCanConfig& cfg = MotorCanConfig{});
  void update();

  /// Set wheel RPMs directly (converted by gear ratio & polarity for CAN TX).
  void setWheelRpms(float fl, float fr, float rl, float rr);

  /// Transmit the latest motor RPM targets over CAN.
  void sendSpeeds();

  /// Zero all wheel RPM targets and transmit 0 RPM immediately (E-stop).
  void stopAll();

  /// Check CAN link liveness for a single board (0=Rear, 1=Front).
  bool isBoardConnected(uint8_t boardIdx, uint32_t nowMs) const;

  /// Check CAN link liveness for all configured boards.
  bool isAllConnected(uint32_t nowMs) const;

  const MotorBoardState& boardState(uint8_t boardIdx) const;

  /// Throttled CAN link & RPM debug print.
  void printDebug(Print& out, uint32_t nowMs);

 private:
  void syncZeroRpms();
  void transmitCurrentSpeeds();
  void sendCanFrame(const CAN_message_t& msg);
  void handleRxFrame(const CAN_message_t& msg);
  static void onCanRxTrampoline(const CAN_message_t& msg);

  static MotorCanDriver* s_instance_;

  MotorCanConfig cfg_{};
  MotorBoardState boards_[NUM_BOARDS];
  uint32_t lastTxUs_ = 0;
  bool hasSentFrame_ = false;
  uint32_t lastDebugMs_ = 0;
};
