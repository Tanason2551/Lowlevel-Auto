#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

#include "distance_control.h"
#include "heading_control.h"
#include "joy_drive.h"
#include "kinematics.h"

class LedBank;
class MotorCanDriver;
class Ros1SerialRx;
struct JOY;

enum class DriveMode { JOY, DISTANCE };

struct P2PInputState {
  Pose2D pose{};
  Goal2D goal{};
  float goalYawRad = 0.0f;
  bool motionEnabled = false;
};

struct TelemetrySnapshot {
  DriveMode driveMode = DriveMode::JOY;
  bool joyLinkAlive = false;
  bool hlLinkAlive = false;
  bool motionEnabled = false;
  bool squareP2PActive = false;
  bool joyFieldCentric = true;
  size_t p2pStep = 0;
  bool p2pDone = false;
  Pose2D pose{};
  RobotVelocity vel{};
  DistanceControlOutput distOut{};
  HeadingControlOutput headOut{};
  JoyDriveOutput joyOut{};
};

struct SerialContext {
  P2PInputState* inputState = nullptr;
  DriveMode* driveMode = nullptr;
  const JOY* joy = nullptr;
  const Ros1SerialRx* rosRx = nullptr;
  HeadingController* headingCtrl = nullptr;
  LedBank* leds = nullptr;
  void (*setDriveMode)(DriveMode nextMode) = nullptr;
  void (*stopAll)() = nullptr;
  void (*resetP2P)() = nullptr;
};

namespace debug_serial {

/// Print Teensy CrashReport (if available) and boot header.
void printBootBanner(Print& out);

/// Print setup completion message and interactive command menu.
void printBootComplete(Print& out);

/// Print list of Serial Monitor commands.
void printHelp(Print& out);

/// Print mode transition notification ([MODE] Switched to ...).
void printModeChanged(Print& out, DriveMode mode);

/// Print notification when joystick Cross button stops DISTANCE mode.
void printJoyStoppedDistance(Print& out);

/// Print notification when Option toggles JOY Field-Centric vs Robot-Centric.
void printJoyFrameChanged(Print& out, bool fieldCentric);

/// Non-blocking Serial Monitor command reader and dispatcher.
void pollCommands(Stream& port, Print& out, SerialContext& ctx);

/// Enable/disable periodic 500 ms status printing (LED heartbeat still ticks).
void setPeriodicEnabled(bool enabled);
bool isPeriodicEnabled();

/// Print periodic [JOY]/[DIST] + [CAN] status every DEBUG_PRINT_MS.
/// Returns true on each period tick (even if periodic printing is muted).
bool printPeriodicStatus(Print& out, uint32_t nowMs,
                         const TelemetrySnapshot& snap,
                         MotorCanDriver& canMotor);

/// Print detailed joystick state (link, buttons, mapped axes).
void printJoyDebug(Print& out, const JOY& joy, uint32_t nowMs);

/// Print full decoded ROS1 FRAME_HIGH_2_LOW summary (or waiting notice).
void printRosSummary(Print& out, const Ros1SerialRx& rosRx);

}  // namespace debug_serial
