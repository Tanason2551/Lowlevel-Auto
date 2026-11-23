#include "debug_serial.h"

#include <stdlib.h>
#include <string.h>

#include <LedBank.h>
#include <joy.h>
#include <motor_can_driver.h>
#include <ros1_serial_rx.h>

#include "config.h"
#include "math_utils.h"

namespace debug_serial {

namespace {
bool s_periodicEnabled = true;
uint32_t s_lastPeriodicMs = 0;

void printHeadingGains(Print& out, const HeadingController& ctrl) {
  out.print(F("[HPID] kp="));
  out.print(ctrl.kp(), 3);
  out.print(F(" ki="));
  out.print(ctrl.ki(), 3);
  out.print(F(" kd="));
  out.println(ctrl.kd(), 3);
}

void printHighLevelSource(Print& out, const TelemetrySnapshot& snap) {
  out.print(F("hl="));
  out.print(snap.hlLinkAlive ? F("OK") : F("LOST"));
}

void printP2PTargets(Print& out, const TelemetrySnapshot& snap,
                     bool includeRates) {
  out.print(F(" pose=("));
  out.print(snap.pose.x, 2);
  out.print(',');
  out.print(snap.pose.y, 2);
  out.print(',');
  out.print(math_utils::radToDeg(snap.pose.yawRad), 1);
  out.print(F(") S="));
  out.print(snap.distOut.distanceError, 3);
  out.print(F("m phi="));
  out.print(math_utils::radToDeg(snap.distOut.phiRad), 1);
  out.print(F("deg "));
  if (includeRates) {
    out.print(F("Vr="));
    out.print(snap.distOut.vr, 2);
    out.print(' ');
  }
  out.print(F("eYaw="));
  out.print(snap.headOut.yawErrorDeg, 1);
  out.print(F("deg "));
  if (includeRates) {
    out.print(F("w="));
    out.print(snap.headOut.omegaDeg, 1);
    out.print(' ');
  }
}

enum class LedAction { kInvalid, kOn, kOff, kToggle };

LedAction parseLedAction(const char* token) {
  if (strcasecmp(token, "on") == 0 || strcmp(token, "1") == 0 ||
      strcasecmp(token, "high") == 0) {
    return LedAction::kOn;
  }
  if (strcasecmp(token, "off") == 0 || strcmp(token, "0") == 0 ||
      strcasecmp(token, "low") == 0) {
    return LedAction::kOff;
  }
  if (strcasecmp(token, "toggle") == 0 || strcasecmp(token, "t") == 0) {
    return LedAction::kToggle;
  }
  return LedAction::kInvalid;
}

void handleLedCommand(char* args, Print& out, LedBank& leds) {
  char* tokTarget = strtok(args, " \t");
  char* tokAction = strtok(nullptr, " \t");
  char* tokExtra = strtok(nullptr, " \t");
  if (tokTarget == nullptr || tokAction == nullptr || tokExtra != nullptr) {
    out.println(F("[ERR] Usage: led [<pin|all> <on|off|toggle>]"));
    return;
  }

  const LedAction action = parseLedAction(tokAction);
  if (action == LedAction::kInvalid) {
    out.println(F("[ERR] Invalid LED action. Use on, off, 1, 0, or toggle"));
    return;
  }

  if (strcasecmp(tokTarget, "all") == 0) {
    if (action == LedAction::kToggle) {
      leds.toggleAll();
    } else {
      leds.setAll(action == LedAction::kOn);
    }
    leds.printStatus(out);
    return;
  }

  char* endPtr = nullptr;
  const long pin = strtol(tokTarget, &endPtr, 10);
  if (*tokTarget == '\0' || *endPtr != '\0' || pin < 0 || pin > 255) {
    out.println(F("[ERR] Usage: led <pin|all> <on|off|toggle>"));
    return;
  }

  const uint8_t pinU8 = static_cast<uint8_t>(pin);
  const bool ok = (action == LedAction::kToggle)
                      ? leds.toggleByPin(pinU8)
                      : leds.setByPin(pinU8, action == LedAction::kOn);
  if (!ok) {
    out.print(F("[ERR] Unknown LED pin. "));
    leds.printStatus(out);
    return;
  }

  const LedOutput* led = leds.findByPin(pinU8);
  out.print(F("[LED] Pin "));
  out.print(pinU8);
  out.print(F(" -> "));
  out.println((led != nullptr && led->isOn()) ? F("ON") : F("OFF"));
}

void handleCommandLine(char* line, Print& out, SerialContext& ctx) {
  while (*line == ' ' || *line == '\t') {
    line++;
  }
  if (*line == '\0') {
    return;
  }

  if (strcmp(line, "h") == 0 || strcmp(line, "?") == 0) {
    printHelp(out);
  } else if (strcmp(line, "0") == 0 || strcasecmp(line, "stop") == 0) {
    if (ctx.stopAll != nullptr) {
      ctx.stopAll();
    }
    out.println(F("[CMD] Stop -> 0 RPM sent"));
  } else if (strcasecmp(line, "mode joy") == 0) {
    if (ctx.setDriveMode != nullptr) {
      ctx.setDriveMode(DriveMode::JOY);
    }
  } else if (strcasecmp(line, "mode dist") == 0) {
    if (ctx.setDriveMode != nullptr) {
      ctx.setDriveMode(DriveMode::DISTANCE);
    }
  } else if (strncmp(line, "dbg ", 4) == 0) {
    setPeriodicEnabled(atoi(line + 4) != 0);
    out.print(F("[CMD] Periodic debug print: "));
    out.println(s_periodicEnabled ? F("ON") : F("OFF"));
  } else if (strcasecmp(line, "joy") == 0) {
    if (ctx.joy != nullptr) {
      printJoyDebug(out, *ctx.joy, millis());
    }
  } else if (strcasecmp(line, "ros") == 0) {
    if (ctx.rosRx != nullptr) {
      printRosSummary(out, *ctx.rosRx);
    }
  } else if (strcasecmp(line, "led") == 0) {
    if (ctx.leds != nullptr) {
      ctx.leds->printStatus(out);
    }
  } else if (strncasecmp(line, "led ", 4) == 0) {
    if (ctx.leds != nullptr) {
      handleLedCommand(line + 4, out, *ctx.leds);
    }
  } else if (strcasecmp(line, "hpid") == 0) {
    if (ctx.headingCtrl != nullptr) {
      printHeadingGains(out, *ctx.headingCtrl);
    }
  } else if (strncasecmp(line, "hpid ", 5) == 0) {
    if (ctx.headingCtrl == nullptr) {
      return;
    }
    char* p1 = nullptr;
    char* p2 = nullptr;
    char* p3 = nullptr;
    const float kp = strtof(line + 5, &p1);
    const float ki = (p1 != line + 5) ? strtof(p1, &p2) : 0.0f;
    const float kd = (p2 != p1) ? strtof(p2, &p3) : 0.0f;
    if (p1 == line + 5 || p2 == p1 || p3 == p2 || kp < 0.0f || ki < 0.0f ||
        kd < 0.0f) {
      out.println(F("[ERR] Usage: hpid [kp ki kd] (>= 0)"));
      return;
    }
    ctx.headingCtrl->setGains(kp, ki, kd);
    ctx.headingCtrl->reset();
    printHeadingGains(out, *ctx.headingCtrl);
  } else if (strncmp(line, "g ", 2) == 0) {
    if (ctx.inputState == nullptr) {
      return;
    }
    char* p1 = nullptr;
    char* p2 = nullptr;
    char* p3 = nullptr;
    const float gx = strtof(line + 2, &p1);
    const float gy = (p1 != line + 2) ? strtof(p1, &p2) : 0.0f;
    if (p1 == line + 2 || p2 == p1) {
      out.println(F("[ERR] Usage: g <x> <y> [yaw_deg]"));
      return;
    }

    const float gyawDeg = strtof(p2, &p3);
    if (p3 != p2) {
      ctx.inputState->goalYawRad =
          math_utils::wrapAngle(math_utils::degToRad(gyawDeg));
    }

    ctx.inputState->goal.x = gx;
    ctx.inputState->goal.y = gy;
    ctx.inputState->motionEnabled = true;
    out.print(F("[CMD] Goal=("));
    out.print(gx, 2);
    out.print(',');
    out.print(gy, 2);
    out.print(F(", "));
    out.print(math_utils::radToDeg(ctx.inputState->goalYawRad), 1);
    out.println(F(" deg) motion=ON"));
  } else if (strncmp(line, "yaw ", 4) == 0) {
    if (ctx.inputState == nullptr) {
      return;
    }
    char* p1 = nullptr;
    const float targetDeg = strtof(line + 4, &p1);
    if (p1 == line + 4) {
      out.println(F("[ERR] Usage: yaw <deg>"));
      return;
    }
    ctx.inputState->goal.x = ctx.inputState->pose.x;
    ctx.inputState->goal.y = ctx.inputState->pose.y;
    ctx.inputState->goalYawRad =
        math_utils::wrapAngle(math_utils::degToRad(targetDeg));
    ctx.inputState->motionEnabled = true;
    out.print(F("[CMD] Rotate in place -> yaw="));
    out.print(math_utils::radToDeg(ctx.inputState->goalYawRad), 1);
    out.println(F(" deg"));
  } else {
    out.print(F("[ERR] Unknown cmd: "));
    out.println(line);
  }
}
}  // namespace

void printBootBanner(Print& out) {
  if (CrashReport) {
    out.print(CrashReport);
  }
  out.println(F("[BOOT] Serial ready, initializing drivers..."));
}

void printBootComplete(Print& out) {
  printHelp(out);
  out.println(F("[BOOT] Setup complete"));
}

void printHelp(Print& out) {
  out.println(F("\n=== Mecanum Joy + P2P (Distance & Heading) Console ==="));
  out.println(F("  mode joy / mode dist   : Switch mode (default: JOY)"));
  out.println(F("  g <x> <y> [yaw_deg]    : Set goal (m, m, optional deg)"));
  out.println(F("  yaw <deg>              : Rotate in place to yaw (deg)"));
  out.println(F("  hpid [kp ki kd]        : Get/set HeadingController PID gains"));
  out.println(F("  dbg <0|1>              : Toggle 500ms periodic serial output"));
  out.println(F("  joy                    : Print current joystick axes/buttons"));
  out.println(F("  ros                    : Print latest ROS1 frame summary"));
  out.println(F("  led [pin|all on|off|t] : Show or control LED outputs (37, 36, 33)"));
  out.println(F("  0 / stop               : Stop all motors immediately"));
  out.println(F("  h                      : Show this help"));
}

void printModeChanged(Print& out, DriveMode mode) {
  out.print(F("[MODE] Switched to "));
  out.println(mode == DriveMode::JOY ? F("JOY") : F("DISTANCE"));
}

void printJoyStoppedDistance(Print& out) {
  out.println(F("[JOY] Cross pressed -> DISTANCE stopped"));
}

void printJoyFrameChanged(Print& out, bool fieldCentric) {
  out.print(F("[JOY] Drive frame switched to "));
  out.println(fieldCentric ? F("FIELD") : F("ROBOT"));
}

void pollCommands(Stream& port, Print& out, SerialContext& ctx) {
  static char buf[64];
  static size_t idx = 0;

  while (port.available() > 0) {
    const char c = static_cast<char>(port.read());
    if (c == '\r' || c == '\n') {
      if (idx > 0) {
        buf[idx] = '\0';
        handleCommandLine(buf, out, ctx);
        idx = 0;
      }
    } else if (idx + 1 < sizeof(buf)) {
      buf[idx++] = c;
    }
  }
}

void setPeriodicEnabled(bool enabled) {
  s_periodicEnabled = enabled;
}

bool isPeriodicEnabled() {
  return s_periodicEnabled;
}

bool printPeriodicStatus(Print& out, uint32_t nowMs,
                         const TelemetrySnapshot& snap,
                         MotorCanDriver& canMotor) {
  if (nowMs - s_lastPeriodicMs < cfg::DEBUG_PRINT_MS) {
    return false;
  }
  s_lastPeriodicMs = nowMs;

  if (!s_periodicEnabled) {
    return true;
  }

  if (snap.driveMode == DriveMode::JOY && snap.squareP2PActive) {
    out.print(F("[JOY-P2P] step="));
    out.print(static_cast<unsigned long>(snap.p2pStep + 1));
    out.print(' ');
    printHighLevelSource(out, snap);
    printP2PTargets(out, snap, false);
    out.print(F("done="));
    out.print(snap.p2pDone ? F("YES ") : F("NO "));
  } else if (snap.driveMode == DriveMode::JOY) {
    out.print(F("[JOY] link="));
    out.print(snap.joyLinkAlive ? F("OK") : F("LOST"));
    out.print(' ');
    printHighLevelSource(out, snap);
    out.print(F(" frame="));
    out.print((snap.joyFieldCentric && snap.hlLinkAlive) ? F("FIELD")
                                                         : F("ROBOT"));
    out.print(F(" vx="));
    out.print(snap.vel.vx, 2);
    out.print(F(" vy="));
    out.print(snap.vel.vy, 2);
    out.print(F(" w="));
    out.print(math_utils::radToDeg(snap.vel.omega), 1);
    out.print(F("deg/s "));
    if (snap.joyOut.headingActive) {
      out.print(F("tYaw="));
      out.print(math_utils::radToDeg(snap.joyOut.targetYawRad), 1);
      out.print(F("deg eYaw="));
      out.print(snap.joyOut.yawErrorDeg, 1);
      out.print(F("deg "));
    } else {
      out.print(F("(open) "));
    }
  } else {
    out.print(F("[DIST] "));
    printHighLevelSource(out, snap);
    out.print(F(" en="));
    out.print(snap.motionEnabled ? 1 : 0);
    printP2PTargets(out, snap, true);
    out.print(F("goal="));
    out.print((snap.distOut.atGoal && snap.headOut.atGoal) ? F("YES ")
                                                            : F("NO "));
  }

  canMotor.printDebug(out, nowMs);
  return true;
}

void printJoyDebug(Print& out, const JOY& joy, uint32_t nowMs) {
  out.print(F("[JOY DEBUG] link="));
  out.print(joy.isLinkAlive(nowMs) ? F("OK") : F("LOST"));
  out.print(F(" L1="));
  out.print(joy.L1 ? 1 : 0);
  out.print(F(" R1="));
  out.print(joy.R1 ? 1 : 0);
  out.print(F(" L2="));
  out.print(joy.L2);
  out.print(F(" R2="));
  out.print(joy.R2);
  out.print(F(" option="));
  out.print(joy.option ? 1 : 0);
  out.print(F(" cross="));
  out.print(joy.cross ? 1 : 0);
  out.print(F(" square="));
  out.print(joy.square ? 1 : 0);
  out.print(' ');
  joy.debug();
}

void printRosSummary(Print& out, const Ros1SerialRx& rosRx) {
  if (!rosRx.hasFrame()) {
    out.println(F("[ROS1] No FRAME_HIGH_2_LOW received yet on Serial1"));
    return;
  }
  rosRx.printSummary(out);
}

}  // namespace debug_serial
