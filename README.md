# Lowlevel-Auto — Teensy 4.1 Mecanum Drive Controller

Low-level firmware on **Teensy 4.1** (PlatformIO / Arduino Framework) for a **4-wheel Mecanum (X-configuration)** mobile robot, supporting both wireless PS4 Zigbee joystick driving and High-level ROS1 Point-to-Point (Distance + Heading) navigation.

---

## 1. Project Goals

1. **Clean, Modular Firmware Architecture**
   - Separate core control and math logic (`Kinematics`, `DistanceController`, `HeadingController`, `JoyDriveController`, `PIDController`) in `include/` and `src/`.
   - Isolate hardware drivers and communication protocols (`JoyDriver`, `MotorCanDriver`, `Ros1Serial`) as self-contained private libraries under `lib/` for reusability and easy maintenance.
2. **Closed-Loop Motor Actuation Over CAN Bus Without Teensy Encoder Wiring**
   - Individual motor closed-loop speed control runs directly on the **MTDriver** boards (`0x65` rear, `0x66` front) using their own encoders.
   - Teensy 4.1 computes wheel RPM targets, applies the gearbox ratio (`19.2f`) and motor polarity, transmits RPM commands over `CAN1` (`1 Mbps`), and monitors board connectivity via CAN feedback (`0x08`).
3. **High-Level Localization & Degree-Based Tuning**
   - Ingest robot pose `(robot_pos_x, robot_pos_y, robot_pos_yaw)` directly from ROS1 over `Serial1` (`1,000,000` baud) via `Ros1Serial` (`FRAME_HIGH_2_LOW`), with an automatic `400 ms` watchdog.
   - Keep angular tuning constants (`YAW_TOLERANCE_DEG`, `MAX_ANGULAR_VEL_DEG`, `HEAD_KP/KI/KD`, `JOY_*_DEG`) in degrees for intuitive field tuning.

---

## 2. System Architecture & How It Works

### Data Flow Overview (`100 Hz` Control Loop)

```mermaid
flowchart LR
    subgraph Inputs["Command Sources (2 Modes)"]
        Joy["PS4 Zigbee (Serial7)\nJoyDriver -> JoyDriveController\n(_Lx->vx, _Ly->vy, L1/R1 & _Ry->omega)"]
        ROS["ROS1 High-Level (Serial1 @ 1Mbps)\nRos1Serial (FRAME_HIGH_2_LOW)\n-> Pose (x, y, yaw) + 400ms Watchdog"]
        Dist["DistanceController\nS, phi, PID -> (Vr, phi)"]
        Head["HeadingController\nwrap(yaw_d - yaw) -> omega"]
    end

    subgraph Core["Kinematics & Control Core"]
        Mux["DriveMode Switch\n(JOY <-> DISTANCE)"]
        MoveSys["Moving System\nVx = Vr*cos(phi), Vy = Vr*sin(phi), omega"]
        IK["Mecanum X-Config IK\n(Vx, Vy, omega) -> Wheel RPM\n+ Proportional Saturation"]
    end

    subgraph Actuation["CAN Bus Output (50 Hz)"]
        CanDrv["MotorCanDriver (CAN1 @ 1Mbps)\n* GEAR_RATIO (19.2) * WHEEL_SIGN\n(Left wheels inverted: -1)"]
        MT["MTDriver Boards\n0x65 (RL, RR) & 0x66 (FL, FR)"]
    end

    Joy -->|"Mode = JOY"| Mux
    ROS -->|"robot_pos_x,y,yaw (*0.001)"| Dist & Head
    Dist -->|"Vr, phi"| MoveSys
    Head -->|"omega"| MoveSys
    MoveSys -->|"Mode = DISTANCE"| Mux
    Mux -->|"RobotVelocity"| IK
    IK -->|"WheelRPM"| CanDrv
    CanDrv <-->|"TX 0x02 / RX 0x08\n(>= 350 us gap)"| MT
```

### Module Summary

| Folder / File | Responsibility |
| :--- | :--- |
| [include/config.h](include/config.h) | Central configuration: loop timing, robot geometry, `GEAR_RATIO`, `WHEEL_SIGN`, Distance & Heading PID gains (degrees), CAN IDs, High-level `Serial1` settings, and joystick parameters |
| `include/kinematics.h`, `src/kinematics.cpp` | Converts $(V_r, \varphi, \omega) \to (V_x, V_y, \omega)$ and computes 4-wheel Mecanum X-config Inverse Kinematics with proportional saturation (preserves heading/direction when exceeding `MAX_WHEEL_RPM`) |
| `include/distance_control.h`, `src/distance_control.cpp` | Computes remaining distance $S$, world angle $\alpha$, robot-frame direction $\varphi = \text{wrap}(\alpha - \psi)$, and Distance PID output $V_r$ with slew-rate limiting |
| `include/heading_control.h`, `src/heading_control.cpp` | Computes shortest-path yaw error in degrees, runs Heading PID (wrapped derivative without target-step or $\pm 180^\circ$ spikes) with `YAW_TOLERANCE_DEG` deadband and slew-rate limiting |
| `include/joy_drive.h`, `src/joy_drive.cpp` | Maps joystick axes `_Lx`, `_Ly` to `(vx, vy)` (`20%` base speed = `1600` motor RPM, boosting proportionally with `L2` up to `8000` motor RPM) and handles yaw: `_Ry` rotates open-loop (`20%` base, boosting with `R2` up to `8000` motor RPM) and auto-locks `HeadingController` once stopped, while rising-edge `L1`/`R1` step `±90°` relative; falls back to open-loop `_Ry` rotation with `L1`/`R1` locked if `Serial1` times out |
| `include/p2p_sequence.h`, `src/p2p_sequence.cpp` | Provides shared `runP2PStep` and unlimited non-blocking `P2PMission` (`moveP2P`, `rotateTo`, `waitSec`, `holdLast`) for chaining multi-step P2P motions cleanly |
| `include/robot_runtime.h`, `src/robot_runtime.cpp` | Defines `RobotRuntime(P2PMission& rt)` executed while holding `square` in `JOY` mode |
| `lib/JoyDriver/` | Parses 12-byte `#s` PS4 Zigbee packets on `Serial7` (`115200` baud) and provides link liveness watchdog (`JOY_TIMEOUT_MS`) |
| `lib/MotorCanDriver/` | Wraps `FlexCAN_T4` (`CAN1`) for MTDriver boards `0x65` and `0x66` — applies `GEAR_RATIO` (`19.2f`) and left-wheel inversion (`FL, RL * -1`) before sending `0x02` speed frames, and tracks board connection via `0x08` status frames |
| `lib/Ros1Serial/` | Sliding-window binary parser (`H2LParser` / `Ros1SerialRx`) on `Serial1` (`1,000,000` baud, 512-byte expanded RX buffer) for 71-byte `FRAME_HIGH_2_LOW` (`#f ... \r\n`) and 33-byte `FRAME_LOW_2_HIGH` structs |
| `include/debug_serial.h`, `src/debug_serial.cpp` | Centralized Serial Monitor debug output, boot/CrashReport diagnostics, periodic `[JOY]`/`[DIST]` telemetry, and interactive command parser |
| `src/main.cpp` | Runs the `100 Hz` control loop (`50 Hz` CAN TX) and wires modules with `debug_serial` |

### Safety Mechanisms & Serial Commands
- **Fail-safe**:
  - In `JOY` mode, losing the Zigbee signal for more than `400 ms` immediately zeroes `(vx, vy, omega)`. When ROS1 `Serial1` (`hl`) is active, `_Ry` rotates directly and auto-locks heading via `HeadingController` once the robot settles to a stop (`L1`/`R1` step `±90°` relative on rising edge, double-tap `180°`); if `Serial1` drops out, `L1`/`R1` are locked out and `_Ry` runs purely open-loop. Holding `square` temporarily runs `RobotRuntime(rt)` using ROS1 `Serial1` pose; releasing `square` (or losing `Serial1`) stops & resets the mission and returns immediately to `JOY`.
  - In `DISTANCE` mode, `motionEnabled` defaults to `false` (`0 RPM`) until a goal is commanded, and losing ROS1 `Serial1` frames for more than `400 ms` forces `0 RPM` immediately.
- **Mode Switching**: Boots into `JOY` mode by default and can switch between `JOY` and `DISTANCE` via Serial (`mode joy` / `mode dist`) or the controller `option` button (rising edge). Pressing `cross` stops motion in `DISTANCE` mode.
- **Serial Monitor Commands (`115200` baud)**:
  - `mode joy` / `mode dist` — Switch active control mode
  - `g <x> <y> [yaw_deg]` — Set target `(x, y)` in meters and optional target `yaw` in degrees (`DISTANCE` mode)
  - `yaw <deg>` — Rotate in place to target `yaw` in degrees (`goal` locked at current `pose`)
  - `hpid [kp ki kd]` — Display or update `HeadingController` PID gains live (used by both `JOY` heading hold and `DISTANCE`)
  - `dbg <0|1>` — Toggle periodic `500 ms` serial status printing
  - `joy` / `ros` — Print detailed joystick state or latest ROS1 `FRAME_HIGH_2_LOW` summary
  - `0` or `stop` — Stop all motors immediately (`0 RPM`)
  - `h` — Show command help menu

---

## 3. Future Roadmap

### Completed
- [x] Mecanum X-configuration Inverse Kinematics + proportional desaturation
- [x] Distance Control (`S`, `phi`, Distance PID, goal tolerance deadband, slew-rate limiter)
- [x] Heading Control (shortest-path degree-based PID, `YAW_TOLERANCE_DEG`, slew-rate limiter, using High-level `yaw`)
- [x] `MotorCanDriver` (`FlexCAN_T4` `CAN1`, `0x65`/`0x66`, `GEAR_RATIO = 19.2f`, left-wheel inversion `-1`, `0x08` CAN link check)
- [x] `JoyDriver` + `JoyDriveController` (`Serial7` PS4 Zigbee, `L1`/`R1` rotation, timeout watchdog, `JOY <-> DISTANCE` mode switching)
- [x] `Ros1Serial` (`Serial1` @ `1,000,000` baud, `FRAME_HIGH_2_LOW` 71-byte pose intake + `400 ms` watchdog)

### Planned Next Steps
1. **High-Level Goal & Telemetry Integration (`FRAME_LOW_2_HIGH`)**
   - Drive autonomous targets `(x_d, y_d, yaw_d)` directly from High-level stage/error fields or waypoints instead of Serial `g`/`yaw` commands, and transmit `FRAME_LOW_2_HIGH` (33 bytes) velocity/state feedback back to ROS1.
2. **Physical Calibration & Field Tuning**
   - Measure exact wheel-center dimensions (`HALF_LENGTH_X`, `HALF_WIDTH_Y`) for accurate $\omega$ kinematics.
   - Tune `MAX_WHEEL_RPM`, Distance PID (`DIST_KP/KI/KD`), and Heading PID (`HEAD_KP/KI/KD`) on the real arena floor.

---

## 4. Build & Upload (PlatformIO)

```bash
# Build firmware for Teensy 4.1
pio run -e teensy41

# Upload firmware to Teensy 4.1
pio run -e teensy41 -t upload

# Open Serial Monitor (115200 baud)
pio device monitor -b 115200
```
