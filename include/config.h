#pragma once

#include <stdint.h>

#include "math_utils.h"

namespace cfg {

// ============================================================================
// Control Loop & Timing
// ============================================================================
constexpr uint32_t CONTROL_PERIOD_US   = 10000;  // 100 Hz control loop
constexpr uint32_t CAN_TX_INTERVAL_MS  = 20;     // 50 Hz CAN command TX
constexpr uint32_t CAN_RX_TIMEOUT_MS   = 500;    // CAN link liveness timeout
constexpr uint32_t DEBUG_PRINT_MS      = 500;    // Serial debug print period

// ============================================================================
// Mecanum X-Configuration Geometry & Motor Polarity
// Robot frame: +X forward, +Y left, +omega CCW
// ============================================================================
constexpr float WHEEL_RADIUS     = 0.050f;  // meters (100 mm wheel)
constexpr float HALF_LENGTH_X    = 0.180f;  // Lx: center to front/rear axle (m)
constexpr float HALF_WIDTH_Y     = 0.175f;  // Ly: center to left/right wheel (m)
constexpr float GEAR_RATIO       = 19.2f;
constexpr float MAX_SAFE_CAN_RPM = 8000.0f; // MotorCAN max RPM (motor shaft)
constexpr float MAX_WHEEL_RPM    = MAX_SAFE_CAN_RPM / GEAR_RATIO;  // ~416.67 wheel RPM

// Index order: [0]=FL, [1]=FR, [2]=RL, F[3]=RR
// Left wheels (FL, RL) are inverted (-1) to command negative RPM forward.
constexpr int8_t WHEEL_SIGN[4] = {-1, 1, -1, 1};

// ============================================================================
// Distance Control (Point-to-Point Phase 1: Distance only, omega = 0)
// ============================================================================
constexpr float POS_TOLERANCE_M   = 0.05f;  // Stop threshold (m)
constexpr float MAX_LINEAR_VEL    = 0.80f;  // Max Vr (m/s)
constexpr float MAX_LINEAR_ACCEL  = 1.50f;  // Max dVr/dt (m/s^2)

constexpr float DIST_KP = 1.60f;
constexpr float DIST_KI = 0.00f;
constexpr float DIST_KD = 0.05f;
constexpr float DIST_INTEGRAL_LIMIT = 0.30f;

// ============================================================================
// MTDriver CAN Bus Configuration (Ported from testcanmudule)
// Teensy 4.1 CAN1: TX=Pin 22, RX=Pin 23
// ============================================================================
constexpr uint32_t CAN_BAUD               = 1000000;  // 1 Mbps
constexpr uint8_t  NUM_CAN_BOARDS         = 2;
constexpr uint8_t  BOARD_ID_REAR          = 0x65;     // M1=RL, M2=RR
constexpr uint8_t  BOARD_ID_FRONT         = 0x66;     // M3=FL, M4=FR
constexpr float    RPM_TO_CMD_SCALE       = 1.0f;
constexpr uint32_t MIN_INTERFRAME_GAP_US  = 350;      

// ============================================================================
// PS4 Zigbee Joystick Configuration (Ported from testJoy-zigbee, Serial7)
// ============================================================================
constexpr uint32_t JOY_BAUD            = 115200;
constexpr uint32_t JOY_TIMEOUT_MS      = 400;   // Zero velocity if Zigbee stalls
constexpr int8_t   JOY_LX_OFFSET       = 30;
constexpr int8_t   JOY_LY_OFFSET       = 30;
constexpr int8_t   JOY_RX_OFFSET       = 30;
constexpr int8_t   JOY_RY_OFFSET       = 60;

// Axis signs (+1 or -1) to match robot frame (+X fwd, +Y left, +omega CCW)
constexpr int8_t   JOY_SIGN_VX         = 1;     // _Lx -> vx
constexpr int8_t   JOY_SIGN_VY         = 1;     // _Ly -> vy
constexpr int8_t   JOY_SIGN_OMEGA      = 1;    // _Ry -> omega

constexpr uint8_t  JOY_TRIGGER_OFFSET       = 10;     // Deadzone for analog L2/R2 (0..255)
constexpr float    JOY_BASE_SPEED_RATIO     = 0.20f;  // Un-boosted JOY = 20% of 8000 motor RPM
constexpr float    JOY_BOOST_MAX_LINEAR_VEL =
    (MAX_WHEEL_RPM * math_utils::TWO_PI_F / 60.0f) * WHEEL_RADIUS;  // ~2.182 m/s (8000 motor RPM)
constexpr float    JOY_BOOST_MAX_ANGULAR_VEL_DEG =
    (JOY_BOOST_MAX_LINEAR_VEL / (HALF_LENGTH_X + HALF_WIDTH_Y)) *
    (180.0f / math_utils::PI_F);                                     // ~352.1 deg/s (8000 motor RPM)

constexpr float    JOY_MAX_LINEAR_VEL          = JOY_BOOST_MAX_LINEAR_VEL * JOY_BASE_SPEED_RATIO;       // ~0.436 m/s (1600 motor RPM)
constexpr float    JOY_MAX_ANGULAR_VEL_DEG     = JOY_BOOST_MAX_ANGULAR_VEL_DEG * JOY_BASE_SPEED_RATIO;  // ~70.4 deg/s (1600 motor RPM)
constexpr float    JOY_BTN_ANGULAR_VEL_DEG     = 70.0f;  // deg/s (L1/R1 open-loop fallback)
constexpr float    JOY_LINEAR_ACCEL            = 1.00f;  // m/s^2 slew limit (base)
constexpr float    JOY_BOOST_LINEAR_ACCEL      = 3.00f;  // m/s^2 slew limit (L2 = 255)
constexpr float    JOY_ANGULAR_ACCEL_DEG       = 320.0f; // deg/s^2 slew limit (base)
constexpr float    JOY_BOOST_ANGULAR_ACCEL_DEG = 900.0f; // deg/s^2 slew limit (R2 = 255)

// ============================================================================
// High-Level ROS1 Serial Configuration (Ported from testSerialproxy-TPA2026)
// ============================================================================
constexpr uint32_t HL_SERIAL_BAUD      = 1000000; // Serial1 @ 1 Mbps
constexpr uint32_t HL_TIMEOUT_MS       = 400;     
constexpr int8_t   HL_YAW_SIGN         = 1;       // +1 = ROS1 CCW+, -1 = CW+

// ============================================================================
// Heading Control (Uses High-Level yaw from Serial1; all tuning in degrees)
// ============================================================================
constexpr float    YAW_TOLERANCE_DEG       = 1.0f;   // Stop deadband (deg)
constexpr float    MAX_ANGULAR_VEL_DEG     = 110.0f; // Max omega (deg/s)
constexpr float    MAX_ANGULAR_ACCEL_DEG   = 230.0f; // Max d(omega)/dt (deg/s^2)

constexpr float    HEAD_KP                 = 3.25f;  // (deg/s) per deg error
constexpr float    HEAD_KI                 = 0.50f;
constexpr float    HEAD_KD                 = 2.00f;
constexpr float    HEAD_INTEGRAL_LIMIT_DEG = 25.0f;  // deg*s

} 
