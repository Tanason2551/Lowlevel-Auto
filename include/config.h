#pragma once

#include <stdint.h>

namespace cfg {

// ============================================================================
// 1. Control Loop & Debug Timing
// ============================================================================
constexpr uint32_t CONTROL_PERIOD_US = 10000;  // 100 Hz control loop
constexpr uint32_t DEBUG_PRINT_MS    = 500;    // Serial debug print period

// ============================================================================
// 2. Robot Geometry, Kinematics & Wheel Polarity (+X fwd, +Y left, +CCW)
// ============================================================================
constexpr float WHEEL_RADIUS   = 0.050f;  // meters (100 mm wheel)
constexpr float HALF_LENGTH_X  = 0.180f;  // Lx: center to front/rear axle (m)
constexpr float HALF_WIDTH_Y   = 0.175f;  // Ly: center to left/right wheel (m)
constexpr float GEAR_RATIO     = 19.2f;   // Motor rev : wheel rev
constexpr float MAX_WHEEL_RPM  = 400.0f;  // Kinematics wheel RPM cap (<= 8000 / 19.2)

// Index order: [0]=FL, [1]=FR, [2]=RL, [3]=RR (Left wheels inverted: -1)
constexpr int8_t WHEEL_SIGN[4] = {-1, 1, -1, 1};

// 2.1 Kinematic Compensation
constexpr float KIN_SCALE_VX       = 1.00f;  // Scale on robot-frame Vx
constexpr float KIN_SCALE_VY       = 1.00f;  // Scale on robot-frame Vy (>1 if sideways slips)
constexpr float KIN_SCALE_OMEGA    = 1.00f;  // Scale on omega (scrub radius compensation)
constexpr float KIN_COR_OFFSET_X_M = 0.00f;  // Center of rotation X offset (+front, m)
constexpr float KIN_COR_OFFSET_Y_M = 0.00f;  // Center of rotation Y offset (+left, m)
constexpr float KIN_ROT_LEAD_SEC   = 0.030f; // Rotational phase lead when moving + spinning (s)
constexpr float KIN_WHEEL_SCALE[4] = {1.00f, 1.00f, 1.00f, 1.00f};  // [FL, FR, RL, RR] trim

// ============================================================================
// 3. Motor CAN Bus & Output Exponential Acceleration (CAN1: TX=22, RX=23)
// ============================================================================
constexpr uint32_t CAN_BAUD              = 1000000;  // 1 Mbps
constexpr uint32_t CAN_TX_INTERVAL_MS    = 20;       // 50 Hz CAN command TX
constexpr uint32_t CAN_RX_TIMEOUT_MS     = 500;      // CAN link liveness timeout
constexpr uint32_t MIN_INTERFRAME_GAP_US = 350;      // >= 300 us MTDriver gap
constexpr uint8_t  NUM_CAN_BOARDS        = 2;
constexpr uint8_t  BOARD_ID_REAR         = 0x65;     // M1=RL, M2=RR
constexpr uint8_t  BOARD_ID_FRONT        = 0x66;     // M3=FL, M4=FR
constexpr float    MAX_SAFE_CAN_RPM      = 8000.0f;  // Motor shaft max RPM
constexpr float    RPM_TO_CMD_SCALE      = 1.0f;
constexpr float    MOTOR_CAN_ACCEL_MPS2  = 6.5f;     // Exponential output accel (m/s^2)

// ============================================================================
// 4. PS4 Zigbee Joystick (JOY Mode, Serial7)
// ============================================================================
// 4.1 Link & Stick/Trigger Deadzones
constexpr uint32_t JOY_BAUD           = 115200;
constexpr uint32_t JOY_TIMEOUT_MS     = 400;   // Zero velocity if Zigbee stalls
constexpr int8_t   JOY_LX_OFFSET      = 30;
constexpr int8_t   JOY_LY_OFFSET      = 30;
constexpr int8_t   JOY_RX_OFFSET      = 30;
constexpr int8_t   JOY_RY_OFFSET      = 60;
constexpr uint8_t  JOY_TRIGGER_OFFSET = 10;    // Analog L2/R2 deadzone (0..255)
constexpr float    JOY_STOP_SETTLE_SEC = 0.20f; // Settle delay after stopping _Ry before locking heading (s)

// 4.2 Axis Signs (+1 or -1 to match +X fwd, +Y left, +omega CCW)
constexpr int8_t JOY_SIGN_VX    = 1;  // _Lx -> vx
constexpr int8_t JOY_SIGN_VY    = 1;  // _Ly -> vy
constexpr int8_t JOY_SIGN_OMEGA = 1;  // _Ry -> omega

// 4.3 Frame & Speed Limits: 20% Base (no trigger) -> 100% Boost (L2 linear / R2 angular)
constexpr bool  JOY_FIELD_CENTRIC_DEFAULT     = true;    // Start in Field-Centric; toggle via Option button
constexpr float JOY_BASE_SPEED_RATIO          = 0.20f;
constexpr float JOY_MAX_LINEAR_VEL            = 0.436f;  // m/s (~20% of 8000 motor RPM)
constexpr float JOY_MAX_ANGULAR_VEL_DEG       = 70.4f;   // deg/s (~20% of 8000 motor RPM)
constexpr float JOY_BOOST_MAX_LINEAR_VEL      = 2.182f;  // m/s (L2 = 255 -> ~8000 RPM)
constexpr float JOY_BOOST_MAX_ANGULAR_VEL_DEG = 352.1f;  // deg/s (R2 = 255 -> ~8000 RPM)
constexpr float JOY_BTN_ANGULAR_VEL_DEG       = 230.0f;   // deg/s (L1/R1 open-loop fallback)

// ============================================================================
// 5. High-Level ROS1 Serial (Serial1)
// ============================================================================
constexpr uint32_t HL_SERIAL_BAUD = 1000000;  // 1 Mbps
constexpr uint32_t HL_TIMEOUT_MS  = 400;      // Stop P2P/heading if H2L stalls
constexpr int8_t   HL_YAW_SIGN    = 1;        // +1 = ROS1 CCW+, -1 = CW+

// ============================================================================
// 6. P2P Controllers (Distance & Heading, tuning in degrees)
// ============================================================================
// 6.1 Distance Control (Linear)
constexpr float POS_TOLERANCE_M     = 0.05f;  // Stop threshold (m)
constexpr float MAX_LINEAR_VEL      = 1.20f;  // Max Vr (m/s)
constexpr float DIST_KP             = 1.55f;
constexpr float DIST_KI             = 0.00f;
constexpr float DIST_KD             = 0.00f;
constexpr float DIST_INTEGRAL_LIMIT = 0.30f;

// 6.2 Heading Control (Angular)
constexpr float YAW_TOLERANCE_DEG       = 1.0f;    // Stop deadband (deg)
constexpr float MAX_ANGULAR_VEL_DEG     = 180.0f;  // Max omega (deg/s)
// constexpr float HEAD_KP                 = 2.5f;   // (deg/s) per deg error
// constexpr float HEAD_KI                 = 0.75f;
// constexpr float HEAD_KD                 = 2.00f;
constexpr float HEAD_KP                 = 3.80f;   // (deg/s) per deg error
constexpr float HEAD_KI                 = 0.00f;
constexpr float HEAD_KD                 = 0.07f;
constexpr float HEAD_INTEGRAL_LIMIT_DEG = 25.0f;   // deg*s

// ============================================================================
// 7. LED Outputs (Ported from testButton-LED-Auto)
// ============================================================================
constexpr uint8_t LED_PINS[3]     = {37, 36, 33};
constexpr bool    LED_ACTIVE_HIGH = true;

}  // namespace cfg
