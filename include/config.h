#pragma once

#include <stdint.h>

namespace cfg {

// ===========================
// Control Loop & Debug Timing
// ===========================
constexpr uint32_t CONTROL_PERIOD_US = 10000;  // 100 Hz control loop
constexpr uint32_t DEBUG_PRINT_MS    = 500;    // Serial debug print period

// ===================================================================
// Robot Geometry, Kinematics & Wheel Polarity (+X fwd, +Y left, +CCW)
// ===================================================================
constexpr float WHEEL_RADIUS   = 0.050f;  
constexpr float HALF_LENGTH_X  = 0.250f;  
constexpr float HALF_WIDTH_Y   = 0.159f;  
constexpr float GEAR_RATIO     = 19.2f;   
constexpr float MAX_WHEEL_RPM  = 400.0f;  

// [0]=FL, [1]=FR, [2]=RL, [3]=RR (Left wheels inverted: -1)
constexpr int8_t WHEEL_SIGN[4] = {-1, 1, -1, 1};

// Kinematic Compensation
constexpr float KIN_SCALE_VX       = 1.00f;  // Scale on robot-frame Vx
constexpr float KIN_SCALE_VY       = 1.00f;  // Scale on robot-frame Vy (>1 if sideways slips)
constexpr float KIN_SCALE_OMEGA    = 1.00f;  // Scale on omega (scrub radius compensation)
constexpr float KIN_COR_OFFSET_X_M = 0.00f;  // Center of rotation X offset (+front, m)
constexpr float KIN_COR_OFFSET_Y_M = 0.00f;  // Center of rotation Y offset (+left, m)
constexpr float KIN_ROT_LEAD_SEC   = 0.00f; // Rotational phase lead when moving + spinning (s)
constexpr float KIN_WHEEL_SCALE[4] = {1.00f, 1.00f, 1.00f, 1.00f};  // [FL, FR, RL, RR] trim

// ====================================================================
// Motor CAN Bus & Robot-Frame Velocity Ramp (CAN1: TX=22, RX=23)
// ====================================================================
constexpr uint32_t CAN_BAUD              = 1000000;  
constexpr uint32_t CAN_TX_INTERVAL_MS    = 20;       // 50 Hz
constexpr uint32_t CAN_RX_TIMEOUT_MS     = 500;      // CAN link liveness timeout
constexpr uint32_t MIN_INTERFRAME_GAP_US = 350;      
constexpr uint8_t  NUM_CAN_BOARDS        = 2;
constexpr uint8_t  BOARD_ID_REAR         = 0x65;     // M1=RL, M2=RR
constexpr uint8_t  BOARD_ID_FRONT        = 0x66;     // M3=FL, M4=FR
constexpr float    MAX_SAFE_CAN_RPM      = 8000.0f;  
constexpr float    RPM_TO_CMD_SCALE      = 1.0f;

// Single-stage robot-frame slew rate before inverse kinematics (shared by JOY & P2P)
constexpr float ROBOT_LINEAR_ACCEL_MPS2    = 5.50f;   // (Vx, Vy) accel limit (m/s^2)
constexpr float ROBOT_ANGULAR_ACCEL_DEGPS2 = 720.0f;  // omega accel limit (deg/s^2)

// =======================================
// PS4 Zigbee Joystick (JOY Mode, Serial7)
// =======================================
// Link & Stick/Trigger Deadzones
constexpr uint32_t JOY_BAUD           = 115200;
constexpr uint32_t JOY_TIMEOUT_MS     = 400;   
constexpr int8_t   JOY_LX_OFFSET      = 30;
constexpr int8_t   JOY_LY_OFFSET      = 30;
constexpr int8_t   JOY_RX_OFFSET      = 30;
constexpr int8_t   JOY_RY_OFFSET      = 60;
constexpr uint8_t  JOY_TRIGGER_OFFSET = 10;    // Analog L2/R2 deadzone (0..255)
constexpr float    JOY_STOP_SETTLE_SEC = 0.20f; 

// Axis Signs (+1 or -1 to match +X fwd, +Y left, +omega CCW)
constexpr int8_t JOY_SIGN_VX    = 1;  // _Lx -> vx
constexpr int8_t JOY_SIGN_VY    = 1;  // _Ly -> vy
constexpr int8_t JOY_SIGN_OMEGA = 1;  // _Ry -> omega

// Frame & Speed Limits: 20% Base (no trigger) -> 100% Boost (L2 linear / R2 angular)
constexpr bool  JOY_FIELD_CENTRIC_DEFAULT     = true;    // Start in Field-Centric; toggle via Option button
constexpr float JOY_BASE_SPEED_RATIO          = 0.30f;
constexpr float JOY_MAX_LINEAR_VEL            = 0.40f;  // m/s (~20% of 8000 motor RPM)
constexpr float JOY_MAX_ANGULAR_VEL_DEG       = 60.0f;   // deg/s (~20% of 8000 motor RPM)
constexpr float JOY_BOOST_MAX_LINEAR_VEL      = 2.0f;  // m/s (L2 = 255 -> ~8000 RPM)
constexpr float JOY_BOOST_MAX_ANGULAR_VEL_DEG = 350.0f;  // deg/s (R2 = 255 -> ~8000 RPM)
constexpr float JOY_BTN_ANGULAR_VEL_DEG       = 320.0f;   // deg/s (L1/R1 open-loop fallback)
constexpr float JOY_HEAD_TOLERANCE_DEG        = 1.0f;    // Tighter heading-hold deadband in JOY mode (deg)

// ================================
// High-Level ROS1 Serial (Serial1)
// ================================
constexpr uint32_t HL_SERIAL_BAUD = 1000000;  
constexpr uint32_t HL_TIMEOUT_MS  = 400;      
constexpr int8_t   HL_YAW_SIGN    = 1;        // +1 = ROS1 CCW+, -1 = CW+

// ===============
// P2P Controllers
// ===============
// Distance Control
constexpr float POS_TOLERANCE_M     = 0.05f;  // Stop threshold (m)
constexpr float MAX_LINEAR_VEL      = 1.20f;  // Max Vr (m/s)
constexpr float DIST_KP             = 1.60f;
constexpr float DIST_KI             = 0.00f;
constexpr float DIST_KD             = 0.00f;
constexpr float DIST_INTEGRAL_LIMIT = 0.30f;

// Heading Control
constexpr float YAW_TOLERANCE_DEG       = 1.0f;    // Stop deadband (deg)
constexpr float MAX_ANGULAR_VEL_DEG     = 180.0f;  // Max omega (deg/s)

// constexpr float HEAD_KP                 = 2.5f;
// constexpr float HEAD_KI                 = 0.75f;
// constexpr float HEAD_KD                 = 2.00f;

constexpr float HEAD_KP                 = 3.2f;   // (deg/s) per deg error
constexpr float HEAD_KI                 = 0.00f;
constexpr float HEAD_KD                 = 1.00f;
constexpr float HEAD_INTEGRAL_LIMIT_DEG = 30.0f;   // deg*s

// Near-Goal Cut-Off Timer
constexpr float P2P_NEAR_TIMEOUT_POS_M = 0.005f;  
constexpr float P2P_NEAR_TIMEOUT_SEC   = 10.00f;  

// ===========
// LED Outputs 
// ===========
constexpr uint8_t LED_PIN_1       = 37;
constexpr uint8_t LED_PIN_2       = 36;
constexpr uint8_t LED_PIN_3       = 33;
constexpr uint8_t LED_PINS[3]     = {LED_PIN_1, LED_PIN_2, LED_PIN_3};
constexpr bool    LED_ACTIVE_HIGH = true;

}  // namespace cfg
