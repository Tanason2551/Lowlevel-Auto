#pragma once

#include <math.h>
#include <stdint.h>

// Fixed-point scale factor matching ProjectROS1/SerialAuto: float * 1000 -> int16_t
constexpr float SERIAL_SCALE_FACTOR = 1000.0f;

constexpr uint8_t PACKET_START_BYTE = '#';
constexpr uint8_t PACKET_STOP_BYTE = '\n';

constexpr char PACKET_ID_ODOM = 'O';
constexpr char PACKET_ID_TARGET = 'T';
constexpr char PACKET_ID_FEEDBACK = 'F';

// 1. Robot Odom Packet (High-to-Low: ROS -> MCU, ID 'O', 10 bytes)
struct __attribute__((packed)) RobotOdomPacket {
  char startByte = '#';
  char id = PACKET_ID_ODOM;
  int16_t pos_x = 0;    // m * 1000
  int16_t pos_y = 0;    // m * 1000
  int16_t pos_yaw = 0;  // rad * 1000
  uint8_t checksum = 0;
  char stopByte = '\n';
};
static_assert(sizeof(RobotOdomPacket) == 10, "RobotOdomPacket must be 10 bytes");

// 2. Target Position Packet (High-to-Low: ROS -> MCU, ID 'T', 22 bytes)
struct __attribute__((packed)) targetPacket {
  char startByte = '#';
  char id = PACKET_ID_TARGET;
  int16_t earth_pos_x = 0;    // m * 1000
  int16_t earth_pos_y = 0;    // m * 1000
  int16_t earth_pos_yaw = 0;  // rad * 1000

  int16_t sky_pos_x = 0;      // m * 1000
  int16_t sky_pos_y = 0;      // m * 1000
  int16_t sky_pos_yaw = 0;    // rad * 1000

  int16_t ball_pos_x = 0;     // m * 1000
  int16_t ball_pos_y = 0;     // m * 1000
  int16_t ball_pos_yaw = 0;   // rad * 1000
  uint8_t checksum = 0;
  char stopByte = '\n';
};
static_assert(sizeof(targetPacket) == 22, "targetPacket must be 22 bytes");

// 3. Feedback Packet (Low-to-High: MCU -> ROS, ID 'F', 13 bytes)
struct __attribute__((packed)) feedbackPacket {
  char startByte = '#';
  char id = PACKET_ID_FEEDBACK;
  int16_t Vx = 0;              // m/s * 1000
  int16_t Vy = 0;              // m/s * 1000
  int16_t Vr = 0;              // rad/s * 1000
  uint8_t suction1_earth = 0;  // suction on/off
  uint8_t suction2_earth = 0;  // suction on/off
  uint8_t suction_sky = 0;     // suction on/off
  uint8_t checksum = 0;
  char stopByte = '\n';
};
static_assert(sizeof(feedbackPacket) == 13, "feedbackPacket must be 13 bytes");

inline int16_t serialScaleToInt16(float value) {
  if (!isfinite(value)) {
    return 0;
  }
  const float scaled = roundf(value * SERIAL_SCALE_FACTOR);
  if (scaled >= 32767.0f) {
    return 32767;
  }
  if (scaled <= -32768.0f) {
    return -32768;
  }
  return static_cast<int16_t>(scaled);
}

inline float serialUnscaleMilli(int16_t raw) {
  return static_cast<float>(raw) * 0.001f;
}
