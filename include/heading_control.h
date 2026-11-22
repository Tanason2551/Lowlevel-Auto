#pragma once

struct HeadingControlOutput {
  float omegaRad = 0.0f;     // Commanded angular velocity (rad/s, +CCW)
  float omegaDeg = 0.0f;     // Commanded angular velocity (deg/s, +CCW)
  float yawErrorDeg = 0.0f;  // Shortest-path heading error (deg)
  bool atGoal = true;
};

/// Closed-loop heading controller (tuning parameters in deg, deg/s, deg/s^2).
class HeadingController {
 public:
  HeadingController(float kp, float ki, float kd, float integralLimitDeg,
                    float maxAngularVelDeg, float maxAngularAccelDeg,
                    float yawToleranceDeg);

  void reset();
  void setGains(float kp, float ki, float kd);
  float kp() const { return kp_; }
  float ki() const { return ki_; }
  float kd() const { return kd_; }
  HeadingControlOutput compute(float currentYawRad, float targetYawRad,
                               float dt);

 private:
  float kp_;
  float ki_;
  float kd_;
  float integralLimitDeg_;
  float maxAngularVelDeg_;
  float maxAngularAccelDeg_;
  float yawToleranceDeg_;

  float integralDeg_ = 0.0f;
  float prevYawRad_ = 0.0f;
  bool hasPrevYaw_ = false;
  float lastOmegaDeg_ = 0.0f;
};
