#pragma once

#include <Arduino.h>

namespace receiver {
struct AxisPidConfig {
  float targetAngleMaxDeg;
  float kp;
  float ki;
  float kd;
  float integralLimitDeg;
  int outputLimit;
};

struct AttitudeControllerConfig {
  uint8_t minThrottle;
  AxisPidConfig pitch;
  AxisPidConfig roll;
};

struct AttitudeState {
  float pitchDeg;
  float rollDeg;
  float pitchRateDegPerSec;
  float rollRateDegPerSec;
  float dtSec;
};

struct AttitudeCorrections {
  int pitch;
  int roll;
  float targetPitchDeg;
  float targetRollDeg;
};

float mapStickToTargetAngle(int8_t stickInput, float targetAngleLimitDeg);
AttitudeControllerConfig defaultAttitudeControllerConfig();

class AttitudeController {
 public:
  explicit AttitudeController(const AttitudeControllerConfig &config);

  void reset();
  AttitudeCorrections update(int8_t pitchInput,
                             int8_t rollInput,
                             uint8_t throttle,
                             bool enabled,
                             const AttitudeState &state);

 private:
  int computeAxisCorrection(float targetAngleDeg,
                            float measuredAngleDeg,
                            float measuredRateDegPerSec,
                            float dtSec,
                            const AxisPidConfig &config,
                            float &integralStateDeg) const;

  AttitudeControllerConfig config_;
  float pitchIntegralDeg_ = 0.0f;
  float rollIntegralDeg_ = 0.0f;
};
}
