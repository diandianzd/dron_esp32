#pragma once

#include <Arduino.h>

namespace receiver {
struct AngleLoopConfig {
  float targetAngleMaxDeg;
  float kp;
  float targetRateLimitDegPerSec;
};

struct RatePidConfig {
  float kp;
  float ki;
  float kd;
  float integralLimit;
  float derivativeFilterAlpha;
  int outputLimit;
};

struct AxisControllerConfig {
  AngleLoopConfig angle;
  RatePidConfig rate;
};

struct YawControllerConfig {
  float stickExpo;
  float targetRateLimitDegPerSec;
  RatePidConfig rate;
};

struct AttitudeControllerConfig {
  uint8_t minThrottle;
  AxisControllerConfig pitch;
  AxisControllerConfig roll;
  YawControllerConfig yaw;
  float pitchRollSetpointTimeConstantSec;
  float yawSetpointTimeConstantSec;
};

struct AttitudeState {
  float pitchDeg;
  float rollDeg;
  float pitchRateDegPerSec;
  float rollRateDegPerSec;
  float yawRateDegPerSec;
  float dtSec;
};

struct AttitudeCorrections {
  int pitch;
  int roll;
  int yaw;
  float targetPitchDeg;
  float targetRollDeg;
  float targetPitchRateDegPerSec;
  float targetRollRateDegPerSec;
  float targetYawRateDegPerSec;
  float controlBlend;
};

float mapStickToTargetAngle(int8_t stickInput, float targetAngleLimitDeg);
float mapStickToTargetRate(int8_t stickInput, float targetRateLimitDegPerSec, float expo);
AttitudeControllerConfig defaultAttitudeControllerConfig();

class AttitudeController {
 public:
  explicit AttitudeController(const AttitudeControllerConfig &config);

  void reset();
  AttitudeCorrections update(int8_t pitchInput,
                             int8_t yawInput,
                             int8_t rollInput,
                             uint8_t throttle,
                             bool enabled,
                             const AttitudeState &state);

 private:
  float computeTargetRate(float targetAngleDeg,
                          float measuredAngleDeg,
                          const AngleLoopConfig &config) const;
  int computeRateCorrection(float targetRateDegPerSec,
                            float measuredRateDegPerSec,
                            float dtSec,
                            const RatePidConfig &config,
                            float &integralState,
                            float &lastMeasuredRateDegPerSec,
                            float &filteredRateDerivativeDegPerSecSq);
  float applySetpointFilter(float currentValue,
                            float targetValue,
                            float dtSec,
                            float timeConstantSec) const;

  AttitudeControllerConfig config_;
  float pitchRateIntegral_ = 0.0f;
  float rollRateIntegral_ = 0.0f;
  float yawRateIntegral_ = 0.0f;
  float lastPitchRateDegPerSec_ = NAN;
  float lastRollRateDegPerSec_ = NAN;
  float lastYawRateDegPerSec_ = NAN;
  float filteredPitchRateDerivativeDegPerSecSq_ = 0.0f;
  float filteredRollRateDerivativeDegPerSecSq_ = 0.0f;
  float filteredYawRateDerivativeDegPerSecSq_ = 0.0f;
  float filteredPitchTargetDeg_ = 0.0f;
  float filteredRollTargetDeg_ = 0.0f;
  float filteredYawTargetRateDegPerSec_ = 0.0f;
};
}
