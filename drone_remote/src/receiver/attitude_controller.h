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

struct AttitudeControllerConfig {
  uint8_t minThrottle;
  AxisControllerConfig pitch;
  AxisControllerConfig roll;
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
  float targetPitchRateDegPerSec;
  float targetRollRateDegPerSec;
  float controlBlend;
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

  AttitudeControllerConfig config_;
    float pitchRateIntegral_ = 0.0f;
    float rollRateIntegral_ = 0.0f;
    float lastPitchRateDegPerSec_ = NAN;
    float lastRollRateDegPerSec_ = NAN;
    float filteredPitchRateDerivativeDegPerSecSq_ = 0.0f;
    float filteredRollRateDerivativeDegPerSecSq_ = 0.0f;
};
}
