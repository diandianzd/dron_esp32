#include "receiver/attitude_controller.h"

#include <cmath>

#include "common/board_pins.h"
#include "common/math_utils.h"

namespace receiver {
namespace {
float computeControlBlend(uint8_t throttle) {
  if (throttle <= app::attitude::kControlMinThrottle) {
    return 0.0f;
  }

  if (throttle >= app::attitude::kControlFullThrottle) {
    return 1.0f;
  }

  float span = static_cast<float>(app::attitude::kControlFullThrottle - app::attitude::kControlMinThrottle);
  float progress = static_cast<float>(throttle - app::attitude::kControlMinThrottle) / span;
  return app::clampValue(progress, 0.0f, 1.0f);
}

float computeAngleResponseScale(float angleErrorDeg) {
  float magnitude = fabsf(angleErrorDeg);
  if (magnitude <= app::attitude::kAngleResponseSoftZoneDeg) {
    return app::attitude::kAngleResponseMinScale;
  }

  if (magnitude >= app::attitude::kAngleResponseHardZoneDeg) {
    return app::attitude::kAngleResponseMaxScale;
  }

  float span = app::attitude::kAngleResponseHardZoneDeg - app::attitude::kAngleResponseSoftZoneDeg;
  float progress = (magnitude - app::attitude::kAngleResponseSoftZoneDeg) / span;
  return app::attitude::kAngleResponseMinScale +
      (app::attitude::kAngleResponseMaxScale - app::attitude::kAngleResponseMinScale) * progress;
}

AxisControllerConfig makePitchConfig() {
  return {
    {
      app::attitude::kPitchTargetAngleMaxDeg,
      app::attitude::kPitchAngleToRateKp,
      app::attitude::kPitchTargetRateLimitDegPerSec,
    },
    {
      app::attitude::kPitchRateKp,
      app::attitude::kPitchRateKi,
      app::attitude::kPitchRateKd,
      app::attitude::kPitchRateIntegralLimit,
      app::attitude::kRateDerivativeFilterAlpha,
      app::attitude::kPitchMixLimit,
    },
  };
}

AxisControllerConfig makeRollConfig() {
  return {
    {
      app::attitude::kRollTargetAngleMaxDeg,
      app::attitude::kRollAngleToRateKp,
      app::attitude::kRollTargetRateLimitDegPerSec,
    },
    {
      app::attitude::kRollRateKp,
      app::attitude::kRollRateKi,
      app::attitude::kRollRateKd,
      app::attitude::kRollRateIntegralLimit,
      app::attitude::kRateDerivativeFilterAlpha,
      app::attitude::kRollMixLimit,
    },
  };
}
}

float mapStickToTargetAngle(int8_t stickInput, float targetAngleLimitDeg) {
  float normalizedInput = static_cast<float>(stickInput) / 100.0f;
  float expoInput = normalizedInput * (1.0f - app::attitude::kPitchRollStickExpo) +
      normalizedInput * normalizedInput * normalizedInput * app::attitude::kPitchRollStickExpo;
  return expoInput * targetAngleLimitDeg;
}

AttitudeControllerConfig defaultAttitudeControllerConfig() {
  return {
      app::attitude::kControlMinThrottle,
      makePitchConfig(),
      makeRollConfig(),
  };
}

AttitudeController::AttitudeController(const AttitudeControllerConfig &config) : config_(config) {
}

void AttitudeController::reset() {
  pitchRateIntegral_ = 0.0f;
  rollRateIntegral_ = 0.0f;
  lastPitchRateDegPerSec_ = NAN;
  lastRollRateDegPerSec_ = NAN;
  filteredPitchRateDerivativeDegPerSecSq_ = 0.0f;
  filteredRollRateDerivativeDegPerSecSq_ = 0.0f;
}

AttitudeCorrections AttitudeController::update(int8_t pitchInput,
                                               int8_t rollInput,
                                               uint8_t throttle,
                                               bool enabled,
                                               const AttitudeState &state) {
  AttitudeCorrections corrections = {
      0,
      0,
      mapStickToTargetAngle(pitchInput, config_.pitch.angle.targetAngleMaxDeg),
      mapStickToTargetAngle(rollInput, config_.roll.angle.targetAngleMaxDeg),
      0.0f,
      0.0f,
      0.0f,
  };

  if (!enabled || throttle < config_.minThrottle || state.dtSec <= 0.0f || state.dtSec > 0.1f) {
    reset();
    return corrections;
  }

  float controlBlend = computeControlBlend(throttle);
  if (controlBlend <= 0.0f) {
    reset();
    return corrections;
  }

  corrections.controlBlend = controlBlend;
  corrections.targetPitchRateDegPerSec = computeTargetRate(corrections.targetPitchDeg, state.pitchDeg, config_.pitch.angle);
  corrections.targetRollRateDegPerSec = computeTargetRate(corrections.targetRollDeg, state.rollDeg, config_.roll.angle);
  corrections.pitch = computeRateCorrection(corrections.targetPitchRateDegPerSec,
                                            state.pitchRateDegPerSec,
                                            state.dtSec,
                                            config_.pitch.rate,
                                            pitchRateIntegral_,
                                            lastPitchRateDegPerSec_,
                                            filteredPitchRateDerivativeDegPerSecSq_);
  corrections.roll = computeRateCorrection(corrections.targetRollRateDegPerSec,
                                           state.rollRateDegPerSec,
                                           state.dtSec,
                                           config_.roll.rate,
                                           rollRateIntegral_,
                                           lastRollRateDegPerSec_,
                                           filteredRollRateDerivativeDegPerSecSq_);
  corrections.pitch = static_cast<int>(lroundf(corrections.pitch * controlBlend));
  corrections.roll = static_cast<int>(lroundf(corrections.roll * controlBlend));
  return corrections;
}

float AttitudeController::computeTargetRate(float targetAngleDeg,
                                            float measuredAngleDeg,
                                            const AngleLoopConfig &config) const {
  float angleErrorDeg = targetAngleDeg - measuredAngleDeg;
  float responseScale = computeAngleResponseScale(angleErrorDeg);
  float targetRateDegPerSec = config.kp * responseScale * angleErrorDeg;
  return app::clampValue(targetRateDegPerSec, -config.targetRateLimitDegPerSec, config.targetRateLimitDegPerSec);
}

int AttitudeController::computeRateCorrection(float targetRateDegPerSec,
                                              float measuredRateDegPerSec,
                                              float dtSec,
                                              const RatePidConfig &config,
                                              float &integralState,
                                              float &lastMeasuredRateDegPerSec,
                                              float &filteredRateDerivativeDegPerSecSq) {
  float rateErrorDegPerSec = targetRateDegPerSec - measuredRateDegPerSec;
  float rawRateDerivativeDegPerSecSq = 0.0f;
  if (!std::isnan(lastMeasuredRateDegPerSec)) {
    rawRateDerivativeDegPerSecSq = (measuredRateDegPerSec - lastMeasuredRateDegPerSec) / dtSec;
  }
  lastMeasuredRateDegPerSec = measuredRateDegPerSec;

  filteredRateDerivativeDegPerSecSq =
      config.derivativeFilterAlpha * filteredRateDerivativeDegPerSecSq +
      (1.0f - config.derivativeFilterAlpha) * rawRateDerivativeDegPerSecSq;

  float proportional = config.kp * rateErrorDegPerSec;
  float derivative = config.kd * filteredRateDerivativeDegPerSecSq;
  float candidateIntegral = integralState + rateErrorDegPerSec * dtSec;
  candidateIntegral = app::clampValue(candidateIntegral, -config.integralLimit, config.integralLimit);

  float candidateOutput = proportional + config.ki * candidateIntegral - derivative;
  float outputLimit = static_cast<float>(config.outputLimit);
  bool allowIntegral = fabsf(candidateOutput) < outputLimit ||
      (candidateOutput >= outputLimit && rateErrorDegPerSec < 0.0f) ||
      (candidateOutput <= -outputLimit && rateErrorDegPerSec > 0.0f);
  if (allowIntegral) {
    integralState = candidateIntegral;
  }

  float output = proportional + config.ki * integralState - derivative;
  output = app::clampValue(output, -outputLimit, outputLimit);
  return static_cast<int>(lroundf(output));
}
}
