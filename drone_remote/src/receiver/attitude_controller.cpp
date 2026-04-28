#include "receiver/attitude_controller.h"

#include <cmath>

#include "common/board_pins.h"
#include "common/math_utils.h"

namespace receiver {
namespace {
float computeFilterAlpha(float dtSec, float timeConstantSec) {
  if (dtSec <= 0.0f) {
    return 1.0f;
  }

  if (timeConstantSec <= 0.0f) {
    return 1.0f;
  }

  return app::clampValue(dtSec / (timeConstantSec + dtSec), 0.0f, 1.0f);
}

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

YawControllerConfig makeYawConfig() {
  return {
      app::attitude::kYawStickExpo,
      app::attitude::kYawTargetRateLimitDegPerSec,
      {
          app::attitude::kYawRateKp,
          app::attitude::kYawRateKi,
          app::attitude::kYawRateKd,
          app::attitude::kYawRateIntegralLimit,
          app::attitude::kRateDerivativeFilterAlpha,
          app::attitude::kYawMixLimit,
      },
  };
}
}

float mapStickToTargetAngle(int8_t stickInput, float targetAngleLimitDeg) {
  return mapStickToTargetRate(stickInput, targetAngleLimitDeg, app::attitude::kPitchRollStickExpo);
}

float mapStickToTargetRate(int8_t stickInput, float targetRateLimitDegPerSec, float expo) {
  float normalizedInput = static_cast<float>(stickInput) / 100.0f;
  float expoInput = normalizedInput * (1.0f - expo) + normalizedInput * normalizedInput * normalizedInput * expo;
  return expoInput * targetRateLimitDegPerSec;
}

AttitudeControllerConfig defaultAttitudeControllerConfig() {
  return {
      app::attitude::kControlMinThrottle,
      makePitchConfig(),
      makeRollConfig(),
      makeYawConfig(),
      app::attitude::kPitchRollSetpointTimeConstantSec,
      app::attitude::kYawSetpointTimeConstantSec,
  };
}

AttitudeController::AttitudeController(const AttitudeControllerConfig &config) : config_(config) {
}

void AttitudeController::reset() {
  pitchRateIntegral_ = 0.0f;
  rollRateIntegral_ = 0.0f;
  yawRateIntegral_ = 0.0f;
  lastPitchRateDegPerSec_ = NAN;
  lastRollRateDegPerSec_ = NAN;
  lastYawRateDegPerSec_ = NAN;
  filteredPitchRateDerivativeDegPerSecSq_ = 0.0f;
  filteredRollRateDerivativeDegPerSecSq_ = 0.0f;
  filteredYawRateDerivativeDegPerSecSq_ = 0.0f;
  filteredPitchTargetDeg_ = 0.0f;
  filteredRollTargetDeg_ = 0.0f;
  filteredYawTargetRateDegPerSec_ = 0.0f;
}

AttitudeCorrections AttitudeController::update(int8_t pitchInput,
                                               int8_t yawInput,
                                               int8_t rollInput,
                                               uint8_t throttle,
                                               bool enabled,
                                               const AttitudeState &state) {
  float rawPitchTargetDeg = mapStickToTargetAngle(pitchInput, config_.pitch.angle.targetAngleMaxDeg);
  float rawRollTargetDeg = mapStickToTargetAngle(rollInput, config_.roll.angle.targetAngleMaxDeg);
  float rawYawTargetRateDegPerSec =
      mapStickToTargetRate(yawInput, config_.yaw.targetRateLimitDegPerSec, config_.yaw.stickExpo);

  AttitudeCorrections corrections = {
      0,
      0,
      0,
      rawPitchTargetDeg,
      rawRollTargetDeg,
      0.0f,
      0.0f,
      rawYawTargetRateDegPerSec,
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

  filteredPitchTargetDeg_ = applySetpointFilter(filteredPitchTargetDeg_,
                                                rawPitchTargetDeg,
                                                state.dtSec,
                                                config_.pitchRollSetpointTimeConstantSec);
  filteredRollTargetDeg_ = applySetpointFilter(filteredRollTargetDeg_,
                                               rawRollTargetDeg,
                                               state.dtSec,
                                               config_.pitchRollSetpointTimeConstantSec);
  filteredYawTargetRateDegPerSec_ = applySetpointFilter(filteredYawTargetRateDegPerSec_,
                                                        rawYawTargetRateDegPerSec,
                                                        state.dtSec,
                                                        config_.yawSetpointTimeConstantSec);

  corrections.controlBlend = controlBlend;
  corrections.targetPitchDeg = filteredPitchTargetDeg_;
  corrections.targetRollDeg = filteredRollTargetDeg_;
  corrections.targetPitchRateDegPerSec = computeTargetRate(corrections.targetPitchDeg, state.pitchDeg, config_.pitch.angle);
  corrections.targetRollRateDegPerSec = computeTargetRate(corrections.targetRollDeg, state.rollDeg, config_.roll.angle);
  corrections.targetYawRateDegPerSec = filteredYawTargetRateDegPerSec_;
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
  corrections.yaw = computeRateCorrection(corrections.targetYawRateDegPerSec,
                                          state.yawRateDegPerSec,
                                          state.dtSec,
                                          config_.yaw.rate,
                                          yawRateIntegral_,
                                          lastYawRateDegPerSec_,
                                          filteredYawRateDerivativeDegPerSecSq_);
  corrections.pitch = static_cast<int>(lroundf(corrections.pitch * controlBlend));
  corrections.roll = static_cast<int>(lroundf(corrections.roll * controlBlend));
  corrections.yaw = static_cast<int>(lroundf(corrections.yaw * controlBlend));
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

float AttitudeController::applySetpointFilter(float currentValue,
                                              float targetValue,
                                              float dtSec,
                                              float timeConstantSec) const {
  float alpha = computeFilterAlpha(dtSec, timeConstantSec);
  return currentValue + (targetValue - currentValue) * alpha;
}
}
