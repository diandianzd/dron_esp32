#include "receiver/attitude_controller.h"

#include <cmath>

#include "common/board_pins.h"
#include "common/math_utils.h"

namespace receiver {
namespace {
AxisPidConfig makePitchConfig() {
  return {
      app::attitude::kPitchTargetAngleMaxDeg,
      app::attitude::kPitchAngleKp,
      app::attitude::kPitchAngleKi,
      app::attitude::kPitchAngleKd,
      app::attitude::kPitchIntegralLimitDeg,
      app::attitude::kPitchMixLimit,
  };
}

AxisPidConfig makeRollConfig() {
  return {
      app::attitude::kRollTargetAngleMaxDeg,
      app::attitude::kRollAngleKp,
      app::attitude::kRollAngleKi,
      app::attitude::kRollAngleKd,
      app::attitude::kRollIntegralLimitDeg,
      app::attitude::kRollMixLimit,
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
  pitchIntegralDeg_ = 0.0f;
  rollIntegralDeg_ = 0.0f;
}

AttitudeCorrections AttitudeController::update(int8_t pitchInput,
                                               int8_t rollInput,
                                               uint8_t throttle,
                                               bool enabled,
                                               const AttitudeState &state) {
  AttitudeCorrections corrections = {
      0,
      0,
      mapStickToTargetAngle(pitchInput, config_.pitch.targetAngleMaxDeg),
      mapStickToTargetAngle(rollInput, config_.roll.targetAngleMaxDeg),
  };

  if (!enabled || throttle < config_.minThrottle || state.dtSec <= 0.0f || state.dtSec > 0.1f) {
    reset();
    return corrections;
  }

  corrections.pitch = computeAxisCorrection(corrections.targetPitchDeg,
                                            state.pitchDeg,
                                            state.pitchRateDegPerSec,
                                            state.dtSec,
                                            config_.pitch,
                                            pitchIntegralDeg_);
  corrections.roll = computeAxisCorrection(corrections.targetRollDeg,
                                           state.rollDeg,
                                           state.rollRateDegPerSec,
                                           state.dtSec,
                                           config_.roll,
                                           rollIntegralDeg_);
  return corrections;
}

int AttitudeController::computeAxisCorrection(float targetAngleDeg,
                                              float measuredAngleDeg,
                                              float measuredRateDegPerSec,
                                              float dtSec,
                                              const AxisPidConfig &config,
                                              float &integralStateDeg) const {
  float angleErrorDeg = targetAngleDeg - measuredAngleDeg;
  integralStateDeg += angleErrorDeg * dtSec;
  integralStateDeg = app::clampValue(integralStateDeg, -config.integralLimitDeg, config.integralLimitDeg);

  float output = config.kp * angleErrorDeg + config.ki * integralStateDeg - config.kd * measuredRateDegPerSec;
  output = app::clampValue(output, -static_cast<float>(config.outputLimit), static_cast<float>(config.outputLimit));
  return static_cast<int>(lroundf(output));
}
}
