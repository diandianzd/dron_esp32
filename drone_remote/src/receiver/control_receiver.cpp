#include "receiver/control_receiver.h"

#include <Arduino.h>
#include <Wire.h>
#include <esp_now.h>

#include <cmath>
#include <cstring>

#include "common/app_timing.h"
#include "common/board_pins.h"
#include "light_control_packet.h"

namespace {
struct ImuSample {
  float accelX;
  float accelY;
  float accelZ;
  float gyroXDegPerSec;
  float gyroYDegPerSec;
  float gyroZDegPerSec;
};

LightControlPacket lastPacket = {};
volatile bool packetReceived = false;
unsigned long lastPacketMs = 0;
bool linkLostPrinted = false;
bool imuReady = false;
unsigned long lastImuPrintMs = 0;
unsigned long lastPacketPrintMs = 0;
unsigned long lastImuUpdateUs = 0;
float pitchDeg = 0.0f;
float rollDeg = 0.0f;
float pitchRateDegPerSec = 0.0f;
float rollRateDegPerSec = 0.0f;
float lastImuDtSec = 0.0f;
float pitchIntegralDeg = 0.0f;
float rollIntegralDeg = 0.0f;
float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;

constexpr uint8_t kMpuRegPowerMgmt1 = 0x6B;
constexpr uint8_t kMpuRegAccelStart = 0x3B;
constexpr float kAccelScale = 16384.0f;   // ±2g
constexpr float kGyroScale = 131.0f;      // ±250 deg/s
constexpr int kImuWakeRetries = 5;

void remapAttitudeToCraftFrame(float rawPitchDeg, float rawRollDeg, float &mappedPitchDeg, float &mappedRollDeg) {
  if (app::kImuSwapPitchRoll) {
    mappedPitchDeg = rawRollDeg;
    mappedRollDeg = rawPitchDeg;
  } else {
    mappedPitchDeg = rawPitchDeg;
    mappedRollDeg = rawRollDeg;
  }

  if (app::kImuInvertPitch) {
    mappedPitchDeg = -mappedPitchDeg;
  }
  if (app::kImuInvertRoll) {
    mappedRollDeg = -mappedRollDeg;
  }
}

// Convert throttle percentage (0-100) to LEDC duty for ESC pulse width
uint32_t throttleToDuty(uint8_t throttle) {
  uint32_t pulseUs = app::kEscPulseMinUs +
      static_cast<uint32_t>(throttle) * (app::kEscPulseMaxUs - app::kEscPulseMinUs) / 100;
  // duty = pulseUs / periodUs * maxDuty
  uint32_t maxDuty = (1 << app::kEscResolution) - 1;
  uint32_t periodUs = 1000000 / app::kEscFreqHz;  // 20000μs at 50Hz
  return pulseUs * maxDuty / periodUs;
}

int clampPercent(int value) {
  if (value < 0) {
    return 0;
  }
  if (value > 100) {
    return 100;
  }
  return value;
}

float clampFloat(float value, float minValue, float maxValue) {
  if (value < minValue) {
    return minValue;
  }
  if (value > maxValue) {
    return maxValue;
  }
  return value;
}

int axisToThrottleDelta(int8_t input, int8_t limit) {
  return static_cast<int>(input) * limit / 100;
}

float targetAngleFromStick(int8_t stickInput, float targetAngleLimitDeg) {
  return static_cast<float>(stickInput) * targetAngleLimitDeg / 100.0f;
}

bool isLinkActive(unsigned long nowMs) {
  return lastPacketMs != 0 && nowMs - lastPacketMs <= app::kLinkTimeoutMs;
}

void printTrimValues(const int8_t *trimValues) {
  Serial.print("[");
  for (int i = 0; i < app::kEscCount; ++i) {
    if (i != 0) {
      Serial.print(",");
    }
    Serial.print(trimValues[i]);
  }
  Serial.print("]");
}

void resetAttitudeController() {
  pitchIntegralDeg = 0.0f;
  rollIntegralDeg = 0.0f;
}

int computeAttitudeCorrection(int8_t stickInput,
                              float targetAngleLimitDeg,
                              float measuredAngleDeg,
                              float measuredRateDegPerSec,
                              float kp,
                              float ki,
                              float kd,
                              float integralLimitDeg,
                              int outputLimit,
                              float &integralStateDeg) {
  float targetAngleDeg = targetAngleFromStick(stickInput, targetAngleLimitDeg);
  float angleErrorDeg = targetAngleDeg - measuredAngleDeg;

  if (lastImuDtSec > 0.0f && lastImuDtSec <= 0.1f) {
    integralStateDeg += angleErrorDeg * lastImuDtSec;
    integralStateDeg = clampFloat(integralStateDeg, -integralLimitDeg, integralLimitDeg);
  }

  float output = kp * angleErrorDeg + ki * integralStateDeg - kd * measuredRateDegPerSec;
  output = clampFloat(output, -static_cast<float>(outputLimit), static_cast<float>(outputLimit));
  return static_cast<int>(lroundf(output));
}

bool writeImuRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(app::kImuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readImuSample(ImuSample &sample) {
  Wire.beginTransmission(app::kImuAddress);
  Wire.write(kMpuRegAccelStart);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  constexpr uint8_t kExpectedBytes = 14;
  uint8_t received = Wire.requestFrom(static_cast<int>(app::kImuAddress), static_cast<int>(kExpectedBytes), static_cast<int>(true));
  if (received != kExpectedBytes) {
    return false;
  }

  auto readInt16 = []() -> int16_t {
    int16_t high = static_cast<int16_t>(Wire.read()) << 8;
    int16_t low = static_cast<int16_t>(Wire.read());
    return static_cast<int16_t>(high | low);
  };

  int16_t rawAccelX = readInt16();
  int16_t rawAccelY = readInt16();
  int16_t rawAccelZ = readInt16();
  (void)readInt16();  // temperature
  int16_t rawGyroX = readInt16();
  int16_t rawGyroY = readInt16();
  int16_t rawGyroZ = readInt16();

  sample.accelX = static_cast<float>(rawAccelX) / kAccelScale;
  sample.accelY = static_cast<float>(rawAccelY) / kAccelScale;
  sample.accelZ = static_cast<float>(rawAccelZ) / kAccelScale;
  sample.gyroXDegPerSec = static_cast<float>(rawGyroX) / kGyroScale - gyroBiasX;
  sample.gyroYDegPerSec = static_cast<float>(rawGyroY) / kGyroScale - gyroBiasY;
  sample.gyroZDegPerSec = static_cast<float>(rawGyroZ) / kGyroScale - gyroBiasZ;
  return true;
}

bool calibrateImuGyroBias() {
  double sumX = 0.0;
  double sumY = 0.0;
  double sumZ = 0.0;

  Serial.println("Calibrating MPU6050 gyro bias, keep receiver still...");
  for (uint16_t i = 0; i < app::kImuStartupCalibrationSamples; ++i) {
    ImuSample sample = {};
    if (!readImuSample(sample)) {
      return false;
    }

    sumX += sample.gyroXDegPerSec;
    sumY += sample.gyroYDegPerSec;
    sumZ += sample.gyroZDegPerSec;
    delay(2);
  }

  gyroBiasX = static_cast<float>(sumX / app::kImuStartupCalibrationSamples);
  gyroBiasY = static_cast<float>(sumY / app::kImuStartupCalibrationSamples);
  gyroBiasZ = static_cast<float>(sumZ / app::kImuStartupCalibrationSamples);

  Serial.print("Gyro bias x=");
  Serial.print(gyroBiasX, 3);
  Serial.print(", y=");
  Serial.print(gyroBiasY, 3);
  Serial.print(", z=");
  Serial.println(gyroBiasZ, 3);
  return true;
}

bool setupImu() {
  Wire.begin(app::kImuSdaPin, app::kImuSclPin);
  Wire.setClock(400000);

  bool wakeOk = false;
  for (int attempt = 0; attempt < kImuWakeRetries; ++attempt) {
    delay(50);
    if (writeImuRegister(kMpuRegPowerMgmt1, 0x00)) {
      wakeOk = true;
      break;
    }
  }

  if (!wakeOk) {
    Serial.println("MPU6050 wake-up failed");
    return false;
  }

  delay(100);

  if (!calibrateImuGyroBias()) {
    Serial.println("MPU6050 gyro calibration failed");
    return false;
  }

  ImuSample initialSample = {};
  if (!readImuSample(initialSample)) {
    Serial.println("MPU6050 initial read failed");
    return false;
  }

  float rawRollDeg = atan2f(initialSample.accelY, initialSample.accelZ) * 180.0f / PI;
  float rawPitchDeg = atan2f(-initialSample.accelX, sqrtf(initialSample.accelY * initialSample.accelY + initialSample.accelZ * initialSample.accelZ)) * 180.0f / PI;
  remapAttitudeToCraftFrame(rawPitchDeg, rawRollDeg, pitchDeg, rollDeg);
  lastImuUpdateUs = micros();

  Serial.print("MPU6050 ready on SDA=");
  Serial.print(app::kImuSdaPin);
  Serial.print(", SCL=");
  Serial.print(app::kImuSclPin);
  Serial.print(", pitch=");
  Serial.print(pitchDeg, 2);
  Serial.print(", roll=");
  Serial.println(rollDeg, 2);
  return true;
}

void updateImuAttitude() {
  if (!imuReady) {
    return;
  }

  ImuSample sample = {};
  if (!readImuSample(sample)) {
    return;
  }

  unsigned long nowUs = micros();
  float dt = lastImuUpdateUs == 0 ? 0.0f : (nowUs - lastImuUpdateUs) / 1000000.0f;
  lastImuUpdateUs = nowUs;
  if (dt <= 0.0f || dt > 0.1f) {
    return;
  }

  lastImuDtSec = dt;

  remapAttitudeToCraftFrame(sample.gyroYDegPerSec,
                            sample.gyroXDegPerSec,
                            pitchRateDegPerSec,
                            rollRateDegPerSec);

  float accelRollDeg = atan2f(sample.accelY, sample.accelZ) * 180.0f / PI;
  float accelPitchDeg = atan2f(-sample.accelX, sqrtf(sample.accelY * sample.accelY + sample.accelZ * sample.accelZ)) * 180.0f / PI;
  float gyroIntegratedRollDeg = rollDeg + rollRateDegPerSec * dt;
  float gyroIntegratedPitchDeg = pitchDeg + pitchRateDegPerSec * dt;

  float mappedAccelPitchDeg = 0.0f;
  float mappedAccelRollDeg = 0.0f;
  remapAttitudeToCraftFrame(accelPitchDeg, accelRollDeg, mappedAccelPitchDeg, mappedAccelRollDeg);

  float mappedGyroPitchDeg = 0.0f;
  float mappedGyroRollDeg = 0.0f;
  remapAttitudeToCraftFrame(gyroIntegratedPitchDeg, gyroIntegratedRollDeg, mappedGyroPitchDeg, mappedGyroRollDeg);

  pitchDeg = app::kImuComplementaryAlpha * mappedGyroPitchDeg +
    (1.0f - app::kImuComplementaryAlpha) * mappedAccelPitchDeg;
  rollDeg = app::kImuComplementaryAlpha * mappedGyroRollDeg +
    (1.0f - app::kImuComplementaryAlpha) * mappedAccelRollDeg;
}

void setMotor(int index, uint8_t throttle) {
  uint32_t duty = throttleToDuty(throttle);
  ledcWrite(app::kEscChannels[index], duty);
}

void setAllMotors(uint8_t throttle) {
  for (int i = 0; i < app::kEscCount; i++) {
    setMotor(i, throttle);
  }
}

void setMotorThrottles(const uint8_t *throttles) {
  for (int i = 0; i < app::kEscCount; i++) {
    setMotor(i, throttles[i]);
  }
}

void mixPacketToMotors(const LightControlPacket &packet, uint8_t *output) {
  if (!packet.armed) {
    resetAttitudeController();
    for (int i = 0; i < app::kEscCount; ++i) {
      output[i] = 0;
    }
    return;
  }

  int throttle = packet.throttle;
  int yaw = axisToThrottleDelta(packet.yaw, app::kYawMixLimit);
  int pitch = 0;
  int roll = 0;

  if (imuReady && throttle >= app::kAttitudeControlMinThrottle) {
    pitch = computeAttitudeCorrection(packet.pitch,
                                      app::kPitchTargetAngleMaxDeg,
                                      pitchDeg,
                                      pitchRateDegPerSec,
                                      app::kPitchAngleKp,
                                      app::kPitchAngleKi,
                                      app::kPitchAngleKd,
                                      app::kPitchIntegralLimitDeg,
                                      app::kPitchMixLimit,
                                      pitchIntegralDeg);
    roll = computeAttitudeCorrection(packet.roll,
                                     app::kRollTargetAngleMaxDeg,
                                     rollDeg,
                                     rollRateDegPerSec,
                                     app::kRollAngleKp,
                                     app::kRollAngleKi,
                                     app::kRollAngleKd,
                                     app::kRollIntegralLimitDeg,
                                     app::kRollMixLimit,
                                     rollIntegralDeg);
  } else {
    resetAttitudeController();
  }

  // X quad mix, motor order:
  // 0 front-left, 1 front-right, 2 rear-left, 3 rear-right.
  int mixed[app::kEscCount] = {
      throttle - pitch + roll - yaw,
      throttle - pitch - roll + yaw,
      throttle + pitch + roll + yaw,
      throttle + pitch - roll - yaw,
  };

  for (int i = 0; i < app::kEscCount; ++i) {
    mixed[i] += packet.motorTrim[i];

    int motorOutput = clampPercent(mixed[i]);
    if (packet.throttle >= app::kAttitudeControlMinThrottle && motorOutput > 0) {
      motorOutput = max(motorOutput, static_cast<int>(app::kEscArmedIdleThrottle));
    }

    output[i] = static_cast<uint8_t>(motorOutput);
  }
}

void onDataRecv(const uint8_t *macAddr, const uint8_t *incomingData, int len) {
  (void)macAddr;
  if (len != static_cast<int>(sizeof(LightControlPacket))) {
    return;
  }

  memcpy(&lastPacket, incomingData, sizeof(lastPacket));
  lastPacketMs = millis();
  packetReceived = true;
  digitalWrite(app::kLedPin, lastPacket.armed ? HIGH : LOW);
}
}

bool setupControlReceiver() {
  imuReady = setupImu();
  if (!imuReady) {
    return false;
  }

  // Initialize ESC PWM channels
  for (int i = 0; i < app::kEscCount; i++) {
    ledcSetup(app::kEscChannels[i], app::kEscFreqHz, app::kEscResolution);
    ledcAttachPin(app::kEscPins[i], app::kEscChannels[i]);
  }
  // Set all motors to idle on startup
  setAllMotors(0);
  Serial.println("ESC PWM initialized on 4 channels");

  if (esp_now_init() != ESP_OK) {
    return false;
  }

  esp_now_register_recv_cb(onDataRecv);
  return true;
}

void loopControlReceiver() {
  unsigned long nowMs = millis();
  updateImuAttitude();

  if (isLinkActive(nowMs)) {
    uint8_t motorThrottle[app::kEscCount] = {0, 0, 0, 0};
    mixPacketToMotors(lastPacket, motorThrottle);
    setMotorThrottles(motorThrottle);
  }

  if (packetReceived) {
    packetReceived = false;
    linkLostPrinted = false;

    uint8_t motorThrottle[app::kEscCount] = {0, 0, 0, 0};
    mixPacketToMotors(lastPacket, motorThrottle);

    if (nowMs - lastPacketPrintMs >= app::kReceiverPacketPrintIntervalMs) {
      lastPacketPrintMs = nowMs;
      Serial.print("recv seq=");
      Serial.print(lastPacket.sequence);
      Serial.print(", armed=");
      Serial.print(lastPacket.armed);
      Serial.print(", throttle=");
      Serial.print(lastPacket.throttle);
      Serial.print(", yaw=");
      Serial.print(lastPacket.yaw);
      Serial.print(", pitch=");
      Serial.print(lastPacket.pitch);
      Serial.print(", roll=");
      Serial.print(lastPacket.roll);
      Serial.print(", targetPitchDeg=");
      Serial.print(targetAngleFromStick(lastPacket.pitch, app::kPitchTargetAngleMaxDeg), 2);
      Serial.print(", targetRollDeg=");
      Serial.print(targetAngleFromStick(lastPacket.roll, app::kRollTargetAngleMaxDeg), 2);
      Serial.print(", motors=[");
      Serial.print(motorThrottle[0]);
      Serial.print(",");
      Serial.print(motorThrottle[1]);
      Serial.print(",");
      Serial.print(motorThrottle[2]);
      Serial.print(",");
      Serial.print(motorThrottle[3]);
      Serial.print("]");
      Serial.print(", trim=");
      printTrimValues(lastPacket.motorTrim);
      Serial.print(", pitchDeg=");
      Serial.print(pitchDeg, 2);
      Serial.print(", rollDeg=");
      Serial.println(rollDeg, 2);
    }
  }

  if (imuReady && nowMs - lastImuPrintMs >= app::kImuPrintIntervalMs) {
    lastImuPrintMs = nowMs;
    Serial.print("imu pitchDeg=");
    Serial.print(pitchDeg, 2);
    Serial.print(", rollDeg=");
    Serial.println(rollDeg, 2);
  }

  if (!isLinkActive(nowMs) && lastPacketMs != 0) {
    resetAttitudeController();
    digitalWrite(app::kLedPin, LOW);
    setAllMotors(0);  // Safety: stop all motors on link timeout
    if (!linkLostPrinted) {
      Serial.println("link timeout, LED off, motors stopped");
      linkLostPrinted = true;
    }
  }
}