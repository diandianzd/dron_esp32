#include "receiver/control_receiver.h"

#include <Arduino.h>
#include <Wire.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include <cmath>
#include <cstring>

#include "common/app_timing.h"
#include "common/board_pins.h"
#include "common/espnow_network.h"
#include "common/math_utils.h"
#include "common/serial_print_utils.h"
#include "light_control_packet.h"
#include "receiver/attitude_controller.h"

namespace {
struct ImuSample {
  float accelX;
  float accelY;
  float accelZ;
  float gyroXDegPerSec;
  float gyroYDegPerSec;
  float gyroZDegPerSec;
};

enum class ReceiverState {
  Startup,
  Ready,
  ArmBlocked,
  Armed,
  EscCalibration,
  LinkHold,
  FailsafeLanding,
  Failsafe,
};

enum class LinkState {
  Fresh,
  Hold,
  Landing,
  Lost,
};

enum class ArmBlockReason {
  None,
  ImuNotReady,
  ThrottleHigh,
  TiltExceeded,
};

LightControlPacket lastPacket = {};
volatile bool packetReceived = false;
unsigned long lastPacketMs = 0;
portMUX_TYPE packetStateMux = portMUX_INITIALIZER_UNLOCKED;
bool linkLostPrinted = false;
unsigned long lastLinkLostPrintMs = 0;
unsigned long lastReceiverHelloMs = 0;
bool imuReady = false;
unsigned long lastImuPrintMs = 0;
unsigned long lastPacketPrintMs = 0;
unsigned long lastStatePrintMs = 0;
unsigned long lastImuUpdateUs = 0;
unsigned long lastMotorUpdateUs = 0;
float pitchDeg = 0.0f;
float rollDeg = 0.0f;
float safetyPitchDeg = 0.0f;
float safetyRollDeg = 0.0f;
float pitchRateDegPerSec = 0.0f;
float rollRateDegPerSec = 0.0f;
float yawRateDegPerSec = 0.0f;
float lastImuDtSec = 0.0f;
float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;
bool receiverArmed = false;
bool lastArmRequest = false;
bool autoRearmPending = false;
bool tiltCutoffLatched = false;
unsigned long emergencyTiltStartedMs = 0;
ReceiverState receiverState = ReceiverState::Startup;
ArmBlockReason armBlockReason = ArmBlockReason::None;
LinkState lastObservedLinkState = LinkState::Lost;
unsigned long linkStatsWindowStartedMs = 0;
unsigned long linkStatsMaxAgeMs = 0;
uint16_t linkStatsFailsafeCount = 0;
uint16_t linkStatsRecoveryCount = 0;
bool senderMacKnown = false;
uint8_t senderMac[6] = {0, 0, 0, 0, 0, 0};
uint8_t receiverMac[6] = {0, 0, 0, 0, 0, 0};
uint8_t imuAddress = app::attitude::kImuAddress;
float motorOutputState[app::motor::kCount] = {0.0f, 0.0f, 0.0f, 0.0f};
receiver::AttitudeCorrections lastCorrections = {};
receiver::AttitudeController attitudeController(receiver::defaultAttitudeControllerConfig());

constexpr uint8_t kMpuRegPowerMgmt1 = 0x6B;
constexpr uint8_t kMpuRegAccelStart = 0x3B;
constexpr float kAccelScale = 16384.0f;
constexpr float kGyroScale = 131.0f;
constexpr int kImuWakeRetries = 5;
constexpr unsigned long kStatusLedBlinkIntervalMs = 250;

bool isEmergencyTiltExceeded();
void setAllMotors(uint8_t throttle);
void engageTiltCutoff();
float currentSafetyTiltMagnitudeDeg();
float computeTiltPowerLimitScale();
void updateStatusLed(bool communicationActive, bool outputActive, unsigned long nowMs);

float computeFilterAlpha(float dtSec, float timeConstantSec) {
  if (dtSec <= 0.0f || timeConstantSec <= 0.0f) {
    return 1.0f;
  }

  return app::clampValue(dtSec / (timeConstantSec + dtSec), 0.0f, 1.0f);
}

float lowPassStep(float currentValue, float targetValue, float dtSec, float timeConstantSec) {
  float alpha = computeFilterAlpha(dtSec, timeConstantSec);
  return currentValue + (targetValue - currentValue) * alpha;
}

void remapAttitudeToCraftFrame(float rawPitchDeg, float rawRollDeg, float &mappedPitchDeg, float &mappedRollDeg) {
  if (app::attitude::kSwapPitchRoll) {
    mappedPitchDeg = rawRollDeg;
    mappedRollDeg = rawPitchDeg;
  } else {
    mappedPitchDeg = rawPitchDeg;
    mappedRollDeg = rawRollDeg;
  }

  if (app::attitude::kInvertPitch) {
    mappedPitchDeg = -mappedPitchDeg;
  }
  if (app::attitude::kInvertRoll) {
    mappedRollDeg = -mappedRollDeg;
  }
}

float wrapAngle180(float angleDeg) {
  while (angleDeg > 180.0f) {
    angleDeg -= 360.0f;
  }
  while (angleDeg < -180.0f) {
    angleDeg += 360.0f;
  }
  return angleDeg;
}

void applyAngleShifts(float &pitchDegValue, float &rollDegValue) {
  pitchDegValue = wrapAngle180(pitchDegValue + app::attitude::kPitchAngleShiftDeg);
  rollDegValue = wrapAngle180(rollDegValue + app::attitude::kRollAngleShiftDeg);
}

void applyLevelOffsets(float &pitchDegValue, float &rollDegValue) {
  pitchDegValue -= app::attitude::kPitchLevelOffsetDeg;
  rollDegValue -= app::attitude::kRollLevelOffsetDeg;
}

void applyStaticAngleCorrections(float &pitchDegValue, float &rollDegValue) {
  applyAngleShifts(pitchDegValue, rollDegValue);
  applyLevelOffsets(pitchDegValue, rollDegValue);
}

float mapYawRateToCraftFrame(float rawYawRateDegPerSec) {
  return app::attitude::kInvertYawRate ? -rawYawRateDegPerSec : rawYawRateDegPerSec;
}

const char *receiverStateName(ReceiverState state) {
  switch (state) {
    case ReceiverState::Startup:
      return "STARTUP";
    case ReceiverState::Ready:
      return "READY";
    case ReceiverState::ArmBlocked:
      return "ARM_BLOCKED";
    case ReceiverState::Armed:
      return "ARMED";
    case ReceiverState::EscCalibration:
      return "ESC_CAL";
    case ReceiverState::LinkHold:
      return "LINK_HOLD";
    case ReceiverState::FailsafeLanding:
      return "FAILSAFE_LANDING";
    case ReceiverState::Failsafe:
      return "FAILSAFE";
  }

  return "UNKNOWN";
}

const char *armBlockReasonName(ArmBlockReason reason) {
  switch (reason) {
    case ArmBlockReason::None:
      return "NONE";
    case ArmBlockReason::ImuNotReady:
      return "IMU_NOT_READY";
    case ArmBlockReason::ThrottleHigh:
      return "THROTTLE_HIGH";
    case ArmBlockReason::TiltExceeded:
      return "TILT_EXCEEDED";
  }

  return "UNKNOWN";
}

bool isEmergencyTiltExceeded() {
  bool tiltBeyondLimit = currentSafetyTiltMagnitudeDeg() > app::attitude::kEmergencyStopAngleDeg;
  if (!tiltBeyondLimit) {
    emergencyTiltStartedMs = 0;
    return false;
  }

  unsigned long nowMs = millis();
  if (emergencyTiltStartedMs == 0) {
    emergencyTiltStartedMs = nowMs;
    return false;
  }

  return nowMs - emergencyTiltStartedMs >= app::attitude::kEmergencyStopDebounceMs;
}

float currentSafetyTiltMagnitudeDeg() {
  return max(fabsf(safetyPitchDeg), fabsf(safetyRollDeg));
}

float computeTiltPowerLimitScale() {
  if (!imuReady) {
    return 1.0f;
  }

  float tiltMagnitudeDeg = currentSafetyTiltMagnitudeDeg();
  if (tiltMagnitudeDeg <= app::attitude::kTiltPowerLimitAngleDeg) {
    return 1.0f;
  }

  float limitSpanDeg = app::attitude::kEmergencyStopAngleDeg - app::attitude::kTiltPowerLimitAngleDeg;
  if (limitSpanDeg <= 0.0f) {
    return 0.0f;
  }

  float progress = (tiltMagnitudeDeg - app::attitude::kTiltPowerLimitAngleDeg) / limitSpanDeg;
  return app::clampValue(1.0f - progress, 0.0f, 1.0f);
}

void updateStatusLed(bool communicationActive, bool outputActive, unsigned long nowMs) {
  if (outputActive) {
    digitalWrite(app::kLedPin, HIGH);
    return;
  }

  if (!communicationActive) {
    digitalWrite(app::kLedPin, LOW);
    return;
  }

  bool ledOn = ((nowMs / kStatusLedBlinkIntervalMs) % 2) == 0;
  digitalWrite(app::kLedPin, ledOn ? HIGH : LOW);
}

uint32_t throttleToDuty(uint8_t throttle) {
  uint32_t pulseUs = app::motor::kPulseMinUs +
      static_cast<uint32_t>(throttle) * (app::motor::kPulseMaxUs - app::motor::kPulseMinUs) / 100;
  uint32_t maxDuty = (1 << app::motor::kPwmResolution) - 1;
  uint32_t periodUs = 1000000 / app::motor::kPwmFreqHz;
  return pulseUs * maxDuty / periodUs;
}

int clampPercent(int value) {
  return app::clampValue(value, 0, 100);
}

int axisToThrottleDelta(int8_t input, int8_t limit) {
  return static_cast<int>(input) * limit / 100;
}

unsigned long packetAgeMs(unsigned long nowMs, unsigned long packetMs) {
  if (packetMs == 0) {
    return ULONG_MAX;
  }

  if (packetMs > nowMs) {
    return 0;
  }

  return nowMs - packetMs;
}

bool isLinkFresh(unsigned long packetAgeMsValue) {
  return packetAgeMsValue <= app::kLinkHoldTimeoutMs;
}

bool isLinkRecoverable(unsigned long packetAgeMsValue) {
  return packetAgeMsValue <= app::kLinkTimeoutMs;
}

LinkState classifyLinkState(unsigned long packetAgeMsValue) {
  if (packetAgeMsValue == ULONG_MAX) {
    return LinkState::Lost;
  }

  if (packetAgeMsValue <= app::kLinkHoldTimeoutMs) {
    return LinkState::Fresh;
  }

  if (packetAgeMsValue <= app::kLinkTimeoutMs) {
    return LinkState::Hold;
  }

  if (packetAgeMsValue <= app::kFailsafeStopTimeoutMs) {
    return LinkState::Landing;
  }

  return LinkState::Lost;
}

bool canAcceptArm(const LightControlPacket &packet) {
  return imuReady && packet.throttle <= app::attitude::kArmAcceptMaxThrottle;
}

ArmBlockReason getArmBlockReason(const LightControlPacket &packet) {
  if (tiltCutoffLatched) {
    return ArmBlockReason::TiltExceeded;
  }

  if (!imuReady) {
    return ArmBlockReason::ImuNotReady;
  }

  if (packet.throttle > app::attitude::kArmAcceptMaxThrottle) {
    return ArmBlockReason::ThrottleHigh;
  }

  return ArmBlockReason::None;
}

void setReceiverState(ReceiverState newState, ArmBlockReason newReason = ArmBlockReason::None) {
  if (receiverState == newState && armBlockReason == newReason) {
    return;
  }

  if (newState == ReceiverState::Failsafe && receiverState != ReceiverState::Failsafe) {
    ++linkStatsFailsafeCount;
  }

  receiverState = newState;
  armBlockReason = newReason;

  unsigned long nowMs = millis();
  if (lastStatePrintMs != 0 && nowMs - lastStatePrintMs < 500) {
    return;
  }

  lastStatePrintMs = nowMs;
  Serial.print("receiver state -> ");
  Serial.print(receiverStateName(receiverState));
  if (armBlockReason != ArmBlockReason::None) {
    Serial.print(" (");
    Serial.print(armBlockReasonName(armBlockReason));
    Serial.print(")");
  }
  Serial.println();
}

void resetMotorOutputState() {
  for (int i = 0; i < app::motor::kCount; ++i) {
    motorOutputState[i] = 0.0f;
  }
  lastMotorUpdateUs = 0;
}

bool isSameMac(const uint8_t *left, const uint8_t *right) {
  return memcmp(left, right, 6) == 0;
}

bool ensurePeer(const uint8_t *mac) {
  if (esp_now_is_peer_exist(mac)) {
    return true;
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, mac, 6);
  peerInfo.channel = app::kEspNowChannel;
  peerInfo.encrypt = false;
  return esp_now_add_peer(&peerInfo) == ESP_OK;
}

void updateSenderMac(const uint8_t *macAddr) {
  if (macAddr == nullptr) {
    return;
  }

  if (senderMacKnown && isSameMac(senderMac, macAddr)) {
    return;
  }

  if (!ensurePeer(macAddr)) {
    return;
  }

  memcpy(senderMac, macAddr, 6);
  senderMacKnown = true;
}

void sendReceiverHello(unsigned long nowMs) {
  if (!senderMacKnown || nowMs - lastReceiverHelloMs < app::kReceiverHelloIntervalMs) {
    return;
  }

  app::ReceiverHelloPacket helloPacket = {};
  helloPacket.type = static_cast<uint8_t>(app::LinkPeerPacketType::ReceiverHello);
  memcpy(helloPacket.receiverMac, receiverMac, sizeof(receiverMac));
  helloPacket.uptimeMs = nowMs;

  if (esp_now_send(senderMac, reinterpret_cast<const uint8_t *>(&helloPacket), sizeof(helloPacket)) == ESP_OK) {
    lastReceiverHelloMs = nowMs;
  }
}

void updateLinkStats(unsigned long nowMs, unsigned long packetAgeMsValue, LinkState linkState) {
  if (linkStatsWindowStartedMs == 0) {
    linkStatsWindowStartedMs = nowMs;
  }

  if (packetAgeMsValue != ULONG_MAX) {
    linkStatsMaxAgeMs = max(linkStatsMaxAgeMs, packetAgeMsValue);
  }

  if (lastObservedLinkState != LinkState::Fresh && linkState == LinkState::Fresh) {
    ++linkStatsRecoveryCount;
  }
  lastObservedLinkState = linkState;

  if (nowMs - linkStatsWindowStartedMs >= 1000) {
    linkStatsWindowStartedMs = nowMs;
    linkStatsMaxAgeMs = packetAgeMsValue == ULONG_MAX ? 0 : packetAgeMsValue;
    linkStatsFailsafeCount = 0;
    linkStatsRecoveryCount = 0;
  }
}

void applyMotorSlew(const uint8_t *targetOutput, uint8_t *slewedOutput) {
  unsigned long nowUs = micros();
  float dtSec = lastMotorUpdateUs == 0 ? 0.0f : (nowUs - lastMotorUpdateUs) / 1000000.0f;
  lastMotorUpdateUs = nowUs;

  if (dtSec <= 0.0f || dtSec > 0.2f) {
    for (int i = 0; i < app::motor::kCount; ++i) {
      motorOutputState[i] = static_cast<float>(targetOutput[i]);
      slewedOutput[i] = targetOutput[i];
    }
    return;
  }

  float riseLimit = app::motor::kOutputRiseRatePerSec * dtSec;
  float fallLimit = app::motor::kOutputFallRatePerSec * dtSec;
  for (int i = 0; i < app::motor::kCount; ++i) {
    float target = static_cast<float>(targetOutput[i]);
    float delta = target - motorOutputState[i];
    float stepLimit = delta >= 0.0f ? riseLimit : fallLimit;

    if (fabsf(delta) <= stepLimit) {
      motorOutputState[i] = target;
    } else {
      motorOutputState[i] += delta > 0.0f ? stepLimit : -stepLimit;
    }

    motorOutputState[i] = app::clampValue(motorOutputState[i], 0.0f, 100.0f);
    slewedOutput[i] = static_cast<uint8_t>(lroundf(motorOutputState[i]));
  }
}

uint8_t computeFailsafeLandingThrottle(uint8_t lastThrottle, unsigned long packetAgeMsValue) {
  if (packetAgeMsValue <= app::kLinkTimeoutMs) {
    return lastThrottle;
  }

  unsigned long landingSpanMs = app::kFailsafeStopTimeoutMs - app::kLinkTimeoutMs;
  if (landingSpanMs == 0 || packetAgeMsValue >= app::kFailsafeStopTimeoutMs) {
    return 0;
  }

  float progress = static_cast<float>(packetAgeMsValue - app::kLinkTimeoutMs) / static_cast<float>(landingSpanMs);
  progress = app::clampValue(progress, 0.0f, 1.0f);
  return static_cast<uint8_t>(lroundf(static_cast<float>(lastThrottle) * (1.0f - progress)));
}

LightControlPacket makeActiveControlPacket(const LightControlPacket &packet,
                                           LinkState linkState,
                                           unsigned long packetAgeMsValue) {
  if (packet.escCalibrationActive) {
    return packet;
  }

  if (linkState != LinkState::Landing) {
    return packet;
  }

  LightControlPacket failsafePacket = packet;
  failsafePacket.pitch = 0;
  failsafePacket.roll = 0;
  failsafePacket.yaw = 0;
  failsafePacket.throttle = computeFailsafeLandingThrottle(packet.throttle, packetAgeMsValue);
  return failsafePacket;
}

void updateReceiverArmState(const LightControlPacket &packet,
                            LinkState linkState) {
  if (!imuReady) {
    receiverArmed = false;
    lastArmRequest = false;
    autoRearmPending = false;
    tiltCutoffLatched = false;
    setReceiverState(ReceiverState::Startup, ArmBlockReason::ImuNotReady);
    return;
  }

  if (tiltCutoffLatched) {
    receiverArmed = false;
    autoRearmPending = false;

    if (!packet.armed && !isEmergencyTiltExceeded()) {
      tiltCutoffLatched = false;
      lastArmRequest = false;
      setReceiverState(ReceiverState::Ready);
      return;
    }

    lastArmRequest = packet.armed;
    setReceiverState(ReceiverState::ArmBlocked, ArmBlockReason::TiltExceeded);
    return;
  }

  if (linkState == LinkState::Lost) {
    if (receiverArmed || lastArmRequest) {
      autoRearmPending = true;
    }
    receiverArmed = false;
    lastArmRequest = false;
    setReceiverState(ReceiverState::Failsafe);
    return;
  }

  bool armRequest = packet.armed;

  if (!armRequest) {
    receiverArmed = false;
    lastArmRequest = false;
    autoRearmPending = false;
    setReceiverState(ReceiverState::Ready);
    return;
  }

  if (receiverArmed) {
    if (linkState == LinkState::Fresh) {
      setReceiverState(ReceiverState::Armed);
    } else if (linkState == LinkState::Hold) {
      setReceiverState(ReceiverState::LinkHold);
    } else {
      setReceiverState(ReceiverState::FailsafeLanding);
    }
  } else if (linkState == LinkState::Fresh && (canAcceptArm(packet) || autoRearmPending)) {
    receiverArmed = true;
    autoRearmPending = false;
    setReceiverState(ReceiverState::Armed);
  } else {
    receiverArmed = false;
    setReceiverState(ReceiverState::ArmBlocked, getArmBlockReason(packet));
  }

  lastArmRequest = true;
}

void snapshotPacketState(LightControlPacket &packet, unsigned long &packetMs, bool &hadNewPacket) {
  portENTER_CRITICAL(&packetStateMux);
  packet = lastPacket;
  packetMs = lastPacketMs;
  hadNewPacket = packetReceived;
  packetReceived = false;
  portEXIT_CRITICAL(&packetStateMux);
}

void printTrimValues(const int8_t *trimValues) {
  app::printNumericArray(Serial, trimValues, app::motor::kCount);
}

bool isI2cDevicePresent(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

void printDetectedI2cDevices() {
  bool foundAny = false;
  Serial.print("I2C scan on SDA=");
  Serial.print(app::attitude::kImuSdaPin);
  Serial.print(", SCL=");
  Serial.print(app::attitude::kImuSclPin);
  Serial.print(":");

  for (uint8_t address = 0x08; address < 0x78; ++address) {
    if (!isI2cDevicePresent(address)) {
      continue;
    }

    Serial.print(foundAny ? ", 0x" : " 0x");
    if (address < 0x10) {
      Serial.print('0');
    }
    Serial.print(address, HEX);
    foundAny = true;
  }

  if (!foundAny) {
    Serial.print(" none");
  }
  Serial.println();
}

bool detectImuAddress() {
  constexpr uint8_t kCandidateAddresses[] = {app::attitude::kImuAddress, 0x69};
  for (uint8_t address : kCandidateAddresses) {
    if (isI2cDevicePresent(address)) {
      imuAddress = address;
      return true;
    }
  }

  printDetectedI2cDevices();
  return false;
}

bool writeImuRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readImuSample(ImuSample &sample) {
  Wire.beginTransmission(imuAddress);
  Wire.write(kMpuRegAccelStart);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  constexpr uint8_t kExpectedBytes = 14;
  uint8_t received = Wire.requestFrom(static_cast<int>(imuAddress), static_cast<int>(kExpectedBytes), static_cast<int>(true));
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
  (void)readInt16();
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
  for (uint16_t i = 0; i < app::attitude::kImuStartupCalibrationSamples; ++i) {
    ImuSample sample = {};
    if (!readImuSample(sample)) {
      return false;
    }

    sumX += sample.gyroXDegPerSec;
    sumY += sample.gyroYDegPerSec;
    sumZ += sample.gyroZDegPerSec;
    delay(2);
  }

  gyroBiasX = static_cast<float>(sumX / app::attitude::kImuStartupCalibrationSamples);
  gyroBiasY = static_cast<float>(sumY / app::attitude::kImuStartupCalibrationSamples);
  gyroBiasZ = static_cast<float>(sumZ / app::attitude::kImuStartupCalibrationSamples);

  Serial.print("Gyro bias x=");
  Serial.print(gyroBiasX, 3);
  Serial.print(", y=");
  Serial.print(gyroBiasY, 3);
  Serial.print(", z=");
  Serial.println(gyroBiasZ, 3);
  return true;
}

bool setupImu() {
  Wire.begin(app::attitude::kImuSdaPin, app::attitude::kImuSclPin);
  Wire.setClock(400000);

  if (!detectImuAddress()) {
    Serial.print("MPU6050 not detected on 0x68/0x69");
    Serial.println();
    return false;
  }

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
  float rawPitchDeg = atan2f(-initialSample.accelX,
                             sqrtf(initialSample.accelY * initialSample.accelY + initialSample.accelZ * initialSample.accelZ)) *
      180.0f / PI;
  remapAttitudeToCraftFrame(rawPitchDeg, rawRollDeg, pitchDeg, rollDeg);
  applyStaticAngleCorrections(pitchDeg, rollDeg);
  safetyPitchDeg = pitchDeg;
  safetyRollDeg = rollDeg;
  emergencyTiltStartedMs = 0;
  lastImuUpdateUs = micros();

  Serial.print("MPU6050 ready on SDA=");
  Serial.print(app::attitude::kImuSdaPin);
  Serial.print(", SCL=");
  Serial.print(app::attitude::kImuSclPin);
  Serial.print(", addr=0x");
  if (imuAddress < 0x10) {
    Serial.print('0');
  }
  Serial.print(imuAddress, HEX);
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
  float mappedPitchRateDegPerSec = 0.0f;
  float mappedRollRateDegPerSec = 0.0f;
  remapAttitudeToCraftFrame(sample.gyroYDegPerSec, sample.gyroXDegPerSec, mappedPitchRateDegPerSec, mappedRollRateDegPerSec);
  float mappedYawRateDegPerSec = mapYawRateToCraftFrame(sample.gyroZDegPerSec);

  pitchRateDegPerSec = lowPassStep(pitchRateDegPerSec,
                                   mappedPitchRateDegPerSec,
                                   dt,
                                   app::attitude::kGyroRateFilterTimeConstantSec);
  rollRateDegPerSec = lowPassStep(rollRateDegPerSec,
                                  mappedRollRateDegPerSec,
                                  dt,
                                  app::attitude::kGyroRateFilterTimeConstantSec);
  yawRateDegPerSec = lowPassStep(yawRateDegPerSec,
                                 mappedYawRateDegPerSec,
                                 dt,
                                 app::attitude::kGyroRateFilterTimeConstantSec);

  float accelRollDeg = atan2f(sample.accelY, sample.accelZ) * 180.0f / PI;
  float accelPitchDeg = atan2f(-sample.accelX,
                               sqrtf(sample.accelY * sample.accelY + sample.accelZ * sample.accelZ)) *
      180.0f / PI;
  float gyroIntegratedRollDeg = rollDeg + rollRateDegPerSec * dt;
  float gyroIntegratedPitchDeg = pitchDeg + pitchRateDegPerSec * dt;

  float mappedAccelPitchDeg = 0.0f;
  float mappedAccelRollDeg = 0.0f;
  remapAttitudeToCraftFrame(accelPitchDeg, accelRollDeg, mappedAccelPitchDeg, mappedAccelRollDeg);

  applyStaticAngleCorrections(mappedAccelPitchDeg, mappedAccelRollDeg);

  pitchDeg = app::attitude::kImuComplementaryAlpha * gyroIntegratedPitchDeg +
      (1.0f - app::attitude::kImuComplementaryAlpha) * mappedAccelPitchDeg;
  rollDeg = app::attitude::kImuComplementaryAlpha * gyroIntegratedRollDeg +
      (1.0f - app::attitude::kImuComplementaryAlpha) * mappedAccelRollDeg;
    safetyPitchDeg = lowPassStep(safetyPitchDeg,
                   pitchDeg,
                   dt,
                   app::attitude::kEmergencyStopTiltFilterTimeConstantSec);
    safetyRollDeg = lowPassStep(safetyRollDeg,
                  rollDeg,
                  dt,
                  app::attitude::kEmergencyStopTiltFilterTimeConstantSec);
}

void setMotor(int index, uint8_t throttle) {
  ledcWrite(app::motor::kChannels[index], throttleToDuty(throttle));
}

void setAllMotors(uint8_t throttle) {
  for (int i = 0; i < app::motor::kCount; ++i) {
    setMotor(i, throttle);
  }
}

void engageTiltCutoff() {
  if (tiltCutoffLatched) {
    return;
  }

  tiltCutoffLatched = true;
  receiverArmed = false;
  lastArmRequest = false;
  autoRearmPending = false;
  attitudeController.reset();
  lastCorrections = {};
  resetMotorOutputState();
  setAllMotors(0);
  setReceiverState(ReceiverState::ArmBlocked, ArmBlockReason::TiltExceeded);

  Serial.print("emergency tilt stop, pitchDeg=");
  Serial.print(pitchDeg, 2);
  Serial.print(", rollDeg=");
  Serial.print(rollDeg, 2);
  Serial.print(", safetyPitchDeg=");
  Serial.print(safetyPitchDeg, 2);
  Serial.print(", safetyRollDeg=");
  Serial.print(safetyRollDeg, 2);
  Serial.print(", tiltPowerScale=");
  Serial.print(computeTiltPowerLimitScale(), 2);
  Serial.println(", waiting for remote re-arm");
}

void setMotorThrottles(const uint8_t *throttles) {
  for (int i = 0; i < app::motor::kCount; ++i) {
    setMotor(i, throttles[i]);
  }
}

int applyMotorOutputLimit(int motorOutput) {
  return app::clampValue(motorOutput, 0, 100);
}

void applyTiltPowerLimit(uint8_t *output) {
  float tiltPowerLimitScale = computeTiltPowerLimitScale();
  if (tiltPowerLimitScale >= 1.0f) {
    return;
  }

  for (int i = 0; i < app::motor::kCount; ++i) {
    output[i] = static_cast<uint8_t>(lroundf(static_cast<float>(output[i]) * tiltPowerLimitScale));
  }
}

void buildMixedOutputs(int throttle,
                       const receiver::AttitudeCorrections &corrections,
                       const int8_t *motorTrim,
                       int *mixed) {
  mixed[0] = throttle - corrections.pitch + corrections.roll - corrections.yaw +
      motorTrim[0] + app::motor::kMotorOutputBias[0];
  mixed[1] = throttle - corrections.pitch - corrections.roll + corrections.yaw +
      motorTrim[1] + app::motor::kMotorOutputBias[1];
  mixed[2] = throttle + corrections.pitch + corrections.roll + corrections.yaw +
      motorTrim[2] + app::motor::kMotorOutputBias[2];
  mixed[3] = throttle + corrections.pitch - corrections.roll - corrections.yaw +
      motorTrim[3] + app::motor::kMotorOutputBias[3];
}

void desaturateMotorMix(int throttle,
                        const receiver::AttitudeCorrections &corrections,
                        const int8_t *motorTrim,
                        int *mixed) {
  buildMixedOutputs(throttle, corrections, motorTrim, mixed);

  int minOutput = mixed[0];
  int maxOutput = mixed[0];
  for (int i = 1; i < app::motor::kCount; ++i) {
    minOutput = min(minOutput, mixed[i]);
    maxOutput = max(maxOutput, mixed[i]);
  }

  int range = maxOutput - minOutput;
  if (range > 100) {
    float scale = 100.0f / static_cast<float>(range);
    receiver::AttitudeCorrections scaledCorrections = corrections;
    scaledCorrections.pitch = static_cast<int>(lroundf(corrections.pitch * scale));
    scaledCorrections.roll = static_cast<int>(lroundf(corrections.roll * scale));
    scaledCorrections.yaw = static_cast<int>(lroundf(corrections.yaw * scale));
    buildMixedOutputs(throttle, scaledCorrections, motorTrim, mixed);

    minOutput = mixed[0];
    maxOutput = mixed[0];
    for (int i = 1; i < app::motor::kCount; ++i) {
      minOutput = min(minOutput, mixed[i]);
      maxOutput = max(maxOutput, mixed[i]);
    }
  }

  int shift = 0;
  if (maxOutput > 100) {
    shift = 100 - maxOutput;
  } else if (minOutput < 0) {
    shift = -minOutput;
  }

  if (shift != 0) {
    for (int i = 0; i < app::motor::kCount; ++i) {
      mixed[i] += shift;
    }
  }
}

receiver::AttitudeCorrections computePacketCorrections(const LightControlPacket &packet,
                                                       receiver::AttitudeController &controller) {
  return controller.update(packet.pitch,
                           packet.yaw,
                           packet.roll,
                           packet.throttle,
                           imuReady,
                           {pitchDeg, rollDeg, pitchRateDegPerSec, rollRateDegPerSec, yawRateDegPerSec, lastImuDtSec});
}

void mixActivePacketToMotors(const LightControlPacket &packet,
                             const receiver::AttitudeCorrections &corrections,
                             uint8_t *output) {
  if (packet.throttle < app::attitude::kControlMinThrottle) {
    for (int i = 0; i < app::motor::kCount; ++i) {
      int motorOutput = packet.throttle + packet.motorTrim[i] + app::motor::kMotorOutputBias[i];
      if (packet.throttle > 0) {
        motorOutput = max(motorOutput, static_cast<int>(app::motor::kControlAuthorityIdleThrottle));
      }
      motorOutput = applyMotorOutputLimit(motorOutput);
      if (motorOutput > 0) {
        motorOutput = app::clampValue(motorOutput, static_cast<int>(app::motor::kArmedIdleThrottle), 100);
      }
      output[i] = static_cast<uint8_t>(motorOutput);
    }
    applyTiltPowerLimit(output);
    return;
  }

  int throttle = packet.throttle;
  if (throttle > 0) {
    throttle = max(throttle, static_cast<int>(app::motor::kControlAuthorityIdleThrottle));
  }
  int mixed[app::motor::kCount] = {0, 0, 0, 0};
  if (app::attitude::kEnableMixerDesaturation) {
    desaturateMotorMix(throttle, corrections, packet.motorTrim, mixed);
  } else {
    buildMixedOutputs(throttle, corrections, packet.motorTrim, mixed);
  }

  for (int i = 0; i < app::motor::kCount; ++i) {
    int motorOutput = clampPercent(mixed[i]);
    motorOutput = applyMotorOutputLimit(motorOutput);
    if (motorOutput > 0) {
      motorOutput = app::clampValue(motorOutput, static_cast<int>(app::motor::kArmedIdleThrottle), 100);
    }
    output[i] = static_cast<uint8_t>(motorOutput);
  }
  applyTiltPowerLimit(output);
}

receiver::AttitudeCorrections simulatePacketToMotors(const LightControlPacket &packet, uint8_t *output) {
  receiver::AttitudeController previewController(receiver::defaultAttitudeControllerConfig());
  receiver::AttitudeCorrections previewCorrections = computePacketCorrections(packet, previewController);
  mixActivePacketToMotors(packet, previewCorrections, output);
  return previewCorrections;
}

receiver::AttitudeCorrections mixPacketToMotors(const LightControlPacket &packet, uint8_t *output) {
  if (!receiverArmed) {
    attitudeController.reset();
    lastCorrections = {};
    for (int i = 0; i < app::motor::kCount; ++i) {
      output[i] = 0;
    }
    return lastCorrections;
  }

  lastCorrections = computePacketCorrections(packet, attitudeController);
  mixActivePacketToMotors(packet, lastCorrections, output);
  return lastCorrections;
}

void mixEscCalibrationToMotors(const LightControlPacket &packet, uint8_t *output) {
  uint8_t throttle = static_cast<uint8_t>(applyMotorOutputLimit(packet.throttle));
  for (int i = 0; i < app::motor::kCount; ++i) {
    output[i] = throttle;
  }
}

void onDataRecv(const uint8_t *macAddr, const uint8_t *incomingData, int len) {
  if (len != static_cast<int>(sizeof(LightControlPacket))) {
    return;
  }

  LightControlPacket receivedPacket = {};
  memcpy(&receivedPacket, incomingData, sizeof(receivedPacket));
  unsigned long receivedAtMs = millis();
  updateSenderMac(macAddr);

  portENTER_CRITICAL(&packetStateMux);
  lastPacket = receivedPacket;
  lastPacketMs = receivedAtMs;
  packetReceived = true;
  portEXIT_CRITICAL(&packetStateMux);
}
}

bool setupControlReceiver() {
  imuReady = setupImu();
  if (!imuReady) {
    Serial.println("Receiver continuing without IMU; arming remains blocked");
  }

  esp_wifi_get_mac(WIFI_IF_STA, receiverMac);

  for (int i = 0; i < app::motor::kCount; ++i) {
    ledcSetup(app::motor::kChannels[i], app::motor::kPwmFreqHz, app::motor::kPwmResolution);
    ledcAttachPin(app::motor::kPins[i], app::motor::kChannels[i]);
  }

  setAllMotors(0);
  resetMotorOutputState();
  Serial.println("ESC PWM initialized on 4 channels");

  if (esp_now_init() != ESP_OK) {
    return false;
  }

  esp_now_register_recv_cb(onDataRecv);
  return true;
}

void loopControlReceiver() {
  updateImuAttitude();

  LightControlPacket packetSnapshot = {};
  unsigned long packetMsSnapshot = 0;
  bool hadNewPacket = false;
  snapshotPacketState(packetSnapshot, packetMsSnapshot, hadNewPacket);
  unsigned long nowMs = millis();
  unsigned long currentPacketAgeMs = packetAgeMs(nowMs, packetMsSnapshot);
  LinkState linkState = classifyLinkState(currentPacketAgeMs);
  LightControlPacket activePacket = makeActiveControlPacket(packetSnapshot, linkState, currentPacketAgeMs);
  bool escCalibrationMode = linkState != LinkState::Lost && activePacket.escCalibrationActive;

  if (imuReady && !escCalibrationMode && isEmergencyTiltExceeded()) {
    engageTiltCutoff();
  }

  updateLinkStats(nowMs, currentPacketAgeMs, linkState);
  sendReceiverHello(nowMs);

  uint8_t requestedMotorThrottle[app::motor::kCount] = {0, 0, 0, 0};
  uint8_t appliedMotorThrottle[app::motor::kCount] = {0, 0, 0, 0};
  receiver::AttitudeCorrections appliedCorrections = {};

  if (escCalibrationMode) {
    receiverArmed = false;
    lastArmRequest = false;
    autoRearmPending = false;
    attitudeController.reset();
    lastCorrections = {};
    setReceiverState(ReceiverState::EscCalibration);
    mixEscCalibrationToMotors(activePacket, requestedMotorThrottle);
    for (int i = 0; i < app::motor::kCount; ++i) {
      appliedMotorThrottle[i] = requestedMotorThrottle[i];
    }
    resetMotorOutputState();
    setMotorThrottles(appliedMotorThrottle);
  } else {
    updateReceiverArmState(packetSnapshot, linkState);

    if (linkState != LinkState::Lost) {
      appliedCorrections = mixPacketToMotors(activePacket, requestedMotorThrottle);
      applyMotorSlew(requestedMotorThrottle, appliedMotorThrottle);
      setMotorThrottles(appliedMotorThrottle);
    }
  }

  updateStatusLed(linkState != LinkState::Lost, receiverArmed || escCalibrationMode, nowMs);

  if (hadNewPacket) {
    uint8_t simulatedMotorThrottle[app::motor::kCount] = {0, 0, 0, 0};
    receiver::AttitudeCorrections printedCorrections = appliedCorrections;
    bool hasSimulatedMotors = !receiverArmed && !escCalibrationMode;
    if (hasSimulatedMotors) {
      printedCorrections = simulatePacketToMotors(packetSnapshot, simulatedMotorThrottle);
    }

    if (nowMs - lastPacketPrintMs >= app::attitude::kReceiverPacketPrintIntervalMs) {
      lastPacketPrintMs = nowMs;
      Serial.print("recv seq=");
      Serial.print(packetSnapshot.sequence);
      Serial.print(", armed=");
      Serial.print(packetSnapshot.armed);
      Serial.print(", escCal=");
      Serial.print(packetSnapshot.escCalibrationActive);
      Serial.print(", throttle=");
      Serial.print(packetSnapshot.throttle);
      Serial.print(", yaw=");
      Serial.print(packetSnapshot.yaw);
      Serial.print(", pitch=");
      Serial.print(packetSnapshot.pitch);
      Serial.print(", roll=");
      Serial.print(packetSnapshot.roll);
      Serial.print(", targetPitchDeg=");
      Serial.print(printedCorrections.targetPitchDeg, 2);
      Serial.print(", targetRollDeg=");
      Serial.print(printedCorrections.targetRollDeg, 2);
      Serial.print(", targetPitchRate=");
      Serial.print(printedCorrections.targetPitchRateDegPerSec, 1);
      Serial.print(", targetRollRate=");
      Serial.print(printedCorrections.targetRollRateDegPerSec, 1);
      Serial.print(", targetYawRate=");
      Serial.print(printedCorrections.targetYawRateDegPerSec, 1);
      Serial.print(", blend=");
      Serial.print(printedCorrections.controlBlend, 2);
      Serial.print(", linkAgeMs=");
      Serial.print(currentPacketAgeMs == ULONG_MAX ? 0 : currentPacketAgeMs);
      Serial.print(", maxLinkAge1s=");
      Serial.print(linkStatsMaxAgeMs);
      Serial.print(", failsafe1s=");
      Serial.print(linkStatsFailsafeCount);
      Serial.print(", recover1s=");
      Serial.print(linkStatsRecoveryCount);
      Serial.print(", state=");
      Serial.print(receiverStateName(receiverState));
      if (armBlockReason != ArmBlockReason::None) {
        Serial.print("/");
        Serial.print(armBlockReasonName(armBlockReason));
      }
      Serial.print(", armOk=");
      Serial.print(receiverArmed);
      Serial.print(", motors=");
      app::printNumericArray(Serial, appliedMotorThrottle, app::motor::kCount);
      if (hasSimulatedMotors) {
        Serial.print(", simMotors=");
        app::printNumericArray(Serial, simulatedMotorThrottle, app::motor::kCount);
      }
      Serial.print(", trim=");
      printTrimValues(packetSnapshot.motorTrim);
      Serial.print(", pitchDeg=");
      Serial.print(pitchDeg, 2);
      Serial.print(", rollDeg=");
      Serial.print(rollDeg, 2);
      Serial.print(", safetyPitchDeg=");
      Serial.print(safetyPitchDeg, 2);
      Serial.print(", safetyRollDeg=");
      Serial.print(safetyRollDeg, 2);
      Serial.print(", tiltPowerScale=");
      Serial.print(computeTiltPowerLimitScale(), 2);
      Serial.print(", yawRate=");
      Serial.println(yawRateDegPerSec, 1);
    }
  }

  if (imuReady && nowMs - lastImuPrintMs >= app::attitude::kImuPrintIntervalMs) {
    lastImuPrintMs = nowMs;
    Serial.print("imu pitchDeg=");
    Serial.print(pitchDeg, 2);
    Serial.print(", rollDeg=");
    Serial.print(rollDeg, 2);
    Serial.print(", safetyPitchDeg=");
    Serial.print(safetyPitchDeg, 2);
    Serial.print(", safetyRollDeg=");
    Serial.print(safetyRollDeg, 2);
    Serial.print(", tiltPowerScale=");
    Serial.print(computeTiltPowerLimitScale(), 2);
    Serial.print(", yawRate=");
    Serial.println(yawRateDegPerSec, 1);
  }

  if (linkState == LinkState::Lost && packetMsSnapshot != 0) {
    attitudeController.reset();
    receiverArmed = false;
    lastArmRequest = false;
    digitalWrite(app::kLedPin, LOW);
    resetMotorOutputState();
    setAllMotors(0);
    if (!linkLostPrinted) {
      if (lastLinkLostPrintMs == 0 || nowMs - lastLinkLostPrintMs >= app::kLogPrintIntervalMs) {
        lastLinkLostPrintMs = nowMs;
        Serial.println("link timeout, LED off, motors stopped");
      }
      linkLostPrinted = true;
    }
  } else {
    linkLostPrinted = false;
  }
}