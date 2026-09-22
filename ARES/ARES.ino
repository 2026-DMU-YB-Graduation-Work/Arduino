#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <stddef.h>

#include "simulation_gait.h"
#include "additional_gaits.h"

// ARES 저속 보행/기립/18서보 캘리브레이션 전용 스케치.
// 최종 운용 스케치는 Arduino/main/main.ino이며, 두 스케치는 같은 EEPROM trim 형식을 쓴다.

Adafruit_PWMServoDriver pcaLeft(0x40);
Adafruit_PWMServoDriver pcaRight(0x41);

constexpr uint8_t BOARD_COUNT = 2;
constexpr uint8_t LEG_COUNT_PER_BOARD = 3;
constexpr uint8_t JOINT_COUNT = 3;
constexpr uint8_t TOTAL_SERVOS = 18;
constexpr uint8_t SERVOS_PER_BOARD = LEG_COUNT_PER_BOARD * JOINT_COUNT;
constexpr uint8_t LEFT = 0;
constexpr uint8_t RIGHT = 1;
constexpr uint8_t COXA = 0;
constexpr uint8_t FEMUR = 1;
constexpr uint8_t TIBIA = 2;

constexpr uint16_t SERVO_FREQ = 50;
constexpr uint16_t SLOW_STEP_DELAY_MS = 80;
constexpr uint8_t SLOW_LERP_STEPS = 30;
constexpr uint16_t ENABLE_SERVO_DELAY_MS = 150;
// The trajectory is identical to Webots, but slowed down for a supported
// physical test. Generated frames complete startup plus one steady cycle.
constexpr uint16_t SIM_GAIT_FRAME_DELAY_MS = 80;
constexpr uint32_t I2C_WIRE_TIMEOUT_US = 5000UL;
constexpr float TRIM_STEP_DEG = 1.0f;
constexpr float MAX_ABS_TRIM_DEG = 30.0f;

constexpr uint32_t CALIBRATION_MAGIC = 0x41524553UL;  // "ARES"
// Version 4 anchors the photographed gait-ready pose at the raw 90-degree
// center of every shaft. Reject trims saved with the previous coordinate map.
constexpr uint16_t CALIBRATION_VERSION = 4;

struct ServoCalibration {
  uint16_t pwmMin;
  uint16_t pwmCenter;
  uint16_t pwmMax;
  float calibrationDeg;
  float trimDeg;
};

const float FACTORY_TRIMS[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT] PROGMEM = {
    {{0.0f,   0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}},
    {{0.0f,   0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f,  0.0f, 0.0f}}
};

const float SERVO_DIRECTION[BOARD_COUNT][JOINT_COUNT] = {
    {1.0f, 1.0f, 1.0f},
    {1.0f, 1.0f, 1.0f}
};

// Logical IK commands for the pose at which all 18 horns were installed with
// their servo shafts at 90 degrees.
const float STAND_COMMAND[BOARD_COUNT][JOINT_COUNT] = {
    {0.0f, -39.5f,  35.1f},
    {0.0f,  39.5f, -35.1f}
};

ServoCalibration servoCalibration[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT] = {
    {
        {{164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}},
        {{164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}},
        {{164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}}
    },
    {
        {{164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}},
        {{164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}},
        {{164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}}
    }
};

struct __attribute__((packed)) StoredCalibration {
  uint32_t magic;
  uint16_t version;
  float trims[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT];
  uint32_t checksum;
};

struct LegAddress {
  uint8_t board;
  uint8_t slot;
};

// simulation_gait.h and gait.py order: LF, LM, LR, RF, RM, RR.
const LegAddress SIMULATION_LEGS[6] = {
    {LEFT, 0}, {LEFT, 1}, {LEFT, 2},
    {RIGHT, 0}, {RIGHT, 1}, {RIGHT, 2}
};
// Same physical tripod groups as RaspberryPi/gait.py; independent of gait selection.
const uint8_t NEUTRAL_TRIPODS[2][3] = {{0, 4, 2}, {3, 1, 5}};
constexpr uint16_t ENABLE_TRIPOD_DELAY_MS = 9 * ENABLE_SERVO_DELAY_MS;
float currentCommand[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT];
bool boardReady[BOARD_COUNT] = {false, false};
bool hardwareReady = false;
bool outputsEnabled = false;
bool standReady = false;
bool calibrationMode = false;
bool tibiaNeutralMode = false;
bool motionCancelled = false;
bool i2cBusTimedOut = false;
uint8_t calibrationIndex = 0;
uint16_t simulationGaitFrame = 0;

// Selection changes no PWM; K/W/G must re-establish stand before a new pattern.
const int16_t (*selectedGaitCommands)[18] = SIM_GAIT_CAMERA_FORWARD_COMMANDS;
uint16_t selectedGaitFrameCount = SIM_GAIT_FRAME_COUNT;
uint16_t selectedGaitLoopStart = SIM_GAIT_LOOP_START;

void selectGait(uint8_t mode) {
  selectedGaitCommands = mode == 2 ? RIPPLE_COMMANDS
      : mode == 3 ? WAVE_COMMANDS : SIM_GAIT_CAMERA_FORWARD_COMMANDS;
  selectedGaitFrameCount = mode == 2 ? RIPPLE_FRAME_COUNT
      : mode == 3 ? WAVE_FRAME_COUNT : SIM_GAIT_FRAME_COUNT;
  selectedGaitLoopStart = mode == 2 ? RIPPLE_LOOP_START
      : mode == 3 ? WAVE_LOOP_START : SIM_GAIT_LOOP_START;
  simulationGaitFrame = 0;
  standReady = false;
  Serial.print(F("GAIT selected: "));
  Serial.println(mode == 2 ? F("RIPPLE") : mode == 3 ? F("WAVE") : F("TRIPOD"));
  Serial.println(F("Pose held. Support body and press K before N, or W/G to stand and run."));
}

Adafruit_PWMServoDriver &driverFor(uint8_t board) {
  return board == LEFT ? pcaLeft : pcaRight;
}

uint8_t channelFor(uint8_t slot, uint8_t joint) {
  return slot * JOINT_COUNT + joint;
}

bool latchWireTimeout() {
  if (!Wire.getWireTimeoutFlag()) return false;
  Wire.clearWireTimeoutFlag();
  if (!i2cBusTimedOut) {
    Serial.println(F(
        "I2C TIMEOUT LATCHED: motion/re-arm locked until Mega reset; "
        "best-effort servo OFF remains available."));
  }
  // MPU/PCA devices share one bus in the final robot. Once the controller has
  // timed out it cannot prove either PCA is healthy, even if TWI reset lets a
  // later transaction return. Never re-arm automatically in this boot.
  i2cBusTimedOut = true;
  boardReady[LEFT] = false;
  boardReady[RIGHT] = false;
  hardwareReady = false;
  outputsEnabled = false;
  standReady = false;
  calibrationMode = false;
  tibiaNeutralMode = false;
  motionCancelled = true;
  return true;
}

void markBoardFault(uint8_t board) {
  const bool wasReady = boardReady[board];
  const bool timedOut = latchWireTimeout();
  if (wasReady && !timedOut) {
    Serial.print(F("I2C ERROR: PCA9685 "));
    Serial.print(board == LEFT ? F("0x40") : F("0x41"));
    Serial.println(F(" communication failed. Motion locked until reset."));
  }
  boardReady[board] = false;
  hardwareReady = false;
  outputsEnabled = false;
  standReady = false;
  calibrationMode = false;
  tibiaNeutralMode = false;
  motionCancelled = true;
}

static inline bool validJointCommand(float command, uint8_t board, uint8_t joint) {
  if (!isfinite(command)) return false;
  if (joint == COXA) return command >= -45.0f && command <= 45.0f;
  if (joint == TIBIA) return command >= -85.0f && command <= 85.0f;
  return board == LEFT
      ? command >= -100.0f && command <= 10.0f
      : command >= -10.0f && command <= 100.0f;
}

static inline float standCommand(uint8_t board, uint8_t joint) {
  return STAND_COMMAND[board][joint];
}

static inline float mechanicalNeutralCommand(uint8_t board, uint8_t slot,
                                             uint8_t joint) {
  // Invert commandToPwm() so the final physical servo angle is exactly
  // 90 degrees even when an EEPROM trim is loaded.
  const ServoCalibration &cal = servoCalibration[board][slot][joint];
  return standCommand(board, joint)
      + (90.0f - cal.calibrationDeg - cal.trimDeg)
          / SERVO_DIRECTION[board][joint];
}

bool commandToPwm(float command, uint8_t board, uint8_t slot,
                  uint8_t joint, uint16_t &pwm) {
  // Validate the raw logical IK command before applying the horn-center map.
  if (!validJointCommand(command, board, joint)) return false;
  const ServoCalibration &cal = servoCalibration[board][slot][joint];
  if (cal.pwmMin == 0 || cal.pwmMax > 4095
      || !(cal.pwmMin < cal.pwmCenter && cal.pwmCenter < cal.pwmMax)) return false;

  const float direction = SERVO_DIRECTION[board][joint];
  const float servoAngle
      = cal.calibrationDeg
          + direction * (command - standCommand(board, joint))
          + cal.trimDeg;
  if (!isfinite(servoAngle) || servoAngle <= 0.0f || servoAngle >= 180.0f) return false;

  float value;
  if (servoAngle <= 90.0f) {
    value = cal.pwmMin + (servoAngle / 90.0f) * (cal.pwmCenter - cal.pwmMin);
  } else {
    value = cal.pwmCenter
        + ((servoAngle - 90.0f) / 90.0f) * (cal.pwmMax - cal.pwmCenter);
  }
  pwm = static_cast<uint16_t>(lroundf(value));
  return true;
}

bool applyServo(uint8_t board, uint8_t slot, uint8_t joint) {
  if (i2cBusTimedOut) {
    Serial.println(F("ERROR: I2C timeout is latched; reset Mega before motion."));
    return false;
  }
  if (!boardReady[board]) {
    Serial.println(F("ERROR: target PCA9685 board is not connected."));
    return false;
  }
  uint16_t pwm;
  if (!commandToPwm(currentCommand[board][slot][joint], board, slot, joint, pwm)) {
    Serial.println(F("ERROR: unsafe command/calibration; servo not moved."));
    return false;
  }
  const uint8_t result = driverFor(board).setPWM(
      channelFor(slot, joint), 0, pwm);
  if (result != 0 || Wire.getWireTimeoutFlag()) {
    markBoardFault(board);
    return false;
  }
  return true;
}

void disableServo(uint8_t board, uint8_t slot, uint8_t joint) {
  // 통신 실패로 잠긴 보드에도 OFF를 재시도한다. 순간 오류였다면 토크를 끌 수 있다.
  // Wire's hard timeout keeps this best-effort path bounded even if SDA/SCL is
  // stuck. Do not reject it merely because the fault latch is already set.
  const uint8_t result = driverFor(board).setPWM(
      channelFor(slot, joint), 0, 0);
  if (result != 0 || Wire.getWireTimeoutFlag()) {
    markBoardFault(board);
  }
}

void disableAllServos() {
  for (uint8_t board = 0; board < BOARD_COUNT; ++board)
    for (uint8_t slot = 0; slot < LEG_COUNT_PER_BOARD; ++slot)
      for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint)
        disableServo(board, slot, joint);
  outputsEnabled = false;
  standReady = false;
  calibrationMode = false;
  tibiaNeutralMode = false;
  motionCancelled = true;
  Serial.println(F("SERVOS OFF: torque disabled."));
}

void fillStandCommands(float target[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT]) {
  for (uint8_t board = 0; board < BOARD_COUNT; ++board)
    for (uint8_t slot = 0; slot < LEG_COUNT_PER_BOARD; ++slot)
      for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint)
        target[board][slot][joint] = standCommand(board, joint);
}

void fillMechanicalNeutralCommands(
    float target[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT]) {
  for (uint8_t board = 0; board < BOARD_COUNT; ++board)
    for (uint8_t slot = 0; slot < LEG_COUNT_PER_BOARD; ++slot)
      for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint)
        target[board][slot][joint]
            = mechanicalNeutralCommand(board, slot, joint);
}

void copyCurrent(float target[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT]) {
  memcpy(target, currentCommand, sizeof(currentCommand));
}

bool checkEmergencyInput() {
  while (Serial.available() > 0) {
    const char command = Serial.read();
    if (command == 'o' || command == 'O') {
      disableAllServos();
      return true;
    }
    if (command >= '1' && command <= '3') {
      // Selection is also available during G/W/K; never silently discard it.
      // Hold this pose and require a supported stand before the next pattern.
      motionCancelled = true;
      selectGait(command - '0');
      return true;
    }
    if (command == 'x' || command == 'X') {
      motionCancelled = true;
      Serial.println(F("MOTION HOLD: interpolation cancelled at current pose."));
      return true;
    }
  }
  return false;
}

bool waitWithEmergencyCheck(unsigned long durationMs) {
  const unsigned long startedAt = millis();
  while (millis() - startedAt < durationMs) {
    if (checkEmergencyInput()) return false;
    delay(1);
  }
  return true;
}

bool enableAllAtCurrentPoseSlowly(bool tripodGrouped = false) {
  // 18개 채널 활성화가 끝난 뒤에만 보행 가능 상태로 전환한다.
  // 중간에 X/O가 들어오면 일부 채널만 켜진 상태를 남기지 않는다.
  outputsEnabled = false;
  motionCancelled = false;
  if (tripodGrouped) {
    for (uint8_t group = 0; group < 2; ++group) {
      // Write all nine channels without per-servo delays. Separate PCA boards
      // cannot latch atomically; these are consecutive I2C writes, not exact sync.
      for (uint8_t member = 0; member < 3; ++member) {
        const LegAddress leg = SIMULATION_LEGS[NEUTRAL_TRIPODS[group][member]];
        for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint) {
          if (checkEmergencyInput() || !applyServo(leg.board, leg.slot, joint)) {
            disableAllServos();
            return false;
          }
        }
      }
      // Unknown unpowered shaft positions cannot be interpolated safely.
      if (!waitWithEmergencyCheck(ENABLE_TRIPOD_DELAY_MS)) {
        disableAllServos();
        return false;
      }
    }
    outputsEnabled = true;
    return true;
  }
  for (uint8_t board = 0; board < BOARD_COUNT; ++board) {
    for (uint8_t slot = 0; slot < LEG_COUNT_PER_BOARD; ++slot) {
      for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint) {
        if (!applyServo(board, slot, joint)) {
          disableAllServos();
          return false;
        }
        if (!waitWithEmergencyCheck(ENABLE_SERVO_DELAY_MS)) {
          disableAllServos();
          Serial.println(F("ENABLE CANCELLED: all servo outputs are off."));
          return false;
        }
      }
    }
  }
  outputsEnabled = true;
  return true;
}

bool moveSlowlyTo(const float target[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT]) {
  if (!outputsEnabled) {
    Serial.println(F("ERROR: servos are off. Press S for alignment or K for gait-ready stand."));
    return false;
  }

  float start[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT];
  copyCurrent(start);
  motionCancelled = false;

  for (uint8_t step = 1; step <= SLOW_LERP_STEPS; ++step) {
    const float ratio = static_cast<float>(step) / SLOW_LERP_STEPS;
    for (uint8_t board = 0; board < BOARD_COUNT; ++board) {
      for (uint8_t slot = 0; slot < LEG_COUNT_PER_BOARD; ++slot) {
        for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint) {
          currentCommand[board][slot][joint]
              = start[board][slot][joint]
              + (target[board][slot][joint] - start[board][slot][joint]) * ratio;
          if (!applyServo(board, slot, joint)) {
            motionCancelled = true;
            disableAllServos();
            return false;
          }
        }
      }
    }
    if (!waitWithEmergencyCheck(SLOW_STEP_DELAY_MS)) return false;
  }
  return !motionCancelled;
}

bool slowStand() {
  if (!hardwareReady) {
    Serial.println(F("ERROR: both PCA9685 boards must be connected. Reset after wiring."));
    return false;
  }
  calibrationMode = false;
  tibiaNeutralMode = false;
  standReady = false;
  float target[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT];
  fillStandCommands(target);

  if (!outputsEnabled) {
    memcpy(currentCommand, target, sizeof(currentCommand));
    Serial.println(F("Enabling 18 servos one at a time at calibrated stand pose..."));
    if (!enableAllAtCurrentPoseSlowly()) return false;
  } else if (!moveSlowlyTo(target)) {
    return false;
  }
  simulationGaitFrame = 0;
  standReady = true;
  Serial.println(F("STAND OK: calibrated stand pose."));
  return true;
}

bool slowMechanicalNeutral() {
  if (!hardwareReady) {
    Serial.println(F("ERROR: both PCA9685 boards must be connected. Reset after wiring."));
    return false;
  }
  calibrationMode = false;
  tibiaNeutralMode = false;
  // Mechanical neutral is an alignment pose, not a gait-ready stance.
  standReady = false;
  float target[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT];
  fillMechanicalNeutralCommands(target);

  if (!outputsEnabled) {
    memcpy(currentCommand, target, sizeof(currentCommand));
    Serial.println(F("Neutral by tripod: LF/RM/LR, then RF/LM/RR."));
    if (!enableAllAtCurrentPoseSlowly(true)) return false;
  } else {
    for (uint8_t group = 0; group < 2; ++group) {
      float stage[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT];
      copyCurrent(stage);
      for (uint8_t member = 0; member < 3; ++member) {
        const LegAddress leg = SIMULATION_LEGS[NEUTRAL_TRIPODS[group][member]];
        for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint)
          stage[leg.board][leg.slot][joint] = target[leg.board][leg.slot][joint];
      }
      if (checkEmergencyInput() || !moveSlowlyTo(stage)) return false;
    }
  }
  simulationGaitFrame = 0;
  Serial.println(F("NEUTRAL OK: all 18 servo shafts are at 90 degrees (PWM center)."));
  Serial.println(F("GAIT LOCKED: press K/W/G only with the body supported."));
  return true;
}

bool loadSimulationFrameFromTable(
    const int16_t gaitCommands[][18],
    uint16_t frameIndex, uint16_t frameCount,
    float target[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT]) {
  if (frameIndex >= frameCount) return false;

  for (uint8_t legIndex = 0; legIndex < 6; ++legIndex) {
    const LegAddress leg = SIMULATION_LEGS[legIndex];
    for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint) {
      const uint8_t column = legIndex * JOINT_COUNT + joint;
      const int16_t tenths = static_cast<int16_t>(
          pgm_read_word(&gaitCommands[frameIndex][column]));
      const float command = tenths * 0.1f;
      uint16_t unusedPwm;
      if (!commandToPwm(command, leg.board, leg.slot, joint, unusedPwm)) {
        Serial.print(F("ERROR: simulation frame outside calibrated range: frame="));
        Serial.print(frameIndex + 1);
        Serial.print(F(" leg="));
        switch (legIndex) {
          case 0: Serial.print(F("LF")); break;
          case 1: Serial.print(F("LM")); break;
          case 2: Serial.print(F("LR")); break;
          case 3: Serial.print(F("RF")); break;
          case 4: Serial.print(F("RM")); break;
          default: Serial.print(F("RR")); break;
        }
        Serial.print(F(" joint="));
        if (joint == COXA) Serial.println(F("Coxa"));
        else if (joint == FEMUR) Serial.println(F("Femur"));
        else Serial.println(F("Tibia"));
        return false;
      }
      target[leg.board][leg.slot][joint] = command;
    }
  }
  return true;
}

bool applySimulationFrameFromTable(
    const int16_t gaitCommands[][18], uint16_t frameIndex, uint16_t frameCount) {
  if (!outputsEnabled || !standReady || calibrationMode || tibiaNeutralMode) {
    Serial.println(F("ERROR: press K for gait-ready stand before simulation gait testing."));
    return false;
  }

  float target[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT];
  if (!loadSimulationFrameFromTable(gaitCommands, frameIndex, frameCount, target)) return false;
  memcpy(currentCommand, target, sizeof(currentCommand));

  motionCancelled = false;
  for (uint8_t board = 0; board < BOARD_COUNT; ++board) {
    for (uint8_t slot = 0; slot < LEG_COUNT_PER_BOARD; ++slot) {
      for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint) {
        if (!applyServo(board, slot, joint)) {
          disableAllServos();
          return false;
        }
      }
    }
  }
  return waitWithEmergencyCheck(SIM_GAIT_FRAME_DELAY_MS);
}

bool applySimulationFrame(uint16_t frameIndex) {
  // ARES front is the camera-mounted side, which is planner direction -1.0.
  return applySimulationFrameFromTable(
      selectedGaitCommands, frameIndex, selectedGaitFrameCount);
}

bool executeNextSimulationFrame() {
  Serial.print(F("SIM frame "));
  Serial.print(simulationGaitFrame + 1);
  Serial.print('/');
  Serial.println(selectedGaitFrameCount);
  if (!applySimulationFrame(simulationGaitFrame)) return false;

  ++simulationGaitFrame;
  if (simulationGaitFrame >= selectedGaitFrameCount) {
    simulationGaitFrame = selectedGaitLoopStart;
  }
  return true;
}

bool runLeftRearLiftTest() {
  if (!slowStand()) return false;

  float target[BOARD_COUNT][LEG_COUNT_PER_BOARD][JOINT_COUNT];
  fillStandCommands(target);
  const uint8_t legIndex = 2;  // simulation order LR
  const LegAddress leg = SIMULATION_LEGS[legIndex];
  for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint) {
    const uint8_t column = legIndex * JOINT_COUNT + joint;
    const float command = static_cast<int16_t>(pgm_read_word(
        &SIM_GAIT_COMMANDS[SIM_GAIT_FIRST_LIFT_APEX][column])) * 0.1f;
    uint16_t unusedPwm;
    if (!commandToPwm(command, leg.board, leg.slot, joint, unusedPwm)) {
      Serial.println(F("ERROR: LR lift test is outside calibrated range."));
      return false;
    }
    target[leg.board][leg.slot][joint] = command;
  }

  Serial.println(F("LR LIFT TEST: lifting only 0x40 CH6/7/8 by 30 mm."));
  if (!moveSlowlyTo(target)) return false;
  if (!waitWithEmergencyCheck(1500)) return false;
  return slowStand();
}

void runOneSimulationCycle() {
  if (!slowStand()) return;
  Serial.println(F("Starting camera-forward selected gait: startup + one steady cycle."));
  for (uint16_t frame = 0; frame < selectedGaitFrameCount; ++frame) {
    if (!applySimulationFrameFromTable(
            selectedGaitCommands, frame, selectedGaitFrameCount)) return;
  }
  slowStand();
}

void runContinuousSimulationGait() {
  if (!slowStand()) return;
  Serial.println(F("Continuous camera-forward selected gait. Press X to hold or O for torque off."));
  while (!motionCancelled) {
    if (!executeNextSimulationFrame()) return;
  }
}

uint32_t calibrationChecksum(const StoredCalibration &data) {
  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&data);
  uint32_t value = 2166136261UL;
  for (size_t i = 0; i < offsetof(StoredCalibration, checksum); ++i) {
    value ^= bytes[i];
    value *= 16777619UL;
  }
  return value;
}

void restoreFactoryTrims() {
  for (uint8_t board = 0; board < BOARD_COUNT; ++board)
    for (uint8_t slot = 0; slot < LEG_COUNT_PER_BOARD; ++slot)
      for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint)
        servoCalibration[board][slot][joint].trimDeg
            = pgm_read_float(&FACTORY_TRIMS[board][slot][joint]);
  Serial.println(F("Factory trim values restored in RAM. Press V to save."));
}

bool simulationGaitTableFitsCalibration(
    const int16_t gaitCommands[][18], uint16_t frameCount, bool reportError) {
  for (uint16_t frame = 0; frame < frameCount; ++frame) {
    for (uint8_t legIndex = 0; legIndex < 6; ++legIndex) {
      const LegAddress leg = SIMULATION_LEGS[legIndex];
      for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint) {
        const uint8_t column = legIndex * JOINT_COUNT + joint;
        const float command = static_cast<int16_t>(
            pgm_read_word(&gaitCommands[frame][column])) * 0.1f;
        uint16_t unusedPwm;
        if (!commandToPwm(command, leg.board, leg.slot, joint, unusedPwm)) {
          if (reportError) {
            const ServoCalibration &cal
                = servoCalibration[leg.board][leg.slot][joint];
            const float direction = SERVO_DIRECTION[leg.board][joint];
            const float servoAngle
                = cal.calibrationDeg
                    + direction * (command - standCommand(leg.board, joint))
                    + cal.trimDeg;
            Serial.print(F("UNSAFE GAIT TRIM: frame=")); Serial.print(frame + 1);
            Serial.print(F(" board=0x"));
            Serial.print(leg.board == LEFT ? 0x40 : 0x41, HEX);
            Serial.print(F(" channel=")); Serial.print(channelFor(leg.slot, joint));
            Serial.print(F(" command=")); Serial.print(command, 1);
            Serial.print(F(" trim=")); Serial.print(cal.trimDeg, 1);
            Serial.print(F(" servoAngle=")); Serial.println(servoAngle, 1);
          }
          return false;
        }
      }
    }
  }
  return true;
}

bool simulationGaitFitsCalibration(bool reportError) {
  return simulationGaitTableFitsCalibration(SIM_GAIT_COMMANDS, SIM_GAIT_FRAME_COUNT, reportError)
      && simulationGaitTableFitsCalibration(
          SIM_GAIT_CAMERA_FORWARD_COMMANDS, SIM_GAIT_FRAME_COUNT, reportError)
      && simulationGaitTableFitsCalibration(RIPPLE_COMMANDS, RIPPLE_FRAME_COUNT, reportError)
      && simulationGaitTableFitsCalibration(WAVE_COMMANDS, WAVE_FRAME_COUNT, reportError);
}

bool loadCalibration() {
  StoredCalibration stored;
  EEPROM.get(0, stored);
  if (stored.magic != CALIBRATION_MAGIC
      || stored.version != CALIBRATION_VERSION
      || stored.checksum != calibrationChecksum(stored)) return false;

  for (uint8_t board = 0; board < BOARD_COUNT; ++board) {
    for (uint8_t slot = 0; slot < LEG_COUNT_PER_BOARD; ++slot) {
      for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint) {
        const float trim = stored.trims[board][slot][joint];
        if (!isfinite(trim) || fabs(trim) > MAX_ABS_TRIM_DEG) return false;
      }
    }
  }

  for (uint8_t board = 0; board < BOARD_COUNT; ++board)
    for (uint8_t slot = 0; slot < LEG_COUNT_PER_BOARD; ++slot)
      for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint)
        servoCalibration[board][slot][joint].trimDeg = stored.trims[board][slot][joint];

  // A trim may be valid at the stand pose but still push a gait frame beyond
  // the servo's 0..180 degree range. Never start with such EEPROM data.
  if (!simulationGaitFitsCalibration(true)) {
    restoreFactoryTrims();
    Serial.println(F("EEPROM trims rejected: unsafe for the simulation gait."));
    return false;
  }
  return true;
}

void saveCalibration() {
  if (!simulationGaitFitsCalibration(true)) {
    Serial.println(F("ERROR: trims are unsafe for the simulation gait; EEPROM not changed."));
    return;
  }

  StoredCalibration stored{};
  stored.magic = CALIBRATION_MAGIC;
  stored.version = CALIBRATION_VERSION;
  for (uint8_t board = 0; board < BOARD_COUNT; ++board)
    for (uint8_t slot = 0; slot < LEG_COUNT_PER_BOARD; ++slot)
      for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint)
        stored.trims[board][slot][joint] = servoCalibration[board][slot][joint].trimDeg;
  stored.checksum = calibrationChecksum(stored);
  EEPROM.put(0, stored);
  Serial.println(F("Calibration trims saved to EEPROM for ARES.ino and main.ino."));
}

void calibrationAddress(uint8_t index, uint8_t &board, uint8_t &slot, uint8_t &joint) {
  board = index / SERVOS_PER_BOARD;
  const uint8_t local = index % SERVOS_PER_BOARD;
  slot = local / JOINT_COUNT;
  joint = local % JOINT_COUNT;
}

uint8_t physicalLegIndex(uint8_t board, uint8_t slot) {
  return slot * 2 + (board == RIGHT ? 1 : 0);
}

void printSelectedCalibration() {
  uint8_t board, slot, joint;
  calibrationAddress(calibrationIndex, board, slot, joint);
  const uint8_t leg = physicalLegIndex(board, slot);
  const ServoCalibration &cal = servoCalibration[board][slot][joint];
  Serial.print(F("CAL selected #")); Serial.print(calibrationIndex + 1);
  Serial.print(F(" leg="));
  switch (leg) {
    case 0: Serial.print(F("LF")); break;
    case 1: Serial.print(F("RF")); break;
    case 2: Serial.print(F("LM")); break;
    case 3: Serial.print(F("RM")); break;
    case 4: Serial.print(F("LR")); break;
    default: Serial.print(F("RR")); break;
  }
  Serial.print(F(" joint="));
  if (joint == COXA) Serial.print(F("Coxa"));
  else if (joint == FEMUR) Serial.print(F("Femur"));
  else Serial.print(F("Tibia"));
  Serial.print(F(" base=")); Serial.print(cal.calibrationDeg, 1);
  Serial.print(F(" trim=")); Serial.print(cal.trimDeg, 1);
  Serial.print(F(" command=")); Serial.println(currentCommand[board][slot][joint], 1);
}

void enableSelectedCalibrationServo() {
  if (!hardwareReady) {
    calibrationMode = false;
    tibiaNeutralMode = false;
    Serial.println(F("ERROR: calibration locked because a PCA9685 board is missing."));
    return;
  }
  disableAllServos();
  calibrationMode = true;
  motionCancelled = false;
  uint8_t board, slot, joint;
  calibrationAddress(calibrationIndex, board, slot, joint);
  // outputsEnabled는 18개가 모두 켜진 보행 가능 상태만 뜻한다.
  // 캘리브레이션에서는 선택한 한 채널만 직접 출력한다.
  if (!applyServo(board, slot, joint)) {
    calibrationMode = false;
    disableAllServos();
    return;
  }
  printSelectedCalibration();
}

bool enterCalibrationMode() {
  if (!hardwareReady) {
    Serial.println(F("ERROR: both PCA9685 boards must be connected. Reset after wiring."));
    return false;
  }
  tibiaNeutralMode = false;
  fillStandCommands(currentCommand);
  Serial.println(F("CALIBRATION MODE: only one selected servo is powered."));
  enableSelectedCalibrationServo();
  return calibrationMode;
}

void printSelectedTibiaNeutral() {
  uint8_t board, slot, joint;
  calibrationAddress(calibrationIndex, board, slot, joint);
  const uint8_t leg = physicalLegIndex(board, slot);
  Serial.print(F("TIBIA NEUTRAL: leg="));
  switch (leg) {
    case 0: Serial.print(F("LF")); break;
    case 1: Serial.print(F("RF")); break;
    case 2: Serial.print(F("LM")); break;
    case 3: Serial.print(F("RM")); break;
    case 4: Serial.print(F("LR")); break;
    default: Serial.print(F("RR")); break;
  }
  Serial.print(F(" board=0x"));
  Serial.print(board == LEFT ? 0x40 : 0x41, HEX);
  Serial.print(F(" channel=")); Serial.print(channelFor(slot, joint));
  Serial.print(F(" servoAngle=90.0 PWM="));
  Serial.println(servoCalibration[board][slot][joint].pwmCenter);
  Serial.println(F("Detach/reindex the horn at about 90 degrees. Press O before tightening."));
}

void enableSelectedTibiaNeutralServo() {
  if (!hardwareReady) {
    calibrationMode = false;
    tibiaNeutralMode = false;
    Serial.println(F("ERROR: neutral alignment locked because a PCA9685 board is missing."));
    return;
  }

  uint8_t board, slot, joint;
  calibrationAddress(calibrationIndex, board, slot, joint);
  if (joint != TIBIA) {
    calibrationIndex = (calibrationIndex / JOINT_COUNT) * JOINT_COUNT + TIBIA;
    calibrationAddress(calibrationIndex, board, slot, joint);
  }

  // Raw electrical center: ignore logical command, direction, base and EEPROM trim.
  // Only the selected Tibia is powered; all other servo outputs stay off.
  disableAllServos();
  tibiaNeutralMode = true;
  motionCancelled = false;
  const ServoCalibration &cal = servoCalibration[board][slot][joint];
  if (driverFor(board).setPWM(channelFor(slot, joint), 0, cal.pwmCenter) != 0) {
    markBoardFault(board);
    return;
  }
  printSelectedTibiaNeutral();
}

bool enterTibiaNeutralMode() {
  if (!hardwareReady) {
    Serial.println(F("ERROR: both PCA9685 boards must be connected. Reset after wiring."));
    return false;
  }
  calibrationMode = false;
  calibrationIndex = (calibrationIndex / JOINT_COUNT) * JOINT_COUNT + TIBIA;
  Serial.println(F("TIBIA NEUTRAL MODE: exactly one Tibia is powered at raw PWM center."));
  Serial.println(F("[ / ] selects only Tibias: LF, LM, LR, RF, RM, RR."));
  enableSelectedTibiaNeutralServo();
  return tibiaNeutralMode;
}

void selectCalibrationServo(int8_t direction) {
  if (tibiaNeutralMode) {
    int next = static_cast<int>(calibrationIndex)
        + direction * static_cast<int>(JOINT_COUNT);
    if (next < TIBIA) next = TOTAL_SERVOS - 1;
    if (next >= TOTAL_SERVOS) next = TIBIA;
    calibrationIndex = static_cast<uint8_t>(next);
    enableSelectedTibiaNeutralServo();
    return;
  }
  if (!calibrationMode && !enterCalibrationMode()) return;
  int next = static_cast<int>(calibrationIndex) + direction;
  if (next < 0) next = TOTAL_SERVOS - 1;
  if (next >= TOTAL_SERVOS) next = 0;
  calibrationIndex = static_cast<uint8_t>(next);
  enableSelectedCalibrationServo();
}

void adjustSelectedTrim(float delta) {
  if (tibiaNeutralMode) {
    Serial.println(F("ERROR: raw neutral ignores trim. Press C for trim calibration."));
    return;
  }
  if (!calibrationMode && !enterCalibrationMode()) return;
  uint8_t board, slot, joint;
  calibrationAddress(calibrationIndex, board, slot, joint);
  ServoCalibration &cal = servoCalibration[board][slot][joint];
  const float previous = cal.trimDeg;
  cal.trimDeg = constrain(previous + delta, -MAX_ABS_TRIM_DEG, MAX_ABS_TRIM_DEG);
  if (!applyServo(board, slot, joint)) {
    cal.trimDeg = previous;
    if (hardwareReady) {
      if (!applyServo(board, slot, joint)) {
        disableAllServos();
        return;
      }
      Serial.println(F("Trim rejected: calibrated angle would be unsafe."));
    } else {
      disableAllServos();
      return;
    }
  }
  printSelectedCalibration();
}

void printAllTrims() {
  Serial.println(F("Current trimDeg values (copyable order: left board, right board):"));
  for (uint8_t board = 0; board < BOARD_COUNT; ++board) {
    Serial.println(board == LEFT ? F("LEFT 0x40") : F("RIGHT 0x41"));
    for (uint8_t slot = 0; slot < LEG_COUNT_PER_BOARD; ++slot) {
      Serial.print(F("  {"));
      for (uint8_t joint = 0; joint < JOINT_COUNT; ++joint) {
        Serial.print(servoCalibration[board][slot][joint].trimDeg, 1);
        if (joint < JOINT_COUNT - 1) Serial.print(F(", "));
      }
      Serial.println(F("}"));
    }
  }
}

void printHelp() {
  Serial.println(F("\n=== ARES WEBOTS-MATCHED GAIT/CALIBRATION TEST ==="));
  Serial.println(F("S : 90-degree neutral by tripod A (LF/RM/LR), then B (RF/LM/RR)"));
  Serial.println(F("K : calibrated gait-ready stand / reset gait frames"));
  Serial.println(F("1/2/3 : select Tripod/Ripple/Wave (then K before N)"));
  Serial.println(F("N : execute the next selected gait frame"));
  Serial.println(F("L : supported LR-only 30 mm lift test"));
  Serial.println(F("W : stand + one camera-forward low-speed cycle + stand"));
  Serial.println(F("G : continuous selected low-speed gait"));
  Serial.println(F("X : cancel current interpolation and hold pose"));
  Serial.println(F("O : immediately disable all servo torque"));
  Serial.println(F("C : enter calibration mode (only one servo powered)"));
  Serial.println(F("T : raw Tibia neutral alignment at 90 degrees / PWM center"));
  Serial.println(F("[ / ] : select previous / next servo (T mode: Tibias only)"));
  Serial.println(F("+ / - : selected servo trim +1 / -1 degree"));
  Serial.println(F("0 : selected servo trim = 0"));
  Serial.println(F("P : print all 18 trim values"));
  Serial.println(F("V : save all trims to EEPROM"));
  Serial.println(F("D : restore factory trims (requires O or calibration mode)"));
  Serial.println(F("H : print this help"));
  Serial.println(F("Support the body before S/K/W/G. S is alignment-only; press K before gait."));
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(I2C_WIRE_TIMEOUT_US, true);
  boardReady[LEFT] = pcaLeft.begin();
  boardReady[RIGHT] = pcaRight.begin();
  if (!latchWireTimeout()) {
    if (boardReady[LEFT]) pcaLeft.setPWMFreq(SERVO_FREQ);
    if (boardReady[RIGHT]) pcaRight.setPWMFreq(SERVO_FREQ);
    latchWireTimeout();
  }
  hardwareReady = !i2cBusTimedOut && boardReady[LEFT] && boardReady[RIGHT];

  fillStandCommands(currentCommand);
  disableAllServos();
  const bool loaded = loadCalibration();
  Serial.println(F("BOOT SAFE: all servo outputs remain off; support the body, then press S for 90-degree neutral."));
  Serial.println(loaded
      ? F("EEPROM calibration loaded.")
      : F("No valid EEPROM calibration; using compiled factory trims."));
  if (!hardwareReady) {
    if (!boardReady[LEFT]) Serial.println(F("HARDWARE ERROR: PCA9685 0x40 not found."));
    if (!boardReady[RIGHT]) Serial.println(F("HARDWARE ERROR: PCA9685 0x41 not found."));
    Serial.println(F("Motion commands are locked until both boards are found after reset."));
  }
  printHelp();
}

void loop() {
  if (Serial.available() <= 0) return;
  const char command = Serial.read();
  switch (command) {
    case '1': case '2': case '3': selectGait(command - '0'); break;
    case 's': case 'S': slowMechanicalNeutral(); break;
    case 'k': case 'K': slowStand(); break;
    case 'n': case 'N': executeNextSimulationFrame(); break;
    case 'l': case 'L': runLeftRearLiftTest(); break;
    case 'w': case 'W': runOneSimulationCycle(); break;
    case 'g': case 'G': runContinuousSimulationGait(); break;
    case 'x': case 'X':
      motionCancelled = true;
      Serial.println(F("MOTION HOLD."));
      break;
    case 'o': case 'O': disableAllServos(); break;
    case 'c': case 'C': enterCalibrationMode(); break;
    case 't': case 'T': enterTibiaNeutralMode(); break;
    case '[': selectCalibrationServo(-1); break;
    case ']': selectCalibrationServo(1); break;
    case '+': adjustSelectedTrim(TRIM_STEP_DEG); break;
    case '-': adjustSelectedTrim(-TRIM_STEP_DEG); break;
    case '0':
      if (tibiaNeutralMode) {
        Serial.println(F("ERROR: T mode already outputs raw center; trim is ignored."));
        break;
      }
      if (!calibrationMode && !enterCalibrationMode()) break;
      {
        uint8_t board, slot, joint;
        calibrationAddress(calibrationIndex, board, slot, joint);
        const float previous = servoCalibration[board][slot][joint].trimDeg;
        servoCalibration[board][slot][joint].trimDeg = 0.0f;
        if (!applyServo(board, slot, joint)) {
          servoCalibration[board][slot][joint].trimDeg = previous;
          disableAllServos();
          break;
        }
        printSelectedCalibration();
      }
      break;
    case 'p': case 'P': printAllTrims(); break;
    case 'v': case 'V': saveCalibration(); break;
    case 'd': case 'D':
      if (outputsEnabled) {
        Serial.println(F("ERROR: press O before restoring factory trims."));
        break;
      }
      restoreFactoryTrims();
      if (calibrationMode) enableSelectedCalibrationServo();
      break;
    case 'h': case 'H': case '?': printHelp(); break;
    case '\r': case '\n': break;
    default:
      Serial.print(F("Unknown command: ")); Serial.println(command);
      printHelp();
      break;
  }
}
