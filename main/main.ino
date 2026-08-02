// Raspberry Pi에서 18관절 프레임을 받아 PCA9685 두 개를 제어한다.
// PCA9685 0x40: 왼쪽 LF/LM/LR, PCA9685 0x41: 오른쪽 RF/RM/RR

#include "DHT.h"
#include "I2Cdev.h"
#include "MPU6050.h"
#include "Wire.h"
#include <Adafruit_PWMServoDriver.h>
#include <ArduinoJson.h>
#include <EEPROM.h>
#include <math.h>
#include <stddef.h>

Adafruit_PWMServoDriver pcaLeft(0x40);
Adafruit_PWMServoDriver pcaRight(0x41);

#define SERVO_FREQ 50
#define SERIAL_TIMEOUT_MS 1000UL
#define HANDSHAKE_TIMEOUT_MS 5000UL
#define SENSOR_INTERVAL_MS 2000UL
#define ULTRASONIC_TIMEOUT_US 30000UL
#define ARM_CHANNEL_DELAY_MS 50UL
#define MAX_FRAME_LEN 255
#define SENSOR_TX_SIZE 512
#define CONTROL_TX_SIZE 96

#define CALIBRATION_MAGIC 0x41524553UL
#define CALIBRATION_VERSION 4

#define DHTPIN 8
#define DHTTYPE DHT11
#define TRIG 2
#define ECHO 3
#define GAS A0
#define INTERRUPT_PIN 4

DHT dht(DHTPIN, DHTTYPE);
MPU6050 accelgyro;

// Antdroid antfirm의 좌/우 관절 범위와 기본 기립 명령.
const float JOINT_MIN[2][3] = {
    {-45.0f, -100.0f, -85.0f},
    {-45.0f,  -10.0f, -85.0f}
};
const float JOINT_MAX[2][3] = {
    {45.0f,  10.0f, 85.0f},
    {45.0f, 100.0f, 85.0f}
};
// 사진의 조립 자세에서 모든 축이 90도다. gait.py가 좌우 관절 부호를
// 이미 변환하므로 Arduino에서는 양쪽에 같은 축 방향을 적용한다.
const float SERVO_DIRECTION[2][3] = {
    {1.0f, 1.0f, 1.0f},
    {1.0f, 1.0f, 1.0f}
};
// Antdroid FootHeight=-110 mm, FootDistance=120 mm의 기본 자세.
// 이 논리 명령이 각 서보의 물리적 90도 중심에 대응한다.
const float STAND_COMMAND[2][3] = {
    {0.0f, -39.5f,  35.1f},
    {0.0f,  39.5f, -35.1f}
};

struct ServoCalibration {
    uint16_t pwmMin;
    uint16_t pwmCenter;
    uint16_t pwmMax;
    float calibrationDeg;
    float trimDeg;
};

// 반드시 실제 조립 상태에서 18개 값을 각각 측정해 바꾼다.
// 순서: [보드(0=왼쪽,1=오른쪽)][다리][coxa/femur/tibia]
// calibrationDeg=90은 혼 체결 중심이며, trimDeg만 개별 조립 오차를 보정한다.
// 164/307/451은 50 Hz에서 약 800/1500/2200 us이다.
ServoCalibration servoCalibration[2][3][3] = {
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

// Arduino/ARES/ARES.ino가 저장한 18개 trim을 같은 형식으로 읽는다.
struct __attribute__((packed)) StoredCalibration {
    uint32_t magic;
    uint16_t version;
    float trims[2][3][3];
    uint32_t checksum;
};

uint32_t calibrationChecksum(const StoredCalibration &data) {
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&data);
    uint32_t value = 2166136261UL;
    for (size_t i = 0; i < offsetof(StoredCalibration, checksum); ++i) {
        value ^= bytes[i];
        value *= 16777619UL;
    }
    return value;
}

bool loadStoredCalibration() {
    StoredCalibration stored;
    EEPROM.get(0, stored);
    if (stored.magic != CALIBRATION_MAGIC
        || stored.version != CALIBRATION_VERSION
        || stored.checksum != calibrationChecksum(stored)) {
        return false;
    }

    for (uint8_t board = 0; board < 2; ++board) {
        for (uint8_t leg = 0; leg < 3; ++leg) {
            for (uint8_t joint = 0; joint < 3; ++joint) {
                const float trim = stored.trims[board][leg][joint];
                if (!isfinite(trim) || fabs(trim) > 30.0f) return false;
            }
        }
    }

    for (uint8_t board = 0; board < 2; ++board)
        for (uint8_t leg = 0; leg < 3; ++leg)
            for (uint8_t joint = 0; joint < 3; ++joint)
                servoCalibration[board][leg][joint].trimDeg = stored.trims[board][leg][joint];
    return true;
}

char inputBuffer[MAX_FRAME_LEN + 1];
uint16_t inputLength = 0;
bool discardInputUntilNewline = false;
char controlTx[CONTROL_TX_SIZE];
uint16_t controlTxLength = 0;
uint16_t controlTxOffset = 0;
char sensorTx[SENSOR_TX_SIZE];
uint16_t sensorTxLength = 0;
uint16_t sensorTxOffset = 0;

unsigned long lastCommandAt = 0;
unsigned long lastSensorAt = 0;
bool failSafeActive = false;
bool handshakeComplete = false;
bool mpuConnected = false;
bool pcaReady[2] = {false, false};
bool servoHardwareReady = false;
bool servoOutputsArmed = false;

enum UltrasonicState : uint8_t { US_IDLE, US_TRIGGER_LOW, US_TRIGGER_HIGH, US_WAIT_ECHO };
UltrasonicState ultrasonicState = US_IDLE;
unsigned long ultrasonicStateAtUs = 0;
unsigned long ultrasonicWaitAtUs = 0;
volatile unsigned long echoRiseAtUs = 0;
volatile unsigned long echoDurationUs = 0;
volatile bool echoReady = false;

void onEchoChanged() {
    unsigned long now = micros();
    if (digitalRead(ECHO) == HIGH) {
        echoRiseAtUs = now;
    } else if (echoRiseAtUs != 0) {
        echoDurationUs = now - echoRiseAtUs;
        echoRiseAtUs = 0;
        echoReady = true;
    }
}

bool isValidJointAngle(float angle, uint8_t board, uint8_t joint) {
    return !isnan(angle) && isfinite(angle)
        && angle >= JOINT_MIN[board][joint] && angle <= JOINT_MAX[board][joint];
}

bool angleToCalibratedPwm(float angle, uint8_t board, uint8_t leg,
                          uint8_t joint, uint16_t &pwm) {
    const ServoCalibration &cal = servoCalibration[board][leg][joint];
    if (cal.pwmMin == 0 || cal.pwmMax > 4095
        || !(cal.pwmMin < cal.pwmCenter && cal.pwmCenter < cal.pwmMax)) {
        return false;
    }

    // Check the logical IK command before converting around the horn center.
    if (!isValidJointAngle(angle, board, joint)) return false;
    const float servoAngle = cal.calibrationDeg
        + SERVO_DIRECTION[board][joint]
            * (angle - STAND_COMMAND[board][joint])
        + cal.trimDeg;
    if (!isfinite(servoAngle) || servoAngle <= 0.0f || servoAngle >= 180.0f) {
        return false;
    }

    float value;
    if (servoAngle <= 90.0f) {
        const float ratio = servoAngle / 90.0f;
        value = cal.pwmMin + ratio * (cal.pwmCenter - cal.pwmMin);
    } else {
        const float ratio = (servoAngle - 90.0f) / 90.0f;
        value = cal.pwmCenter + ratio * (cal.pwmMax - cal.pwmCenter);
    }
    pwm = (uint16_t)lroundf(value);
    return true;
}

Adafruit_PWMServoDriver &servoDriver(uint8_t board) {
    return board == 0 ? pcaLeft : pcaRight;
}

void markServoBoardFault(uint8_t board) {
    pcaReady[board] = false;
    servoHardwareReady = false;
    servoOutputsArmed = false;
}

void disableAvailableServoOutputs() {
    for (uint8_t board = 0; board < 2; ++board) {
        // 실패한 보드도 OFF를 재시도하여 순간적인 I2C 오류에 대비한다.
        for (uint8_t channel = 0; channel < 9; ++channel) {
            if (servoDriver(board).setPWM(channel, 0, 0) != 0) {
                markServoBoardFault(board);
                break;
            }
        }
    }
    servoOutputsArmed = false;
}

// 18개 값을 모두 먼저 검증하여, 오류 프레임이 일부 관절에만 적용되지 않게 한다.
bool setAllServos(float left[3][3], float right[3][3]) {
    if (!servoHardwareReady) return false;

    uint16_t pwm[2][3][3];
    for (uint8_t leg = 0; leg < 3; ++leg) {
        for (uint8_t joint = 0; joint < 3; ++joint) {
            if (!angleToCalibratedPwm(left[leg][joint], 0, leg, joint,
                                      pwm[0][leg][joint])
                || !angleToCalibratedPwm(right[leg][joint], 1, leg, joint,
                                         pwm[1][leg][joint])) {
                return false;
            }
        }
    }

    for (uint8_t leg = 0; leg < 3; ++leg) {
        const uint8_t channel = leg * 3;
        for (uint8_t joint = 0; joint < 3; ++joint) {
            if (pcaLeft.setPWM(channel + joint, 0, pwm[0][leg][joint]) != 0) {
                markServoBoardFault(0);
                disableAvailableServoOutputs();
                return false;
            }
            if (pcaRight.setPWM(channel + joint, 0, pwm[1][leg][joint]) != 0) {
                markServoBoardFault(1);
                disableAvailableServoOutputs();
                return false;
            }
        }
    }
    return true;
}

bool standDefault() {
    float neutral[3][3];
    for (uint8_t leg = 0; leg < 3; ++leg) {
        for (uint8_t joint = 0; joint < 3; ++joint) {
            neutral[leg][joint] = STAND_COMMAND[0][joint];
        }
    }
    float neutralRight[3][3];
    for (uint8_t leg = 0; leg < 3; ++leg) {
        for (uint8_t joint = 0; joint < 3; ++joint) {
            neutralRight[leg][joint] = STAND_COMMAND[1][joint];
        }
    }
    return setAllServos(neutral, neutralRight);
}

// HELLO is the explicit arm boundary. At boot every PCA9685 channel remains
// off. Once the supported robot has completed the serial handshake, enable
// one joint at a time in the neutral stand pose. This cannot infer an
// unpowered servo's physical angle, but it avoids an 18-servo simultaneous
// current/position step and makes startup deterministic.
bool armStandSlowly() {
    if (!servoHardwareReady) return false;
    if (servoOutputsArmed) return true;

    uint16_t pwm[2][3][3];
    for (uint8_t board = 0; board < 2; ++board) {
        const float *stand = STAND_COMMAND[board];
        for (uint8_t leg = 0; leg < 3; ++leg) {
            for (uint8_t joint = 0; joint < 3; ++joint) {
                if (!angleToCalibratedPwm(
                        stand[joint], board, leg, joint, pwm[board][leg][joint])) {
                    return false;
                }
            }
        }
    }

    // Alternate left/right legs so no whole side is energised first.
    const uint8_t legOrder[6][2] = {
        {0, 0}, {1, 1}, {0, 2}, {1, 0}, {0, 1}, {1, 2}
    };
    for (uint8_t index = 0; index < 6; ++index) {
        const uint8_t board = legOrder[index][0];
        const uint8_t leg = legOrder[index][1];
        for (uint8_t joint = 0; joint < 3; ++joint) {
            if (servoDriver(board).setPWM(leg * 3 + joint, 0,
                                          pwm[board][leg][joint]) != 0) {
                markServoBoardFault(board);
                disableAvailableServoOutputs();
                return false;
            }
            delay(ARM_CHANNEL_DELAY_MS);
        }
    }
    servoOutputsArmed = true;
    return true;
}

bool controlTxBusy() {
    return controlTxOffset < controlTxLength;
}

void queueControl(const char *message) {
    // Raspberry Pi는 프레임 하나마다 ACK를 기다리므로 정상 동작 중 덮어쓰지 않는다.
    if (controlTxBusy()) return;
    controlTxLength = (uint16_t)snprintf(controlTx, sizeof(controlTx), "%s\n", message);
    if (controlTxLength >= sizeof(controlTx)) controlTxLength = sizeof(controlTx) - 1;
    controlTxOffset = 0;
}

void queueFrameResult(bool accepted, unsigned long sequence, const char *reason) {
    if (controlTxBusy()) return;
    if (accepted) {
        controlTxLength = (uint16_t)snprintf(
            controlTx, sizeof(controlTx), "ACK:FRAME:%lu\n", sequence);
    } else {
        controlTxLength = (uint16_t)snprintf(
            controlTx, sizeof(controlTx), "NACK:FRAME:%lu:%s\n",
            sequence, reason == NULL ? "UNKNOWN" : reason);
    }
    if (controlTxLength >= sizeof(controlTx)) controlTxLength = sizeof(controlTx) - 1;
    controlTxOffset = 0;
}

void writePending(char *buffer, uint16_t length, uint16_t &offset) {
    if (offset >= length) return;
    int available = Serial.availableForWrite();
    if (available <= 0) return;
    uint16_t remaining = length - offset;
    uint16_t count = remaining < (uint16_t)available ? remaining : (uint16_t)available;
    offset += (uint16_t)Serial.write((const uint8_t *)buffer + offset, count);
}

void serviceSerialTransmit() {
    // SENSOR 한 줄을 보내기 시작했다면 끝까지 보내 JSON/ACK 행이 섞이지 않게 한다.
    if (sensorTxOffset > 0 && sensorTxOffset < sensorTxLength) {
        writePending(sensorTx, sensorTxLength, sensorTxOffset);
        if (sensorTxOffset >= sensorTxLength) sensorTxLength = sensorTxOffset = 0;
        return;
    }
    if (controlTxBusy()) {
        writePending(controlTx, controlTxLength, controlTxOffset);
        if (controlTxOffset >= controlTxLength) controlTxLength = controlTxOffset = 0;
        return;
    }
    if (sensorTxLength > 0) {
        writePending(sensorTx, sensorTxLength, sensorTxOffset);
        if (sensorTxOffset >= sensorTxLength) sensorTxLength = sensorTxOffset = 0;
    }
}

void prepareSensorFrame(long distanceMm) {
    if (sensorTxLength > 0) return;

    int16_t ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
    if (mpuConnected) accelgyro.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    const float humidity = dht.readHumidity();
    const float airTemp = dht.readTemperature();

    StaticJsonDocument<384> doc;
    doc["millis"] = millis();
    JsonObject gyro = doc.createNestedObject("gyro");
    if (mpuConnected) {
        // MPU6050 기본 범위: gyro ±250 dps(131 LSB/dps), accel ±2g(16384 LSB/g).
        gyro["gyroX"] = gx / 131.0f; gyro["gyroY"] = gy / 131.0f; gyro["gyroZ"] = gz / 131.0f;
        gyro["accelX"] = ax * (9.80665f / 16384.0f);
        gyro["accelY"] = ay * (9.80665f / 16384.0f);
        gyro["accelZ"] = az * (9.80665f / 16384.0f);
    } else {
        gyro["gyroX"] = nullptr; gyro["gyroY"] = nullptr; gyro["gyroZ"] = nullptr;
        gyro["accelX"] = nullptr; gyro["accelY"] = nullptr; gyro["accelZ"] = nullptr;
    }
    JsonObject distance = doc.createNestedObject("distance");
    if (distanceMm < 0) distance["front"] = nullptr;
    else distance["front"] = (distanceMm + 5L) / 10L;
    distance["unit"] = "cm";
    JsonObject gas = doc.createNestedObject("gas");
    gas["level"] = analogRead(GAS);
    gas["unit"] = "adc";
    JsonObject dht11 = doc.createNestedObject("dht11");
    if (isnan(airTemp) || isnan(humidity)) {
        dht11["temperature"] = nullptr;
        dht11["humidity"] = nullptr;
    } else {
        dht11["temperature"] = airTemp;
        dht11["humidity"] = humidity;
    }

    const size_t measuredLength = measureJson(doc);
    if (measuredLength == 0 || measuredLength + 9 > sizeof(sensorTx)) return;
    memcpy(sensorTx, "SENSOR:", 7);
    size_t jsonLength = serializeJson(doc, sensorTx + 7, sizeof(sensorTx) - 8);
    sensorTx[7 + jsonLength] = '\n';
    sensorTx[8 + jsonLength] = '\0';
    sensorTxLength = (uint16_t)(jsonLength + 8);
    sensorTxOffset = 0;
}

void startUltrasonicMeasurement() {
    noInterrupts();
    echoReady = false;
    echoRiseAtUs = 0;
    interrupts();
    digitalWrite(TRIG, LOW);
    ultrasonicStateAtUs = micros();
    ultrasonicState = US_TRIGGER_LOW;
}

void serviceSensors() {
    const unsigned long nowMs = millis();
    const unsigned long nowUs = micros();

    if (ultrasonicState == US_IDLE) {
        if (handshakeComplete && sensorTxLength == 0
            && nowMs - lastSensorAt >= SENSOR_INTERVAL_MS) {
            lastSensorAt = nowMs;
            startUltrasonicMeasurement();
        }
        return;
    }
    if (ultrasonicState == US_TRIGGER_LOW && nowUs - ultrasonicStateAtUs >= 2UL) {
        digitalWrite(TRIG, HIGH);
        ultrasonicStateAtUs = nowUs;
        ultrasonicState = US_TRIGGER_HIGH;
        return;
    }
    if (ultrasonicState == US_TRIGGER_HIGH && nowUs - ultrasonicStateAtUs >= 10UL) {
        digitalWrite(TRIG, LOW);
        ultrasonicWaitAtUs = nowUs;
        ultrasonicState = US_WAIT_ECHO;
        return;
    }
    if (ultrasonicState != US_WAIT_ECHO) return;

    bool ready;
    unsigned long duration;
    noInterrupts();
    ready = echoReady;
    duration = echoDurationUs;
    if (ready) echoReady = false;
    interrupts();

    if (ready || nowUs - ultrasonicWaitAtUs >= ULTRASONIC_TIMEOUT_US) {
        const long distanceMm = ready ? (long)(duration * 0.17f) : -1L;
        ultrasonicState = US_IDLE;
        prepareSensorFrame(distanceMm);
    }
}

bool processCommand(const char *json, unsigned long &sequence, const char *&reason) {
    StaticJsonDocument<512> doc;
    DeserializationError error = deserializeJson(doc, json);
    if (error) { reason = "BAD_JSON"; return false; }
    if (!doc["seq"].is<unsigned long>()) { reason = "NO_SEQ"; return false; }
    sequence = doc["seq"].as<unsigned long>();
    if (!servoOutputsArmed) { reason = "NOT_ARMED"; return false; }
    if (!doc["L"].is<JsonArray>() || !doc["R"].is<JsonArray>()
        || doc["L"].size() != 3 || doc["R"].size() != 3) {
        reason = "BAD_SHAPE"; return false;
    }

    float left[3][3], right[3][3];
    for (uint8_t leg = 0; leg < 3; ++leg) {
        if (!doc["L"][leg].is<JsonArray>() || !doc["R"][leg].is<JsonArray>()
            || doc["L"][leg].size() != 3 || doc["R"][leg].size() != 3) {
            reason = "BAD_SHAPE"; return false;
        }
        for (uint8_t joint = 0; joint < 3; ++joint) {
            left[leg][joint] = doc["L"][leg][joint] | NAN;
            right[leg][joint] = doc["R"][leg][joint] | NAN;
            if (!isValidJointAngle(left[leg][joint], 0, joint)
                || !isValidJointAngle(right[leg][joint], 1, joint)) {
                reason = "ANGLE_RANGE"; return false;
            }
        }
    }
    if (!setAllServos(left, right)) {
        reason = servoHardwareReady ? "CALIBRATION_RANGE" : "SERVO_HW";
        return false;
    }

    lastCommandAt = millis();
    failSafeActive = false;
    return true;
}

void processLine(const char *line) {
    if (strcmp(line, "HELLO") == 0) {
        if (!servoHardwareReady) {
            queueControl("NACK:HELLO:SERVO_HW");
            return;
        }
        if (!armStandSlowly()) {
            queueControl("NACK:HELLO:ARM_FAILED");
            return;
        }
        handshakeComplete = true;
        lastCommandAt = millis();
        lastSensorAt = millis();
        failSafeActive = false;
        queueControl("ACK:HELLO");
        return;
    }
    if (strcmp(line, "PING") == 0) { queueControl("ACK:PING"); return; }
    if (!handshakeComplete) { queueControl("NACK:NO_HANDSHAKE"); return; }

    unsigned long sequence = 0;
    const char *reason = NULL;
    bool accepted = processCommand(line, sequence, reason);
    queueFrameResult(accepted, sequence, reason);
}

void serviceSerialReceive() {
    while (Serial.available() > 0) {
        const char c = (char)Serial.read();
        if (c == '\n') {
            if (discardInputUntilNewline) {
                discardInputUntilNewline = false;
                inputLength = 0;
                continue;
            }
            if (inputLength > 0) {
                inputBuffer[inputLength] = '\0';
                processLine(inputBuffer);
                inputLength = 0;
            }
        } else if (c != '\r') {
            if (discardInputUntilNewline) continue;
            if (inputLength >= MAX_FRAME_LEN) {
                inputLength = 0;
                discardInputUntilNewline = true;
                queueControl("NACK:FRAME:0:FRAME_TOO_LONG");
            } else {
                inputBuffer[inputLength++] = c;
            }
        }
    }
}

void setup() {
    Serial.begin(115200);
    Wire.begin();
    dht.begin();
    accelgyro.initialize();
    mpuConnected = accelgyro.testConnection();

    pinMode(TRIG, OUTPUT);
    pinMode(ECHO, INPUT);
    pinMode(GAS, INPUT);
    pinMode(INTERRUPT_PIN, INPUT);
    digitalWrite(TRIG, LOW);
    attachInterrupt(digitalPinToInterrupt(ECHO), onEchoChanged, CHANGE);

    pcaReady[0] = pcaLeft.begin();
    pcaReady[1] = pcaRight.begin();
    if (pcaReady[0]) pcaLeft.setPWMFreq(SERVO_FREQ);
    if (pcaReady[1]) pcaRight.setPWMFreq(SERVO_FREQ);
    servoHardwareReady = pcaReady[0] && pcaReady[1];
    disableAvailableServoOutputs();
    const bool calibrationLoaded = loadStoredCalibration();
    lastCommandAt = millis();
    lastSensorAt = millis();

    Serial.println(calibrationLoaded
        ? "CALIBRATION:EEPROM_LOADED"
        : "CALIBRATION:COMPILED_DEFAULTS");
    if (!pcaReady[0]) Serial.println("SERVO_HW:PCA9685_0X40_FAILED");
    if (!pcaReady[1]) Serial.println("SERVO_HW:PCA9685_0X41_FAILED");
    Serial.println(servoHardwareReady
        ? "ARES_READY:OUTPUTS_OFF:HELLO_TO_ARM"
        : "ARES_NOT_READY:SERVO_HW");
    if (!mpuConnected) Serial.println("SENSOR_WARN:MPU6050_FAILED");
}

void loop() {
    serviceSerialReceive();

    const unsigned long now = millis();
    if (!handshakeComplete && now - lastCommandAt > HANDSHAKE_TIMEOUT_MS) {
        lastCommandAt = now;
        queueControl("ARES_READY");
    }
    if (handshakeComplete && !failSafeActive
        && now - lastCommandAt > SERIAL_TIMEOUT_MS) {
        // Hold the last fully validated frame. Jumping to stand here can make
        // a robot that lost communication mid-swing fall more violently.
        // Raspberry Pi reconnect/next accepted frame resumes from this hold.
        failSafeActive = true;
        queueControl(servoHardwareReady && servoOutputsArmed
            ? "STATUS:SERIAL_TIMEOUT:HOLD"
            : "STATUS:SERIAL_TIMEOUT:SERVO_HW_FAILED");
    }

    serviceSensors();
    serviceSerialTransmit();
}
