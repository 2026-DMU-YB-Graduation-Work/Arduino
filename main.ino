// hexapod.ino
// 라즈베리파이로부터 시리얼 JSON 수신
// → PCA9685 두 개로 18개 서보 PWM 제어
// PCA9685 0x40: 왼쪽 다리 (1,3,5번)
// PCA9685 0x41: 오른쪽 다리 (2,4,6번)

#include "DHT.h"
#include "I2Cdev.h"
#include "MPU6050.h"
#include "Wire.h"
#include <Adafruit_PWMServoDriver.h>
#include <ArduinoJson.h>
#include <math.h>

// ── PCA9685 인스턴스 ──
Adafruit_PWMServoDriver pca_left  = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver pca_right = Adafruit_PWMServoDriver(0x41);

// ── 서보 PWM 범위 (실제 서보에 맞게 캘리브레이션 필요) ──
#define SERVO_FREQ   50     // 50Hz
#define PWM_MIN     150     // 0도
#define PWM_MAX     600     // 180도
#define SERVO_MID   375     // 90도 (중립)
#define SERIAL_TIMEOUT_MS 1000
#define MAX_FRAME_LEN 256
#define HANDSHAKE_TIMEOUT_MS 5000
#define SENSOR_INTERVAL_MS 2000

// ── 센서 핀 설정 ──
#define DHTPIN 8
#define DHTTYPE DHT11
#define TRIG 2
#define ECHO 3
#define GAS A0
#define INTERRUPT_PIN 4

#define HC_SR04_TRIG_PIN TRIG
#define HC_SR04_ECHO_PIN ECHO
#define DHT11_PIN DHTPIN
#define MQ2_PIN GAS
#define MPU6050_ADDR 0x68

DHT dht(DHTPIN, DHTTYPE);
MPU6050 accelgyro;

const float COXA_MIN = -60.0;
const float COXA_MAX = 60.0;
const float FEMUR_MIN = -90.0;
const float FEMUR_MAX = 90.0;
const float TIBIA_MIN = -150.0;
const float TIBIA_MAX = 0.0;

String inputBuffer = "";
unsigned long lastCommandAt = 0;
unsigned long lastSensorAt = 0;
bool failSafeActive = false;
bool handshakeComplete = false;

// ── 관절 오프셋 보정값 (조립 오차 보정, 단위: 도) ──
// [다리1~3][coxa, femur, tibia]
float left_offset[3][3]  = {{0,0,0},{0,0,0},{0,0,0}};
float right_offset[3][3] = {{0,0,0},{0,0,0},{0,0,0}};

// ── 관절 방향 보정값 ──
//  1: 명령 각도와 같은 방향, -1: 명령 각도와 반대 방향
// 실제 조립 후 한 관절이 반대로 움직이면 해당 값만 1/-1로 바꾸면 됩니다.
int left_direction[3][3]  = {{ 1,  1,  1}, { 1,  1,  1}, { 1,  1,  1}};
int right_direction[3][3] = {{-1, -1, -1}, {-1, -1, -1}, {-1, -1, -1}};

// ── 논리 각도 → PWM 변환 ──
int angleToPwm(float angle, float minAngle, float maxAngle) {
    angle = constrain(angle, minAngle, maxAngle);
    float ratio = (angle - minAngle) / (maxAngle - minAngle);
    return PWM_MIN + (int)((PWM_MAX - PWM_MIN) * ratio);
}

// ── 서보 각도 설정 ──
void setServo(Adafruit_PWMServoDriver& pca, int channel, float angle, float minAngle, float maxAngle) {
    pca.setPWM(channel, 0, angleToPwm(angle, minAngle, maxAngle));
}

bool isValidJointAngle(float angle, float minAngle, float maxAngle) {
    return !isnan(angle) && angle >= minAngle && angle <= maxAngle;
}

float applyServoAdjust(float angle, float offset, int direction, float minAngle, float maxAngle) {
    float midAngle = (minAngle + maxAngle) * 0.5;
    return midAngle + (angle - midAngle) * direction + offset;
}

void setAdjustedServo(Adafruit_PWMServoDriver& pca, int channel, float angle,
                      float offset, int direction, float minAngle, float maxAngle) {
    setServo(pca, channel, applyServoAdjust(angle, offset, direction, minAngle, maxAngle),
             minAngle, maxAngle);
}

long readDistanceMm() {
    digitalWrite(HC_SR04_TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(HC_SR04_TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(HC_SR04_TRIG_PIN, LOW);

    long duration = pulseIn(HC_SR04_ECHO_PIN, HIGH, 30000UL);
    if (duration == 0) {
        return -1;
    }
    return ((float)(340 * duration) / 1000) / 2;
}

void printJsonFloatOrNull(float value, int digits) {
    if (isnan(value)) {
        Serial.print("null");
    } else {
        Serial.print(value, digits);
    }
}

void sendSensorFrame() {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
    float humidity = dht.readHumidity();
    float airTemp = dht.readTemperature();
    long distanceMm = readDistanceMm();
    int gasRaw = analogRead(MQ2_PIN);
    bool dhtOk = !isnan(humidity) && !isnan(airTemp);
    bool mpuOk = accelgyro.testConnection();

    if (mpuOk) {
        accelgyro.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    }

    Serial.print("SENSOR:{\"millis\":");
    Serial.print(millis());
    Serial.print(",\"gyro\":{\"gyroX\":");
    printJsonFloatOrNull(mpuOk ? gx : NAN, 0);
    Serial.print(",\"gyroY\":");
    printJsonFloatOrNull(mpuOk ? gy : NAN, 0);
    Serial.print(",\"gyroZ\":");
    printJsonFloatOrNull(mpuOk ? gz : NAN, 0);
    Serial.print(",\"accelX\":");
    printJsonFloatOrNull(mpuOk ? ax : NAN, 0);
    Serial.print(",\"accelY\":");
    printJsonFloatOrNull(mpuOk ? ay : NAN, 0);
    Serial.print(",\"accelZ\":");
    printJsonFloatOrNull(mpuOk ? az : NAN, 0);
    Serial.print("},\"distance\":{\"front\":");
    if (distanceMm < 0) {
        Serial.print("null");
    } else {
        Serial.print(distanceMm);
    }
    Serial.print(",\"unit\":\"mm\"");
    Serial.print("},\"gas\":{\"raw\":");
    Serial.print(gasRaw);
    Serial.print("},\"dht11\":{\"temperature\":");
    printJsonFloatOrNull(dhtOk ? airTemp : NAN, 1);
    Serial.print(",\"humidity\":");
    printJsonFloatOrNull(dhtOk ? humidity : NAN, 1);
    Serial.println("}}");
}

// ── 18개 서보 일괄 설정 ──
// angles_left[3][3]: 왼쪽 다리 [다리번호][coxa,femur,tibia]
// angles_right[3][3]: 오른쪽 다리
void setAllServos(float left[3][3], float right[3][3]) {
    for (int leg = 0; leg < 3; leg++) {
        int ch_base = leg * 3;
        // 왼쪽 (0x40)
        setAdjustedServo(pca_left, ch_base + 0, left[leg][0],
                         left_offset[leg][0], left_direction[leg][0], COXA_MIN, COXA_MAX);
        setAdjustedServo(pca_left, ch_base + 1, left[leg][1],
                         left_offset[leg][1], left_direction[leg][1], FEMUR_MIN, FEMUR_MAX);
        setAdjustedServo(pca_left, ch_base + 2, left[leg][2],
                         left_offset[leg][2], left_direction[leg][2], TIBIA_MIN, TIBIA_MAX);
        // 오른쪽 (0x41)
        setAdjustedServo(pca_right, ch_base + 0, right[leg][0],
                         right_offset[leg][0], right_direction[leg][0], COXA_MIN, COXA_MAX);
        setAdjustedServo(pca_right, ch_base + 1, right[leg][1],
                         right_offset[leg][1], right_direction[leg][1], FEMUR_MIN, FEMUR_MAX);
        setAdjustedServo(pca_right, ch_base + 2, right[leg][2],
                         right_offset[leg][2], right_direction[leg][2], TIBIA_MIN, TIBIA_MAX);
    }
}

// ── 기본 자세 (모든 서보 중립) ──
void standDefault() {
    float neutral[3][3] = {{0, 45, -90}, {0, 45, -90}, {0, 45, -90}};
    setAllServos(neutral, neutral);
}

// ── JSON 파싱 및 서보 제어 ──
bool processCommand(const String& jsonStr) {
    StaticJsonDocument<512> doc;
    DeserializationError err = deserializeJson(doc, jsonStr);

    if (err) {
        Serial.print("JSON 파싱 오류: ");
        Serial.println(err.c_str());
        return false;
    }

    if (!doc["L"].is<JsonArray>() || !doc["R"].is<JsonArray>()) {
        Serial.println("JSON 형식 오류: L/R 배열 없음");
        return false;
    }

    // {"L":[[c,f,t],[c,f,t],[c,f,t]],"R":[[c,f,t],[c,f,t],[c,f,t]]}
    float left[3][3], right[3][3];

    for (int i = 0; i < 3; i++) {
        if (!doc["L"][i].is<JsonArray>() || !doc["R"][i].is<JsonArray>()) {
            Serial.println("JSON 형식 오류: 다리 배열 없음");
            return false;
        }

        left[i][0]  = doc["L"][i][0]  | NAN;
        left[i][1]  = doc["L"][i][1]  | NAN;
        left[i][2]  = doc["L"][i][2]  | NAN;
        right[i][0] = doc["R"][i][0]  | NAN;
        right[i][1] = doc["R"][i][1]  | NAN;
        right[i][2] = doc["R"][i][2]  | NAN;

        if (!isValidJointAngle(left[i][0], COXA_MIN, COXA_MAX) ||
            !isValidJointAngle(left[i][1], FEMUR_MIN, FEMUR_MAX) ||
            !isValidJointAngle(left[i][2], TIBIA_MIN, TIBIA_MAX) ||
            !isValidJointAngle(right[i][0], COXA_MIN, COXA_MAX) ||
            !isValidJointAngle(right[i][1], FEMUR_MIN, FEMUR_MAX) ||
            !isValidJointAngle(right[i][2], TIBIA_MIN, TIBIA_MAX)) {
            Serial.println("각도 범위 오류");
            return false;
        }
    }

    setAllServos(left, right);
    lastCommandAt = millis();
    failSafeActive = false;
    return true;
}

void processLine(const String& line) {
    if (line == "HELLO") {
        handshakeComplete = true;
        lastCommandAt = millis();
        failSafeActive = false;
        Serial.println("ACK:HELLO");
        return;
    }

    if (line == "PING") {
        Serial.println("ACK:PING");
        return;
    }

    if (!handshakeComplete) {
        Serial.println("NACK:NO_HANDSHAKE");
        return;
    }

    processCommand(line);
}

void setup() {
    Serial.begin(115200);
    Wire.begin();
    dht.begin();
    accelgyro.initialize();

    pinMode(HC_SR04_TRIG_PIN, OUTPUT);
    pinMode(HC_SR04_ECHO_PIN, INPUT);
    pinMode(MQ2_PIN, INPUT);
    pinMode(INTERRUPT_PIN, INPUT);

    if (!accelgyro.testConnection()) {
        Serial.println("MPU6050 connection failed");
    }

    // PCA9685 초기화
    pca_left.begin();
    pca_left.setPWMFreq(SERVO_FREQ);
    pca_right.begin();
    pca_right.setPWMFreq(SERVO_FREQ);

    delay(100);
    standDefault();
    lastCommandAt = millis();

    Serial.println("ARES_READY");
}

void loop() {
    // 시리얼 데이터 수신 (줄바꿈 기준)
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n') {
            if (inputBuffer.length() > 0) {
                processLine(inputBuffer);
                inputBuffer = "";
            }
        } else if (c != '\r') {
            if (inputBuffer.length() >= MAX_FRAME_LEN) {
                inputBuffer = "";
                Serial.println("프레임 길이 초과");
            } else {
                inputBuffer += c;
            }
        }
    }

    if (!handshakeComplete && millis() - lastCommandAt > HANDSHAKE_TIMEOUT_MS) {
        lastCommandAt = millis();
        Serial.println("ARES_READY");
    }

    if (handshakeComplete && !failSafeActive && millis() - lastCommandAt > SERIAL_TIMEOUT_MS) {
        standDefault();
        failSafeActive = true;
        Serial.println("Serial timeout: standDefault");
    }

    if (handshakeComplete && millis() - lastSensorAt >= SENSOR_INTERVAL_MS) {
        lastSensorAt = millis();
        sendSensorFrame();
    }
}
