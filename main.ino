// hexapod.ino
// 라즈베리파이로부터 시리얼 JSON 수신
// → PCA9685 두 개로 18개 서보 PWM 제어
// PCA9685 0x40: 왼쪽 다리 (1,3,5번)
// PCA9685 0x41: 오른쪽 다리 (2,4,6번)

#include <Wire.h>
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

const float COXA_MIN = -60.0;
const float COXA_MAX = 60.0;
const float FEMUR_MIN = -90.0;
const float FEMUR_MAX = 90.0;
const float TIBIA_MIN = -150.0;
const float TIBIA_MAX = 0.0;

String inputBuffer = "";
unsigned long lastCommandAt = 0;
bool failSafeActive = false;
bool handshakeComplete = false;

// ── 관절 오프셋 보정값 (조립 오차 보정, 단위: 도) ──
// [다리1~3][coxa, femur, tibia]
float left_offset[3][3]  = {{0,0,0},{0,0,0},{0,0,0}};
float right_offset[3][3] = {{0,0,0},{0,0,0},{0,0,0}};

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

// ── 18개 서보 일괄 설정 ──
// angles_left[3][3]: 왼쪽 다리 [다리번호][coxa,femur,tibia]
// angles_right[3][3]: 오른쪽 다리
void setAllServos(float left[3][3], float right[3][3]) {
    for (int leg = 0; leg < 3; leg++) {
        int ch_base = leg * 3;
        // 왼쪽 (0x40)
        setServo(pca_left,  ch_base + 0, left[leg][0]  + left_offset[leg][0], COXA_MIN, COXA_MAX);
        setServo(pca_left,  ch_base + 1, left[leg][1]  + left_offset[leg][1], FEMUR_MIN, FEMUR_MAX);
        setServo(pca_left,  ch_base + 2, left[leg][2]  + left_offset[leg][2], TIBIA_MIN, TIBIA_MAX);
        // 오른쪽 (0x41)
        setServo(pca_right, ch_base + 0, right[leg][0] + right_offset[leg][0], COXA_MIN, COXA_MAX);
        setServo(pca_right, ch_base + 1, right[leg][1] + right_offset[leg][1], FEMUR_MIN, FEMUR_MAX);
        setServo(pca_right, ch_base + 2, right[leg][2] + right_offset[leg][2], TIBIA_MIN, TIBIA_MAX);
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
}
