// hexapod.ino
// 라즈베리파이로부터 시리얼 JSON 수신
// → PCA9685 두 개로 18개 서보 PWM 제어
// PCA9685 0x40: 왼쪽 다리 (1,3,5번)
// PCA9685 0x41: 오른쪽 다리 (2,4,6번)

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <ArduinoJson.h>

// ── PCA9685 인스턴스 ──
Adafruit_PWMServoDriver pca_left  = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver pca_right = Adafruit_PWMServoDriver(0x41);

// ── 서보 PWM 범위 (실제 서보에 맞게 캘리브레이션 필요) ──
#define SERVO_FREQ   50     // 50Hz
#define PWM_MIN     150     // 0도
#define PWM_MAX     600     // 180도
#define SERVO_MID   375     // 90도 (중립)

// ── 관절 오프셋 보정값 (조립 오차 보정, 단위: 도) ──
// [다리1~3][coxa, femur, tibia]
float left_offset[3][3]  = {{0,0,0},{0,0,0},{0,0,0}};
float right_offset[3][3] = {{0,0,0},{0,0,0},{0,0,0}};

// ── 각도 → PWM 변환 ──
int angleToPwm(float angle) {
    angle = constrain(angle, 0, 180);
    return (int)map(angle, 0, 180, PWM_MIN, PWM_MAX);
}

// ── 서보 각도 설정 ──
void setServo(Adafruit_PWMServoDriver& pca, int channel, float angle) {
    angle = constrain(angle + 90.0, 0, 180);  // -90~90 → 0~180 변환
    pca.setPWM(channel, 0, angleToPwm(angle));
}

// ── 18개 서보 일괄 설정 ──
// angles_left[3][3]: 왼쪽 다리 [다리번호][coxa,femur,tibia]
// angles_right[3][3]: 오른쪽 다리
void setAllServos(float left[3][3], float right[3][3]) {
    for (int leg = 0; leg < 3; leg++) {
        int ch_base = leg * 3;
        // 왼쪽 (0x40)
        setServo(pca_left,  ch_base + 0, left[leg][0]  + left_offset[leg][0]);
        setServo(pca_left,  ch_base + 1, left[leg][1]  + left_offset[leg][1]);
        setServo(pca_left,  ch_base + 2, left[leg][2]  + left_offset[leg][2]);
        // 오른쪽 (0x41)
        setServo(pca_right, ch_base + 0, right[leg][0] + right_offset[leg][0]);
        setServo(pca_right, ch_base + 1, right[leg][1] + right_offset[leg][1]);
        setServo(pca_right, ch_base + 2, right[leg][2] + right_offset[leg][2]);
    }
}

// ── 기본 자세 (모든 서보 중립) ──
void standDefault() {
    float neutral[3][3] = {{0, 45, -90}, {0, 45, -90}, {0, 45, -90}};
    setAllServos(neutral, neutral);
}

// ── JSON 파싱 및 서보 제어 ──
void processCommand(const String& jsonStr) {
    StaticJsonDocument<512> doc;
    DeserializationError err = deserializeJson(doc, jsonStr);

    if (err) {
        Serial.print("JSON 파싱 오류: ");
        Serial.println(err.c_str());
        return;
    }

    // {"L":[[c,f,t],[c,f,t],[c,f,t]],"R":[[c,f,t],[c,f,t],[c,f,t]]}
    float left[3][3], right[3][3];

    for (int i = 0; i < 3; i++) {
        left[i][0]  = doc["L"][i][0];
        left[i][1]  = doc["L"][i][1];
        left[i][2]  = doc["L"][i][2];
        right[i][0] = doc["R"][i][0];
        right[i][1] = doc["R"][i][1];
        right[i][2] = doc["R"][i][2];
    }

    setAllServos(left, right);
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

    Serial.println("READY");
}

String inputBuffer = "";

void loop() {
    // 시리얼 데이터 수신 (줄바꿈 기준)
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n') {
            if (inputBuffer.length() > 0) {
                processCommand(inputBuffer);
                inputBuffer = "";
            }
        } else {
            inputBuffer += c;
        }
    }
}
