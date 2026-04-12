#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

// 서보 사양에 따라 미세 조정 (일반적으로 150~600)
#define SERVOMIN  150 
#define SERVOMAX  600 

void setup() {
  Serial.begin(115200);
  Serial.println("18 Servo Calibration Start - Setting to 90 degrees");

  pwm.begin();
  pwm.setPWMFreq(60);  // 아날로그 서보용 60Hz

  // 0번부터 15번(첫 번째 PCA9685)까지 모두 90도로 이동
  // 만약 PCA9685를 두 개 쓴다면 두 번째 보드도 처리해야 합니다.
  for (uint8_t i = 0; i < 16; i++) {
    setServoAngle(i, 90);
  }
}

void loop() {
  // 중심점 유지
}

void setServoAngle(uint8_t n, float angle) {
  int pulse = map(angle, 0, 180, SERVOMIN, SERVOMAX);
  pwm.setPWM(n, 0, pulse);
}
