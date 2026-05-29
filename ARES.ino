#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwmL = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver pwmR = Adafruit_PWMServoDriver(0x41);

#define SERVO_FREQ 50
#define USMIN 600
#define USMAX 2400

// ─────────────────────────────────────────────────────────────
// 캘리브레이션 오프셋 — 이 값만 조정하면 됩니다
// 양수(+) : 해당 서보 각도를 올림
// 음수(-) : 해당 서보 각도를 내림
//
// 현재 증상: 왼쪽 앞다리(Leg1) 펨러가 혼자 들려있음
//   → FEMUR 오프셋을 + 방향으로 조금씩 올려서 내려앉히세요
//   → 예: 5씩 바꿔가면서 테스트
// ─────────────────────────────────────────────────────────────
struct Offset { int coxa, femur, tibia; };

Offset offsets[6] = {
  // coxa  femur  tibia
  {   0,   -10,    5  },  // Leg1: 왼쪽 앞  ← 여기 femur 값 조정
  {   0,     10,    0  },  // Leg2: 오른쪽 앞
  {   0,     0,    0  },  // Leg3: 왼쪽 중간
  {   0,    15,    5  },  // Leg4: 오른쪽 중간
  {   0,     0,    0  },  // Leg5: 왼쪽 뒤
  {   0,     10,   0  },  // Leg6: 오른쪽 뒤
};
// ─────────────────────────────────────────────────────────────

#define COXA_N  90
#define FEMUR_N 90
#define TIBIA_N 90

#define STEP_DELAY   35
#define LERP_STEPS   14
#define COXA_SWING   25
#define FEMUR_LIFT   40
#define TIBIA_COMP   20

struct Leg {
  Adafruit_PWMServoDriver* drv;
  uint8_t ch;
  int8_t  dir;
  int coxa, femur, tibia;
};

Leg legs[6] = {
  {&pwmL, 0, -1, COXA_N, FEMUR_N, TIBIA_N},
  {&pwmR, 0, -1, COXA_N, FEMUR_N, TIBIA_N},
  {&pwmL, 3, -1, COXA_N, FEMUR_N, TIBIA_N},
  {&pwmR, 3, -1, COXA_N, FEMUR_N, TIBIA_N},
  {&pwmL, 6, -1, COXA_N, FEMUR_N, TIBIA_N},
  {&pwmR, 6, -1, COXA_N, FEMUR_N, TIBIA_N},
};

int GRP_A[3] = {0, 3, 4};
int GRP_B[3] = {1, 2, 5};

void setAngle(Adafruit_PWMServoDriver &drv, uint8_t ch, int angle) {
  angle = constrain(angle, 0, 180);
  drv.writeMicroseconds(ch, map(angle, 0, 180, USMIN, USMAX));
}

// 오프셋을 반영해서 실제 서보에 적용
void applyLeg(int i) {
  setAngle(*legs[i].drv, legs[i].ch,     legs[i].coxa  + offsets[i].coxa);
  setAngle(*legs[i].drv, legs[i].ch + 1, legs[i].femur + offsets[i].femur);
  setAngle(*legs[i].drv, legs[i].ch + 2, legs[i].tibia + offsets[i].tibia);
}

void applyAll() {
  for (int i = 0; i < 6; i++) applyLeg(i);
}

int lerp(int a, int b, int step) {
  return a + (b - a) * step / LERP_STEPS;
}

void standUp() {
  for (int i = 0; i < 6; i++) {
    legs[i].coxa  = COXA_N;
    legs[i].femur = FEMUR_N;
    legs[i].tibia = TIBIA_N;
  }
  applyAll();
}

void phase(int* swingGrp, int* stanceGrp) {
  int swStart[3][3], stStart[3][3];
  int swTarget[3][3], stTarget[3][3];

  for (int g = 0; g < 3; g++) {
    int s = swingGrp[g];
    int t = stanceGrp[g];

    swStart[g][0]  = legs[s].coxa;
    swStart[g][1]  = legs[s].femur;
    swStart[g][2]  = legs[s].tibia;
    swTarget[g][0] = COXA_N + legs[s].dir * COXA_SWING;
    swTarget[g][1] = FEMUR_N - FEMUR_LIFT;
    swTarget[g][2] = TIBIA_N + TIBIA_COMP;

    stStart[g][0]  = legs[t].coxa;
    stStart[g][1]  = legs[t].femur;
    stStart[g][2]  = legs[t].tibia;
    stTarget[g][0] = COXA_N - legs[t].dir * COXA_SWING;
    stTarget[g][1] = FEMUR_N;
    stTarget[g][2] = TIBIA_N;
  }

  for (int step = 1; step <= LERP_STEPS; step++) {
    for (int g = 0; g < 3; g++) {
      int s = swingGrp[g];
      legs[s].coxa  = lerp(swStart[g][0], swTarget[g][0], step);
      legs[s].femur = lerp(swStart[g][1], swTarget[g][1], step);
      legs[s].tibia = lerp(swStart[g][2], swTarget[g][2], step);

      int t = stanceGrp[g];
      legs[t].coxa  = lerp(stStart[g][0], stTarget[g][0], step);
      legs[t].femur = lerp(stStart[g][1], stTarget[g][1], step);
      legs[t].tibia = lerp(stStart[g][2], stTarget[g][2], step);
    }
    applyAll();
    delay(STEP_DELAY);
  }
}

void walkForward() {
  phase(GRP_A, GRP_B);
  phase(GRP_B, GRP_A);
}

void setup() {
  Serial.begin(9600);
  Wire.begin();
  pwmL.begin(); pwmL.setPWMFreq(SERVO_FREQ);
  pwmR.begin(); pwmR.setPWMFreq(SERVO_FREQ);

  standUp();
  Serial.println("Standing. Check Leg1 femur position.");
  delay(2000);
}

void loop() {
  if (Serial.available()) {
    char command = Serial.read();
    if (command == 'w' || command == 'W') {
      walkForward();
    } else if (command == 's' || command == 'S') {
      standUp();
      Serial.println("Stopped.");
    }
  }
}
