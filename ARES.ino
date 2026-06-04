#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwmL = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver pwmR = Adafruit_PWMServoDriver(0x41);

#define SERVO_FREQ 50
#define USMIN 800
#define USMAX 2200
#define SERVO_MIN_ANGLE 45
#define SERVO_MAX_ANGLE 135

// ─────────────────────────────────────────────────────────────
// 캘리브레이션 오프셋
// 양수(+) : 해당 서보 각도를 올림
// 음수(-) : 해당 서보 각도를 내림
//
// 방향 보정
//  1 : 명령 각도와 같은 방향
// -1 : 명령 각도와 반대 방향
//
// 현재 증상: 왼쪽 앞다리(Leg1) 펨러가 혼자 들려있음
//   → FEMUR 오프셋을 + 방향으로 조금씩 올려서 내려앉히세요
//   → 예: 5씩 바꿔가면서 테스트
// ─────────────────────────────────────────────────────────────
struct Offset { int coxa, femur, tibia; };
struct Direction { int8_t coxa, femur, tibia; };

Offset offsets[6] = {
  // coxa  femur  tibia
  {   0,   -10,    5  },  // Leg1: 왼쪽 앞
  {   0,     10,    0  },  // Leg2: 오른쪽 앞
  {   0,     0,    0  },  // Leg3: 왼쪽 중간
  {   0,    15,    5  },  // Leg4: 오른쪽 중간
  {   0,     0,    0  },  // Leg5: 왼쪽 뒤
  {   0,     10,   0  },  // Leg6: 오른쪽 뒤
};

Direction directions[6] = {
  // coxa  femur  tibia
  {   1,     1,    1  },  // Leg1: 왼쪽 앞
  {  -1,    -1,   -1  },  // Leg2: 오른쪽 앞
  {   1,     1,    1  },  // Leg3: 왼쪽 중간
  {  -1,    -1,   -1  },  // Leg4: 오른쪽 중간
  {   1,     1,    1  },  // Leg5: 왼쪽 뒤
  {  -1,    -1,   -1  },  // Leg6: 오른쪽 뒤
};
// ─────────────────────────────────────────────────────────────

#define COXA_N  90
#define FEMUR_N 90
#define TIBIA_N 90

#define STEP_DELAY   80
#define LERP_STEPS   24
#define COXA_SWING   8
#define FEMUR_LIFT   10
#define TIBIA_COMP   5
#define SUBSTEP_PAUSE 250

struct Leg {
  Adafruit_PWMServoDriver* drv;
  uint8_t ch;
  int8_t  dir;
  int coxa, femur, tibia;
};

Leg legs[6] = {
  {&pwmL, 0,  1, COXA_N, FEMUR_N, TIBIA_N},
  {&pwmR, 0, -1, COXA_N, FEMUR_N, TIBIA_N},
  {&pwmL, 3,  1, COXA_N, FEMUR_N, TIBIA_N},
  {&pwmR, 3, -1, COXA_N, FEMUR_N, TIBIA_N},
  {&pwmL, 6,  1, COXA_N, FEMUR_N, TIBIA_N},
  {&pwmR, 6, -1, COXA_N, FEMUR_N, TIBIA_N},
};

int GRP_A[3] = {0, 3, 4};
int GRP_B[3] = {1, 2, 5};
int debugStep = 0;

void setAngle(Adafruit_PWMServoDriver &drv, uint8_t ch, int angle) {
  angle = constrain(angle, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);
  drv.writeMicroseconds(ch, map(angle, 0, 180, USMIN, USMAX));
}

int applyServoAdjust(int angle, int neutral, int8_t direction, int offset) {
  return neutral + (angle - neutral) * direction + offset;
}

// 방향 보정과 오프셋을 반영해서 실제 서보에 적용
void applyLeg(int i) {
  setAngle(*legs[i].drv, legs[i].ch,
           applyServoAdjust(legs[i].coxa, COXA_N, directions[i].coxa, offsets[i].coxa));
  setAngle(*legs[i].drv, legs[i].ch + 1,
           applyServoAdjust(legs[i].femur, FEMUR_N, directions[i].femur, offsets[i].femur));
  setAngle(*legs[i].drv, legs[i].ch + 2,
           applyServoAdjust(legs[i].tibia, TIBIA_N, directions[i].tibia, offsets[i].tibia));
}

void applyAll() {
  for (int i = 0; i < 6; i++) applyLeg(i);
}

int lerp(int a, int b, int step) {
  return a + (b - a) * step / LERP_STEPS;
}

void moveToTargets(int targets[6][3]) {
  int starts[6][3];

  for (int i = 0; i < 6; i++) {
    starts[i][0] = legs[i].coxa;
    starts[i][1] = legs[i].femur;
    starts[i][2] = legs[i].tibia;
  }

  for (int step = 1; step <= LERP_STEPS; step++) {
    for (int i = 0; i < 6; i++) {
      legs[i].coxa  = lerp(starts[i][0], targets[i][0], step);
      legs[i].femur = lerp(starts[i][1], targets[i][1], step);
      legs[i].tibia = lerp(starts[i][2], targets[i][2], step);
    }
    applyAll();
    delay(STEP_DELAY);
  }
}

void copyCurrentTargets(int targets[6][3]) {
  for (int i = 0; i < 6; i++) {
    targets[i][0] = legs[i].coxa;
    targets[i][1] = legs[i].femur;
    targets[i][2] = legs[i].tibia;
  }
}

void standUp() {
  for (int i = 0; i < 6; i++) {
    legs[i].coxa  = COXA_N;
    legs[i].femur = FEMUR_N;
    legs[i].tibia = TIBIA_N;
  }
  applyAll();
  debugStep = 0;
}

void liftGroup(int* group) {
  int targets[6][3];
  copyCurrentTargets(targets);

  for (int g = 0; g < 3; g++) {
    int leg = group[g];
    targets[leg][1] = FEMUR_N - FEMUR_LIFT;
    targets[leg][2] = TIBIA_N + TIBIA_COMP;
  }

  moveToTargets(targets);
}

void liftOneLeg(int leg) {
  int targets[6][3];
  copyCurrentTargets(targets);

  targets[leg][1] = FEMUR_N - FEMUR_LIFT;
  targets[leg][2] = TIBIA_N + TIBIA_COMP;

  moveToTargets(targets);
}

void swingGroupForwardAndPushStance(int* swingGrp, int* stanceGrp) {
  int targets[6][3];
  copyCurrentTargets(targets);

  for (int g = 0; g < 3; g++) {
    int swingLeg = swingGrp[g];
    targets[swingLeg][0] = COXA_N + legs[swingLeg].dir * COXA_SWING;

    int stanceLeg = stanceGrp[g];
    targets[stanceLeg][0] = COXA_N - legs[stanceLeg].dir * COXA_SWING;
    targets[stanceLeg][1] = FEMUR_N;
    targets[stanceLeg][2] = TIBIA_N;
  }

  moveToTargets(targets);
}

void lowerGroup(int* group) {
  int targets[6][3];
  copyCurrentTargets(targets);

  for (int g = 0; g < 3; g++) {
    int leg = group[g];
    targets[leg][1] = FEMUR_N;
    targets[leg][2] = TIBIA_N;
  }

  moveToTargets(targets);
}

void lowerOneLeg(int leg) {
  int targets[6][3];
  copyCurrentTargets(targets);

  targets[leg][1] = FEMUR_N;
  targets[leg][2] = TIBIA_N;

  moveToTargets(targets);
}

void tripodStep(int* swingGrp, int* stanceGrp) {
  liftGroup(swingGrp);
  delay(SUBSTEP_PAUSE);
  swingGroupForwardAndPushStance(swingGrp, stanceGrp);
  delay(SUBSTEP_PAUSE);
  lowerGroup(swingGrp);
  delay(SUBSTEP_PAUSE);
}

void walkForward() {
  tripodStep(GRP_A, GRP_B);
  tripodStep(GRP_B, GRP_A);
}

void runDebugStep() {
  int leg = debugStep / 2;
  bool lift = (debugStep % 2) == 0;

  Serial.print("Debug Leg");
  Serial.print(leg + 1);
  Serial.println(lift ? " lift" : " down");

  if (lift) {
    liftOneLeg(leg);
  } else {
    lowerOneLeg(leg);
  }

  debugStep = (debugStep + 1) % 12;
}

void setup() {
  Serial.begin(9600);
  Wire.begin();
  pwmL.begin(); pwmL.setPWMFreq(SERVO_FREQ);
  pwmR.begin(); pwmR.setPWMFreq(SERVO_FREQ);

  standUp();
  Serial.println("Standing. Send W to walk, N for one-leg debug step, S to stand.");
}

void loop() {
  if (Serial.available()) {
    char command = Serial.read();
    if (command == 'w' || command == 'W') {
      walkForward();
    } else if (command == 'n' || command == 'N') {
      runDebugStep();
    } else if (command == 's' || command == 'S') {
      standUp();
      Serial.println("Standing.");
    }
  }
}
