# Arduino
Arduino Control
```
React (WASD 입력)
    │ WebSocket
    ▼
Spring 백엔드
    │ MQTT
    ▼
라즈베리파이
    ├── ik.py          (역기구학 계산 → 18개 관절각 → JSON)
    ├── gait.py        (보행패턴 시퀀서)
    ├── mqtt_bridge.py (MQTT 수신 → 명령 해석)
    ├── sensor.py      (센서 읽기 → MQTT publish)
    └── flask_stream.py (카메라 스트리밍 → React)
         │ Serial (JSON)
         ▼
아두이노 (Mega)
    └── main/main.ino (JSON 파싱 → PCA9685 PWM)
         │ I2C
         ├── PCA9685 (0x40) → 왼쪽 다리 9개 서보
         └── PCA9685 (0x41) → 오른쪽 다리 9개 서보
```
```
앞
   1         2
  (L)       (R)
   3         4
  (L)       (R)
   5         6
  (L)       (R)
        뒤

PCA9685 0x40 (왼쪽: 1,3,5번 다리)
CH  0: 다리1 Coxa   CH  1: 다리1 Femur   CH  2: 다리1 Tibia
CH  3: 다리3 Coxa   CH  4: 다리3 Femur   CH  5: 다리3 Tibia
CH  6: 다리5 Coxa   CH  7: 다리5 Femur   CH  8: 다리5 Tibia

PCA9685 0x41 (오른쪽: 2,4,6번 다리)
CH  0: 다리2 Coxa   CH  1: 다리2 Femur   CH  2: 다리2 Tibia
CH  3: 다리4 Coxa   CH  4: 다리4 Femur   CH  5: 다리4 Tibia
CH  6: 다리6 Coxa   CH  7: 다리6 Femur   CH  8: 다리6 Tibia
```
## 스케치 구조

- `main/main.ino`: 라즈베리파이와 연동하는 최종 통합 스케치
- `ARES/ARES.ino`: 저속 기립·단계별 보행·18서보 캘리브레이션 시험 스케치

Arduino는 폴더명과 동일한 `.ino` 파일을 메인 스케치로 사용하므로 두 스케치를 하나의
폴더에 합치지 않는다.

## 시리얼 관절 프레임

```json
{"seq":1,"L":[[0,-39.5,35.1],[0,-39.5,35.1],[0,-39.5,35.1]],"R":[[0,39.5,-35.1],[0,39.5,-35.1],[0,39.5,-35.1]]}
```

관절 명령은 Antdroid 원본 `antfirm`의 IK 부호를 따른다. 위 프레임은
`FootHeight=-110 mm`, `FootDistance=120 mm`와 일치하며 중립 명령은 왼쪽
`0/-39.5/+35.1°`, 오른쪽 `0/+39.5/-35.1°`다. 실제 혼은 이 자세에서 18개
서보축을 모두 90도에 두고 체결했으므로 Arduino는 다음 식으로 논리 명령을 물리축에
매핑한다.

```text
servoAngle = 90 + direction * (command - standCommand) + trimDeg
direction  = LEFT {+1,+1,+1}, RIGHT {+1,+1,+1}
```

따라서 trim이 0이면 위 중립 프레임의 18개 물리축은 모두 정확히 90도다. 개별 조립
오차만 시험용 `ARES.ino`에서 `trimDeg`로 보정한다. 좌표계가 바뀌었으므로 EEPROM
형식 버전은 4이며 이전 버전에서 저장한 trim은 자동으로 거부한다.

`main.ino`는 수락한 프레임에 `ACK:FRAME:<seq>`, 거부한 프레임에
`NACK:FRAME:<seq>:<reason>`을 반환한다.

전원 직후 `main.ino`는 모든 PCA9685 출력을 끈 상태로 유지한다. `HELLO`는 명시적
ARM 경계이며, 받침대 위에서 두 보드와 calibration이 유효할 때만 좌우 다리를 번갈아
한 관절씩 중립 기립 PWM으로 활성화한 뒤 `ACK:HELLO`를 반환한다. 18개 채널을 동시에
켜지 않지만 위치 피드백이 없는 hobby servo의 무전원 각도를 알 수는 없으므로 최초 ARM은
반드시 받침대 위에서 수행한다. ARM 실패는 `NACK:HELLO:ARM_FAILED`, ARM 전 frame은
`NACK:FRAME:<seq>:NOT_ARMED`로 거부한다.

직렬 frame이 1초 동안 오지 않으면 마지막 검증 PWM을 유지하고
`STATUS:SERIAL_TIMEOUT:HOLD`를 반환한다. HOLD는 torque-off가 아니므로 실제 비상
상황에서는 전원 차단 또는 시험 스케치의 `O`를 사용해야 한다.

## 안전 시험 및 캘리브레이션

먼저 `ARES/ARES.ino`를 Mega에 업로드하고 시리얼 모니터를 `115200 baud`로 연다.
전원 직후에는 모든 서보 출력이 꺼져 있으므로 로봇 몸체를 받침대에 올린 뒤 시험한다.
시작할 때 PCA9685 `0x40`, `0x41`을 모두 확인하며, 하나라도 감지되지 않으면 동작
명령을 잠근다. 동작 중 I2C 전송 실패가 발생해도 가능한 출력을 모두 해제하고 동작을
잠근다. 배선을 바로잡은 뒤 Mega를 재시작한다.

| 명령 | 동작 |
|---|---|
| `C` | 캘리브레이션 모드 진입. 선택한 서보 하나만 활성화 |
| `T` | Tibia 기계 중립 정렬 모드. 선택한 Tibia 하나만 실제 90도/PWM center로 활성화하며 command·direction·trim은 무시 |
| `[` / `]` | 이전/다음 서보 선택. `T` 모드에서는 LF→LM→LR→RF→RM→RR Tibia만 순환 |
| `+` / `-` | 선택 서보의 `trimDeg`를 1도씩 조절 |
| `0` | 선택 서보 trim을 0도로 초기화 |
| `P` | 18개 trim 출력 |
| `V` | trim을 EEPROM에 저장 |
| `D` | 코드의 기본 trim 복원. 전체 출력 중에는 거부되며, 저장하려면 `V` 추가 입력 |
| `S` | 받침대 위에서 18개 서보를 순차 활성화하여 모든 서보축을 기계적 중립 90도(PWM center)로 이동. 보행은 잠금 상태 유지 |
| `K` | 보정된 기립 자세를 적용하고 단계별 보행 시험을 활성화 |
| `N` | Webots와 동일한 Tripod 보행 프레임을 한 프레임씩 실행 |
| `L` | 받침대 위에서 LR 다리만 30 mm 들어 올렸다가 기립 자세로 복귀 |
| `W` | 기립 → Webots와 동일한 저속 Tripod 1주기 → 기립 자동 시험 |
| `G` | Webots와 동일한 Tripod 보행을 저속으로 연속 실행 |
| `X` | 현재 보간을 중단하고 마지막 자세 유지 |
| `O` | 모든 서보 토크 즉시 해제 |
| `H` | 도움말 출력 |

전체 서보 혼의 기계적 중립을 확인할 때는 로봇 몸체를 반드시 받친 뒤 `S`를 사용한다.
`S`는 EEPROM trim을 역산하여 최종 서보축이 모두 정확히 90도가 되게 하지만 보행 잠금은
유지한다. `K`는 같은 논리 기립 명령에 저장된 trim을 적용하고 단계별 보행 시험을
활성화한다. 따라서 trim이 0이면 `S`와 `K`의 물리축 위치는 모두 center로 동일하다.
보행 명령 전에 반드시 `K`가 성공해야 한다.

방향표는 Antdroid 원본처럼 좌우 부호 변환이 끝난 논리 명령에 동일하게 적용한다. 실제
Coxa의 배선·장착 방향은 위치 피드백 없이 코드만으로 확정할 수 없으므로, 바닥 보행 전에
받침대 위 `N` 단계 시험에서 좌우 발이 의도한 전후 방향으로 움직이는지 반드시 확인한다.

Tibia 혼을 다시 조립할 때는 먼저 혼을 서보축에서 분리하고 로봇 몸체를 받친다.
`T`를 누르면 LF Tibia 하나만 `pwmCenter=307`(50 Hz에서 약 1500 us)로 이동한다.
`[`/`]`로 정렬할 Tibia를 고른 뒤 Femur와 Tibia가 약 90도를 이루는 가장 가까운
스플라인에 혼을 맞춘다. 나사를 조이기 전에는 `O`로 토크를 끄고, 재조립 후 `T`로
중립을 다시 확인한다. 이 모드는 EEPROM trim을 적용하거나 변경하지 않는다.

`ARES/simulation_gait.h`의 0.1도 명령 테이블은
`RaspberryPi/gait.py`의 `TripodGaitPlanner.next_frame(1.0)`과 `IK.py`가 생성한
값이다. 따라서 Webots와 실제 로봇은 Antdroid 원본과 같은 110 mm 중립 높이,
120 mm 발 거리, 40 mm 전체 보폭(원본 step=20), 30 mm 발 들기를 사용한다.
한 반주기의 전반부에는 swing 발을 중립 XY로 들어 올리면서 지지 삼각대가 바닥을
밀고, 후반부에는 들린 발을 앞으로 내려놓는다.
첫 12프레임은 중립 자세에서 보행 궤적으로
진입하고 이후 24프레임은 각도 단절 없이 반복된다. 실제 장비 시험에서는 안전을 위해
프레임 간격을 120 ms로 늘렸다.

EEPROM에 버전 4로 저장한 trim은 최종 `main/main.ino`도 시작할 때 자동으로 읽는다. 유효한
저장값이 없으면 코드에 작성된 기본 `trimDeg`를 사용한다.
최종 스케치도 두 PCA9685의 초기화와 매 PWM 전송 결과를 검사하며, 실패한 프레임은
`NACK:FRAME:<seq>:SERVO_HW`로 거부한다. 시작 시 보드가 준비되지 않았으면 Pi의
핸드셰이크도 `NACK:HELLO:SERVO_HW`로 거부한다.

## 컴파일과 실제 장비 acceptance

```bash
arduino-cli compile --fqbn arduino:avr:mega Arduino/main
arduino-cli compile --fqbn arduino:avr:mega Arduino/ARES
```

1. SBEC 전류 한계, 공통 GND, PCA9685 `0x40/0x41`, 비상 전원 차단 수단을 확인한다.
2. 받침대 위에서 `ARES.ino`의 `T`, `S`, `C`, `K`, `L`, `W` 순서로 중심·trim·간섭을 확인한다.
3. `main.ino` 부팅 출력 OFF와 `HELLO` ARM의 순차 활성화를 확인한다.
4. 보행 중 Pi USB를 분리해 1초 이내 `HOLD`와 재연결 전 자세 유지를 확인한다.
5. frame ACK와 command-result `APPLIED/FAILED`가 관제 화면까지 도달하는지 확인한다.
6. 무부하 10분 시험에 brownout, I2C 오류, stall/과열, 기계 간섭이 없어야 바닥 저속
   시험으로 진행한다.
