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
    └── hexapod.ino    (JSON 파싱 → PCA9685 PWM)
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
ARES.ino는 걷기 테스트용 아두이노 코드
최종은 main.ino를 넣을거임