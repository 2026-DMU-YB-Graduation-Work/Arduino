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
