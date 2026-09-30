# Arduino
Arduino Control
```
React (WASD 입력)
    │ REST/JWT 명령 (상태 수신은 STOMP)
    ▼
Spring 백엔드
    │ MQTT
    ▼
라즈베리파이
    ├── IK.py          (역기구학 계산 → 18개 관절각)
    ├── gait.py        (보행패턴 시퀀서)
    └── app.py         (MQTT 명령·결과, Arduino 센서 수신, 원본 영상)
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
모든 Pi 프레임은 마지막 `crc` 필드 앞까지의 ASCII 바이트에 대한 FNV-1a 32비트
체크섬을 포함한다. `main.ino`는 배열과 숫자를 사용하거나 PWM을 쓰기 전에 이를
검증하며 누락·불일치는 `NACK:FRAME:<seq>:CHECKSUM`으로 거부한다.
마지막으로 수락한 프레임과 바이트 단위로 동일한 `seq` 재전송은 ACK 유실 복구로
간주한다. 이때 PWM을 다시 쓰거나 motion watchdog 시간을 갱신하지 않고 ACK만 다시
보낸다. 같은 `seq`에 다른 내용이 들어오면 `NACK:FRAME:<seq>:SEQUENCE_REUSE`로
거부한다. Pi는 `ACK_TIMEOUT`, `BAD_SHAPE`, `ANGLE_RANGE`, `CHECKSUM`에 한해 최초
전송부터 0.95초 안에서 동일 프레임을 0.2초 간격으로 최대 네 번 재전송할 수 있다.

동작 watchdog은 수신 버퍼를 처리하기 전과 각 완성 명령을 적용하기 직전에 검사한다.
따라서 제한시간이 지난 뒤 들어온 프레임이나 HELLO로 비중립 timeout 잠금을 우회할 수
없다. 이미 성공한 동일 모드 HELLO는 ACK만 재전송하고 마지막 동작 시각은 갱신하지 않는다.

## MPU6050 자세 추정과 시리얼 우선순위

`main.ino`는 MPU6050의 가속도·자이로 14바이트를 `micros()` 기준 100 Hz로 읽는다.
실제 INT 배선이 확정되지 않았고 Mega의 4번 핀은 외부 인터럽트 핀이 아니므로 MPU
인터럽트는 사용하지 않는다. 지연된 주기를 몰아서 실행하지 않고 누락 횟수로 기록해
보행 명령 처리 시간을 침범하지 않는다.

부팅 후 로봇이 움직이지 않는 상태의 연속 200개 샘플로 자이로 bias를 계산한다. 중간에
움직임이 검출되면 보정 샘플을 처음부터 다시 모은다. Roll/Pitch는 자이로 적분과 중력
가속도를 complementary filter로 결합하며, MPU6050만으로 기준을 잡을 수 없는 yaw는
자세 보정에 사용하지 않는다.

최신 자세는 25 Hz의 짧은 단일 행으로 Raspberry Pi에 전달된다.

```text
IMU:{"seq":42,"millis":1234,"roll":1.25,"pitch":-2.5,"valid":true,"calibrated":true,"sampleAgeMs":3,"consecutiveFailures":0}
```

IMU 송신은 오래된 값이 쌓이는 큐가 아니라 최신값 한 개만 유지한다. 새 sample sequence,
failure count 또는 bus fault 상태가 바뀔 때만 전송하며 동일한 stale sequence를 25 Hz로
반복하지 않는다. 이미 한 행을 보내기 시작했다면 행이 섞이지 않게 끝까지 전송하지만, 다음 행 경계에서는 관절 프레임
`ACK/NACK`를 IMU와 `SENSOR`보다 먼저 전송한다. Raspberry Pi는 개행 전까지 부분 수신
바이트를 보관하므로 USB read timeout이 행 중간에 발생해도 ACK를 두 행으로 오인하지 않는다.
Pi의 5초 수신 watchdog은 임의 바이트가 아니라 형식이 유효한 완성 `ACK/IMU/SENSOR`
레코드만 생존 신호로 인정한다. 따라서 깨진 바이트가 연속 유입되어도 재연결이 무기한
미뤄지지 않는다.

기존 `SENSOR:`는 약 2초 주기를 유지하며 마지막 IMU와 다음 진단 객체를 포함한다.

```json
{
  "posture": {
    "roll": 1.25,
    "pitch": -2.5,
    "state": "ACTIVE",
    "sampleAgeMs": 3,
    "sequence": 42,
    "sampleRateHz": 100.0,
    "consecutiveFailures": 0
  }
}
```

`state`는 `DISABLED`, `ACTIVE`, `CALIBRATING`, `STALE`, `FAULT` 중 하나다. IMU를
명시적으로 끈 세션은 `imuEnabled:false`, null Roll/Pitch, `sampleAgeMs:0`,
`sequence:0`, `sampleRateHz:0`, `consecutiveFailures:0`을 전송한다. 이는 오래된 IMU
측정값이 아니라 현재 적용 중인 비활성 상태이며 `busFault`는 실제 공유 버스 latch 값을
계속 전달한다. latch가 발생하면 `busFaultSource`는 읽기 전용 재검증에 실패한
`PCA_0X40`, `PCA_0X41`, `PCA_BOTH` 또는 기타 PCA transaction의 `OTHER`를 제공한다.
DHT11의 실제 읽기는
약 20 ms 동안 CPU를 점유하므로 MPU와 분리했다. 수락한 관절 frame의 ACK를 UART에
넘긴 뒤 최대 100 ms인 일회성 안전창 또는 통신 timeout HOLD의 250 ms quiet 구간에서만
2초 주기로 갱신하며, 그 외에는 마지막 DHT 값을 `SENSOR`에 사용한다. 새 RX 바이트가
도착하면 이전 ACK 안전창은 즉시 폐기한다.

안전창 부족으로 마지막 DHT 읽기가 5초를 넘기거나 읽기 결과가 유효하지 않으면
`dht11.temperature`, `dht11.humidity`, `dht11.sampleAgeMs`는 모두 `null`로 보낸다. 가스 ADC는 각
`SENSOR` 프레임 생성 때 계속 읽는다. 동작 중에도 오래된 온습도를 새 값처럼
반복하지 않으며, 이 경우 대시보드는 온습도 결측·탐지 환경점수 평가 대기로 처리한다.
새 유효 DHT 읽기가 성공하면 수치 전송을 재개한다. `dht11.sampleAgeMs`는 프레임 생성
시각에서 마지막 유효 DHT 읽기 시작 시각을 뺀 밀리초(0~5000)이며, 첫 읽기 전에는 null이다.
읽기 실패는 마지막 성공 시각을 갱신하지 않는다. MQTT `timestamp`는 Pi의 프레임
수신 시각이며 개별 DHT 측정 시각은 아니다. 이 나이에는 이후 UART 전송 지연은 포함되지 않는다.
정밀한 위치별 환경 분석에는 개별 센서 측정 시각과 실제 센서 응답 특성 확인이 필요하다.

AVR Wire에는 5 ms 하드 timeout과 TWI reset을 적용한다. PCA9685 transaction timeout이나
IMU timeout 뒤 두 PCA9685 중 하나라도 읽기 전용 MODE1 probe에 응답하지 않으면 공유 버스
오류를 latch하고 새 관절 frame을 `NACK:FRAME:<seq>:I2C_TIMEOUT`으로 거부한다. 이 latch는
Mega를 재시작해야 해제된다. 반면 일시적인 IMU timeout 뒤 두 PCA9685가 모두 응답하면
actuator 설정이나 PWM을 바꾸지 않고 IMU만 정상 backoff 뒤 재초기화한다. 일반 MPU
short-read는 자세 데이터만 무효화하고 3회 연속 실패 시 재초기화하며, 모든 I2C 호출은
timeout 안에 반환한다.

MPU 초기화와 읽기는 부팅 즉시 수행하지 않고 첫 handshake가 센서 모드를 선택할 때까지
미룬다. 기존 `HELLO`는 IMU 사용 세션을 선택하고 성공 시 기존과 동일한 `ACK:HELLO`를
반환한다. `HELLO:IMU_OFF`는 해당 부팅 세션에서 MPU 초기화·읽기·`IMU:` 고속 송신을
모두 생략하고 정확히 `ACK:HELLO:IMU_OFF`를 반환한다. 선택된 모드는 ARM 뒤는 물론
handshake 도중 I2C timeout이 발생한 뒤에도 바꿀 수 없으며, 다른 모드 요청은
`NACK:HELLO:IMU_MODE_LOCKED`로 거부한다. 모드를 바꾸려면 출력과 몸체를 안전하게 한 뒤
Mega를 재시작해야 한다.

서보가 아직 ARM되지 않은 IMU 사용 handshake에서 발생한 최초 Wire timeout은
`IMU_WARMING_UP`으로 취급한다. TWI reset 뒤 두 PCA9685의 MODE1이 다시 읽힐 때까지
출력 OFF와 ARM 거부를 유지한다. 두 보드가 응답한 뒤 다시 초기화하고 모든 출력을 OFF로
재확인한 경우에만 IMU 초기화를 재시도한다. Pi는 최대 handshake 제한시간 동안 같은
`HELLO`를 반복한다. 읽기 복구 뒤 PCA 재검증 timeout/실패는 `I2C_TIMEOUT`/`SERVO_HW`로
잠긴다. ARM 이후의 IMU timeout은 두 PCA9685의 MODE1을 읽기 전용으로 확인한다. 둘 다
응답하면 `busFault:false`를 유지한 채 IMU만 재시도하고, 하나라도 응답하지 않으면 전체
bus fault로 latch한다. 따라서 센서 한 번의 지연은 actuator를 막지 않지만 실제 공유 버스나
PCA 접근 실패는 계속 fail-closed로 처리한다.

`IMU_OFF`는 PCA9685나 공유 버스 오류를 무시하는 옵션이 아니다. 이 모드에서도 두
PCA9685의 초기화·순차 ARM·모든 frame 쓰기를 동일하게 검사하며, PCA transaction에서
발생한 Wire timeout은 계속 `I2C_TIMEOUT`으로 latch되어 새 동작을 차단한다. Pi 자세
보정도 함께 꺼야 하며, 이는 IMU 없이 기존 open-loop 보행만 명시적으로 선택하는
degraded 운용 모드다.

`main/ImuDevice.h`는 주소 `0x68`의 WHO_AM_I를 직접 읽어 `0x68`(MPU6050)과
`0x70`(MPU6500 식별값)을 구분한다. 보드 인쇄명이나 주소 응답만으로 칩을 확정하지
않는다. 두 종류 모두 ±2 g/±250 dps와 100 Hz로 설정하고 쓰기 결과를 다시 읽어
검증한다. `0x70`에서는 별도 ACCEL_CONFIG2 필터도 설정한다. 알 수 없는 식별값,
짧은 읽기, 쓰기 실패, readback 불일치는 초기화 실패이며 자세 추정에 사용하지 않는다.
자이로 bias는 서보 출력이 아직 OFF인 handshake 단계에서 100 Hz, 200개 연속 정지
sample로 계산한다. 미보정 bias 자체가 기존 5 deg/s 조건을 넘어서 영구적으로
`CALIBRATING`에 머무르지 않도록 정지 상한은 축별 10 deg/s로 두며, 가속도 크기도
0.8~1.2 g 범위여야 한다. 보정이 끝나기 전에는 `IMU_WARMING_UP`으로 ARM을 거부한다.
근거: [MPU6500 register map](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6500-Register-Map2.pdf),
[MPU6050 register map](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf).

업로드 시 `main.ino`와 `ImuDevice.h`를 같은 스케치 폴더에 둔다. 먼저 Pi 앱과 서보
구동 전원을 끄고 로직 전원만 공급해 시리얼 115200에서
`IMU:DEFERRED:HELLO_SELECTS_MODE`를 확인한다. IMU 사용 handshake 뒤 유효한 `IMU:`
JSON과 calibration 상태를 확인한다. 설정 검증은 실제 측정 정확도나 바닥 자립을
보장하지 않는다. 정지 상태의 중력 크기, 자이로 바이어스 수렴, 기울임 부호와
센서 분리 시 FAULT를 받침대에서 별도로 확인하고 Pi 자세 보정은 그 전까지 끈다.
기존 Pi/Arduino 안전 잠금 해제 절차는 변경하지 않는다.

전원 직후 `main.ino`는 모든 PCA9685 출력을 끈 상태로 유지한다. 부팅 시
EEPROM 버전·checksum·18개 trim 범위를 검증한다. 저장된 보정이 없거나
손상되었으면 기본 trim으로 운용하지 않고 `NACK:HELLO:CALIBRATION_REQUIRED`로 거부한다.
`HELLO:IMU_OFF`도 동일하며 직접 ARM 함수에 진입해도 출력을 활성화하지 않는다.
이 경우 받침대에서 독립 `ARES.ino`의 `C` 보정 및 `V` 저장 절차를 먼저 수행하고
운용 스케치를 다시 시작한다. 기존 버전 4 EEPROM 형식은 유지한다. 저장된 trim이 있다는
것만으로 서보별 PWM 범위·실물 자세·접지가 검증되었다는 뜻은 아니다.
`HELLO`는 명시적 ARM 경계이며, 받침대 위에서 두 보드와 calibration이 유효할 때만 좌우 다리를 번갈아
한 관절씩 중립 기립 PWM으로 활성화한 뒤 `ACK:HELLO`를 반환한다. 18개 채널을 동시에
켜지 않지만 위치 피드백이 없는 hobby servo의 무전원 각도를 알 수는 없으므로 최초 ARM은
반드시 받침대 위에서 수행한다. ARM 실패는 `NACK:HELLO:ARM_FAILED`, ARM 전 frame은
`NACK:FRAME:<seq>:NOT_ARMED`로 거부한다.

최종 스케치는 마지막으로 18축 모두 적용에 성공한 논리 명령과 그 적용 시각만 cache한다.
다음 frame의 관절별 허용 변화량은 Mega의 wrap-safe `millis()`로 계산한다.

```text
allowedDelta = min(19.2°, 240°/s × elapsedMs / 1000)
```

어느 한 관절이라도 허용 변화량을 초과하면 PWM을 쓰기 전에 18축을 전부 미적용하고
`NACK:FRAME:<seq>:SLEW_LIMIT`을 반환한다. 정확한 경계의 JSON/float 연산 오차에만
`0.00001°`를 허용한다. 이는 Pi가 직렬화하는 `0.1°` 단위보다 충분히 작아 frame마다
추가 motion credit으로 사용할 수 없다. 예를 들어 성공 적용 5 ms 뒤에는 최대 `1.2°`,
80 ms 뒤에는 최대 `19.2°`다. 별도의 `19.2°` 상한 때문에 장시간 idle도 한 frame의 큰
점프를 허용하지 않는다.

이 검사는 MCU 자체의 시간 기반 목표 변화율 gate이며 위치 feedback을 사용하는 실제 속도
제어나 관절 보간은 아니다. PCA9685 쓰기가 일부라도 실패하면 cache, 적용 시각과 motion
watchdog은 갱신하지 않는다.

직렬 frame이 1초 동안 오지 않으면 마지막 검증 PWM을 유지한다. 마지막 성공 frame이
18축 논리 중립 기립이면 정상 STOP idle로 보고 `STATUS:SERIAL_TIMEOUT:IDLE_HOLD`를
반환하며, 다음 제한 이내 frame 또는 `HELLO`로 재개할 수 있다. 비중립 보행 자세이면
`STATUS:SERIAL_TIMEOUT:MOTION_HOLD_LATCHED`를 반환하고, 이후 frame과 `HELLO`를 각각
`SERIAL_TIMEOUT_LATCHED`로 거부한다. 이 latch는 발 접촉이나 지지 상태를 알 수 없는
firmware가 임의로 기립 자세를 만들지 못하게 한다. 로봇 몸체를 받친 뒤 Mega와 Pi의
운영 프로세스를 명시적으로 재시작하기 전에는 보행을 재개하지 않는다.

비중립 motion latch는 SRAM에만 두지 않는다. 기존 calibration record는 EEPROM
`[0, 82)`를 사용하고, motion latch는 Mega의 4096바이트 EEPROM 끝 12바이트
`[4084, 4096)`에 별도 magic/version/state/checksum으로 저장한다. 두 구조체 크기는
compile-time assertion으로 고정한다. factory-erased `0xFF` 또는 현장 해제 명령이 쓴
전체 `0x00`만 clear로 취급하며, 기록 중 전원 손실로 생긴 부분 record나 checksum 손상은
fail-closed latch다. timeout 전이당 한 번만 `EEPROM.put`하므로 보행 frame이나 loop마다
EEPROM을 쓰지 않는다.

현장 해제는 몸체를 받치고 Pi 운영 프로세스를 중지한 상태에서 Mega 시리얼에
`CLEAR_MOTION_TIMEOUT_LATCH`를 직접 입력한다. 출력이 OFF이고 handshake 전일 때만 EEPROM
clear를 허용하며 `ACK:CLEAR_MOTION_TIMEOUT_LATCH:RESET_REQUIRED` 뒤에도 SRAM latch는
유지된다. 그 ACK를 확인한 뒤 Mega를 재부팅해야 clear가 적용된다. 일반 Pi/systemd 재시작,
USB DTR reset, `HELLO`, `PING`은 persistent latch를 지우지 않는다.

두 timeout 경로 모두 자동 기립 또는 torque-off를 수행하지 않는다. HOLD는 torque-off가
아니며 장시간 유지 시 stall 전류와 발열을 실측해야 한다. 실제 비상 상황에서는 검증된
전원 차단 수단을 사용한다. PCA9685 `OE` 배선과 외부 지지 신호가 확정되기 전에는 시간
기반 자동 torque-off를 사용하지 않는다. `PING`은 진단 응답만 반환하며 motion watchdog,
cache 또는 timeout latch를 변경하지 않는다.

## 안전 시험 및 캘리브레이션

먼저 `ARES/ARES.ino`를 Mega에 업로드하고 시리얼 모니터를 `115200 baud`로 연다.
전원 직후에는 모든 서보 출력이 꺼져 있으므로 로봇 몸체를 받침대에 올린 뒤 시험한다.
시작할 때 PCA9685 `0x40`, `0x41`을 모두 확인하며, 하나라도 감지되지 않으면 동작
명령을 잠근다. 동작 중 I2C 전송 실패가 발생해도 가능한 출력을 모두 해제하고 동작을
잠근다. 캘리브레이션 스케치에도 Mega Wire의 5 ms 하드 timeout과 TWI reset을
적용한다. SDA/SCL이 멈춰도 `O`의 best-effort 출력 OFF 시도는 각 I2C 호출의 timeout
안에 반환하며 시리얼 입력이 영구 정지하지 않는다. Wire timeout은 부팅 동안 latch되어
후속 `S/K/W/G/C/T` 재ARM을 금지하므로, 배선과 전원을 점검한 뒤 Mega를 재시작한다.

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
| `S` | Tripod A(LF·RM·LR) → B(RF·LM·RR) 그룹별로 세 다리를 함께 기계적 중립 90도(PWM center)로 이동. 보행은 잠금 상태 유지 |
| `K` | 보정된 기립 자세를 적용하고 단계별 보행 시험을 활성화 |
| `1` / `2` / `3` | Tripod(기본값) / Ripple / Wave 선택. PWM은 유지하고 보행 프레임을 초기화하며 `N`은 `K` 성공 전까지 잠금 |
| `N` | 선택한 카메라 방향 전진 보행 프레임을 한 프레임씩 실행 |
| `L` | 받침대 위에서 LR 다리만 30 mm 들어 올렸다가 기립 자세로 복귀 |
| `W` | 기립 → 카메라가 달린 쪽으로 선택한 저속 보행의 진입 구간 + 정상 1주기 → 기립 자동 시험 |
| `G` | 선택한 카메라 방향 전진 보행을 저속으로 연속 실행 |
| `X` | 현재 보간을 중단하고 마지막 자세 유지 |
| `O` | 모든 서보 토크 즉시 해제 |
| `H` | 도움말 출력 |

전체 서보 혼의 기계적 중립을 확인할 때는 로봇 몸체를 반드시 받친 뒤 `S`를 사용한다.
`S`는 EEPROM trim을 역산하여 최종 서보축이 모두 정확히 90도가 되게 하지만 보행 잠금은
유지한다. `K`는 같은 논리 기립 명령에 저장된 trim을 적용하고 단계별 보행 시험을
활성화한다. 따라서 trim이 0이면 `S`와 `K`의 물리축 위치는 모두 center로 동일하다.
보행 명령 전에 반드시 `K`가 성공해야 한다.

`S`는 선택한 보행패턴과 관계없이 Tripod A → B 순서로 동작한다. 출력 OFF에서는
그룹의 9개 채널을 개별 지연 없이 연속 갱신하고 1.35초 대기한 뒤 다음 그룹을 켠다.
두 PCA9685에 순차 전송하므로 정확한 동시 출력은 아니다. 이미 전체 출력이 켜져 있으면
A를 30단계×80 ms로 보간하고 B를 같은 방식으로 이동하며, 반대 그룹은 기존 자세를 유지한다.
초기 활성화 도중 `X/O` 또는 출력 오류가 발생하면 부분 활성화 상태를 남기지 않고 전체
출력을 해제한다. 전체 출력이 켜진 상태의 보간에서는 `X`는 자세 유지, `O`는 출력 해제다.
출력 OFF 상태의 실제 관절각은 알 수 없어 최초 이동 속도를 보장하지 않는다. 세 다리
동시 활성화의 전류 증가와 무게중심·접지 상태는 실물 검증이 필요하며, `S`만으로 바닥에서
자립할 수 있다고 보장하지 않는다. 첫 시험은 몸체를 받친 상태에서 진행한다.

방향표는 Antdroid 원본처럼 좌우 부호 변환이 끝난 논리 명령에 동일하게 적용한다. 실제
Coxa의 배선·장착 방향은 위치 피드백 없이 코드만으로 확정할 수 없으므로, 바닥 보행 전에
받침대 위 `N` 단계 시험에서 좌우 발이 의도한 전후 방향으로 움직이는지 반드시 확인한다.

Tibia 혼을 다시 조립할 때는 먼저 혼을 서보축에서 분리하고 로봇 몸체를 받친다.
`T`를 누르면 LF Tibia 하나만 `pwmCenter=307`(50 Hz에서 약 1500 us)로 이동한다.
`[`/`]`로 정렬할 Tibia를 고른 뒤 Femur와 Tibia가 약 90도를 이루는 가장 가까운
스플라인에 혼을 맞춘다. 나사를 조이기 전에는 `O`로 토크를 끄고, 재조립 후 `T`로
중립을 다시 확인한다. 이 모드는 EEPROM trim을 적용하거나 변경하지 않는다.

`ARES/simulation_gait.h`의 0.1도 명령 테이블은
`RaspberryPi/gait.py`의 `TripodGaitPlanner.next_frame(1.0/-1.0)`과 `IK.py`가 생성한
값이다. 카메라 장착면은 기존 플래너 좌표의 뒤쪽이므로 실제 ARES의 전진은 `-1.0`이다.
기본 Tripod 선택 시 `W`, `N`, `G`, Raspberry Pi의 `WALK` 및 Webots `forward`가 모두 같은
`SIM_GAIT_CAMERA_FORWARD_COMMANDS` 표를 사용하고 반대쪽 `1.0`은 후진이다. 따라서 Webots와 실제
로봇은 Antdroid 원본과 같은 110 mm 중립 높이,
120 mm 발 거리와 40 mm 전체 보폭(원본 step=20)을 사용한다. 발 들기 높이는 실물의
Femur 부하와 본체 흔들림을 줄이기 위해 25 mm로 낮췄다.
Swing 발은 수평 최소-jer크 이동과 수직 C2 연속 아치를 동시에 따라가므로 꼭대기에서
멈췄다가 다시 출발하지 않는다. 한 반주기를 18프레임으로 나눠 프레임 간 관절 변화도
줄였다. 첫 18프레임은 중립 자세에서 보행 궤적으로 진입하고 이후 36프레임은 각도 단절
없이 반복된다. 실제 장비에서 부드러운 동작을 확인한 프레임 간격 80 ms를 사용하며
정상 보행 한 주기는 약 2.88초다.

### Ripple / Wave 저속 시험

`2`는 Ripple(LF+RR → LM+RF → LR+RM), `3`은 Wave(LF → RR → LM → RF → LR → RM)를
선택한다. 각각 한 번에 2개/1개 다리를 들어 4개/5개 다리를 지면에 남긴다. 실제 무게중심,
발 접촉과 지형에서의 안정성은 실물 시험으로 확인해야 한다.

받침대 위에서 `2 → K → N` 또는 `3 → K → N`으로 프레임별 방향·간섭을 확인한다.
이후 `W`로 진입 구간과 정상 한 주기를 시험하고 `G`로 연속 실행한다. `1`로 Tripod에
돌아갈 수 있다. 실행 중에는 `X`, `O`, `1/2/3`을 처리하며 다른 입력은 버린다.
실행 중 패턴 선택은 현재 PWM을 유지한 채 시험을 중단하고 보행 준비를 해제한다.
선택 자체는 서보를 움직이지 않으며,
`K` 또는 `W/G` 내부의 저속 기립 성공 후 새 패턴을 시작한다. `X`는 자세 유지이고
시리얼 단절을 자동 감지하는 heartbeat는 이 수동 시험 스케치에 없으므로 유인 시험에만 사용한다.

`ARES/additional_gaits.h`는 기존 Pi 플래너/IK의 SAFE 설정, 자세 보정 OFF,
카메라 전진(-X)으로 생성한다. 위상마다 18프레임, 프레임마다 80 ms이며 Ripple 정상
주기는 4.32초, Wave는 8.64초다. 최초 두 주기로 중립에서 진입한 뒤 세 번째 주기를
반복한다. 지지발이 서로 다른 양만큼 바닥을 끌지 않게 초기 진입도 공통 변위를 사용한다.
Ripple은 162프레임, Wave는 324프레임이며 16비트 인덱스를 사용한다.
생성된 두 테이블도 저장 trim 검사와 프레임별 관절/PWM 범위 검사를 거친다.

```bash
PYTHONDONTWRITEBYTECODE=1 python3 Arduino/tools/generate_gait_tables.py
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s Arduino -p 'test_*.py' -v
```

테스트는 테이블 재현성, 지지 다리 수, 반복 연결부, 관절 변화량을 검사하고 `g++`이 있으면
가짜 시리얼/PCA9685로 실제 `ARES.ino`의 선택·실행·정지·범위 거부를 실행한다.
이는 Mega 컴파일 및 실물 acceptance를 대체하지 않는다. Pi/MQTT의 명령 계약은 변경하지 않는다.

EEPROM에 버전 4로 저장한 trim은 최종 `main/main.ino`도 시작할 때 자동으로 읽는다. 유효한
저장값이 없으면 코드에 작성된 기본 `trimDeg`를 사용한다.
최종 스케치도 두 PCA9685의 초기화와 매 PWM 전송 결과를 검사하며, 실패한 프레임은
`NACK:FRAME:<seq>:SERVO_HW`로 거부한다. 시작 시 보드가 준비되지 않았으면 Pi의
핸드셰이크도 `NACK:HELLO:SERVO_HW`로 거부한다.

## 컴파일과 실제 장비 acceptance

```bash
bash Arduino/build-main.sh
arduino-cli compile --fqbn arduino:avr:mega Arduino/ARES
```

1. SBEC 전류 한계, 공통 GND, PCA9685 `0x40/0x41`, 비상 전원 차단 수단을 확인한다.
2. 받침대 위에서 `ARES.ino`의 `T`, `S`, `C`, `K`, `L`, `W` 순서로 중심·trim·간섭을 확인한다.
3. `main.ino` 부팅 출력 OFF와 `HELLO` ARM의 순차 활성화를 확인한다.
4. 중립 STOP에서 Pi frame을 중단해 1초 이내 `IDLE_HOLD`와 제한 이내 frame 재개를
   확인한다. 받침대 위 보행 중에는 frame을 중단해 `MOTION_HOLD_LATCHED`, PWM 불변,
   후속 frame/`HELLO` 거부를 확인한다. USB DTR reset 뒤에도 출력 OFF와 `HELLO` 거부가
   유지되어야 한다. 몸체를 받치고 Pi를 중지한 뒤 현장 clear 명령과 Mega 재부팅을
   수행해야만 다시 ARM할 수 있다.
5. frame ACK와 command-result `APPLIED/FAILED`가 관제 화면까지 도달하는지 확인한다.
6. `HELLO:IMU_OFF` 시험에서는 MPU `WHO_AM_I`/motion read와 `IMU:` 행이 없고,
   `SENSOR.posture`가 `imuEnabled:false`, `state:DISABLED`, 0인 age/rate/failure 진단을
   내는지 확인한다. 이 상태에서도 PCA의 SDA-low를 주입하면 `I2C_TIMEOUT`으로 잠기고
   새 frame이 거부되어야 한다. 같은 부팅에서 `HELLO`로 전환할 수 없어야 한다.
7. 무부하 10분 시험에 brownout, I2C 오류, stall/과열, 기계 간섭이 없어야 바닥 저속
   시험으로 진행한다.

## 2026-09-30 보행 ACK 타임아웃 수정

운영 펌웨어는 부분 명령 수신 중 IMU/I2C·센서 JSON·DHT 작업을 미루고,
각 센서 작업 사이에도 RX와 ACK/NACK를 처리한다. 부분 명령의 바이트가 30 ms 동안
이어지지 않으면 해당 행을 다음 줄바꿈까지 폐기해 센서 작업이 영구 정지하지 않게 한다.
수신과 무관하게 기존 1초 motion watchdog은 매 루프와 명령 적용 전에 계속 검사한다.

센서 작업 도중 시작되는 명령을 위해 AVR UART RX ring을 256바이트(실사용 255바이트)로
빌드한다. 이는 최대 JSON 행 길이 255와 별개다. `main.ino` 안에서만 매크로를 정의하면
코어와 객체 크기가 달라지므로 금지한다. `bash Arduino/build-main.sh`는
`--clean`으로 이전 코어 캐시를 버리고
`compiler.cpp.extra_flags=-DSERIAL_RX_BUFFER_SIZE=256`를 코어와 스케치 전체에 적용하며
결과는 `Arduino/build/main/`에 둔다. 스케치의 static_assert는 누락된 플래그를 거부한다.
`ARES.ino` 독립 시험 스케치의 빌드 설정은 바꾸지 않는다.

```bash
bash Arduino/build-main.sh
python3 -m unittest discover -s Arduino -p 'test_*.py'
```

`test_serial_scheduling.py`는 115200 baud의 유한 UART FIFO와 지연 센서 작업으로
수정 전 바이트 손실을 재현하고, 수정 후 긴 프레임 수신·응답, 잘린 행 복구,
millis rollover, 센서 작업 중 시작된 프레임을 검사한다. 가짜 센서 지연은 회귀
시험 조건이며 실물에서 측정한 지연이 아니다. 실제 USB·전원·펌웨어 지연 원인을
확정한 것은 아니므로 실물 ACK 시험이 필요하다.

적용은 Python 파일 복사만으로 되지 않고 Arduino에 새 펌웨어를 업로드해야 한다.
Pi app과 시리얼 모니터를 종료하고 몸체를 받쳐 서보 전원을 끈 상태에서 업로드한다.
처음에는 로직 전원을 유지해 HELLO·센서 응답을 확인하고, 이후 받침대에서 SAFE
저속 시험으로 ACK_TIMEOUT/CHECKSUM 재발 여부를 확인한다. HELLO는 기립 출력을
활성화한다. EEPROM timeout 잠금과 서보 보정값은 이번 수정의 해제 대상이 아니다.

사전 컴파일한 `main.ino.hex` 적용 예시(Mega 2560 전용, Pi에서 실행):

```bash
arduino-cli upload --fqbn arduino:avr:mega \
  --port /dev/serial/by-id/usb-Arduino__www.arduino.cc__Arduino_14102-if00 \
  --input-file "$HOME/ares-main-ack.hex" --verify
```

위 명령은 코드 컴파일을 하지 않으므로 검증된 최신 HEX를 먼저 복사해야 한다.
서보 전원을 끄고 app/monitor를 종료한 상태에서만 업로드한다.
