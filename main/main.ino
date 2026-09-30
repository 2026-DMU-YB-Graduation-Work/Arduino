// Raspberry Pi에서 18관절 프레임을 받아 PCA9685 두 개를 제어한다.
// PCA9685 0x40: 왼쪽 LF/LM/LR, PCA9685 0x41: 오른쪽 RF/RM/RR

#include "DHT.h"
#include "I2Cdev.h"
#include "MPU6050.h"
#include "ImuDevice.h"
#include "Wire.h"
#include <Adafruit_PWMServoDriver.h>
#include <ArduinoJson.h>
#include <EEPROM.h>
#include <math.h>
#include <stddef.h>

Adafruit_PWMServoDriver pcaLeft(0x40);
Adafruit_PWMServoDriver pcaRight(0x41);

#define SERVO_FREQ 50
#define SERIAL_TIMEOUT_MS 1000UL
#define HANDSHAKE_TIMEOUT_MS 5000UL
#define MAX_FRAME_DELTA_DEG 19.2f
#define MAX_JOINT_SPEED_DEG_PER_SEC 240.0f
// Only absorbs float parsing/arithmetic noise at an exact boundary. This is
// far below gait.py's 0.1 degree serialization step and is not motion credit.
#define SLEW_FLOAT_EPSILON_DEG 0.00001f
#define STAND_MATCH_TOLERANCE_DEG 0.11f
#define SENSOR_INTERVAL_MS 2000UL
#define ULTRASONIC_TIMEOUT_US 30000UL
#define ARM_CHANNEL_DELAY_MS 50UL
#define IMU_SAMPLE_INTERVAL_US 10000UL
#define IMU_TX_INTERVAL_US 40000UL
#define IMU_STALE_US 150000UL
#define IMU_RETRY_INTERVAL_US 1000000UL
#define I2C_WIRE_TIMEOUT_US 5000UL
#define I2CDEV_READ_TIMEOUT_MS 5
#define GYRO_CALIBRATION_SAMPLES 200
#define GYRO_CALIBRATION_STATIONARY_DPS 10.0f
#define DHT_QUIET_WINDOW_MS 250UL
#define DHT_ACK_WINDOW_MAX_MS 100UL
#define DHT_CACHE_MAX_AGE_MS 5000UL
#define SERIAL_RX_GAP_TIMEOUT_MS 30UL
#define MAX_FRAME_LEN 255
// Must be set for the sketch AND HardwareSerial.cpp via the build command.
// A sketch-only #define changes object layout without changing the core ISR.
static_assert(SERIAL_RX_BUFFER_SIZE == 256,
              "Build with compiler.cpp.extra_flags=-DSERIAL_RX_BUFFER_SIZE=256; see Arduino/build-main.sh");
#define SENSOR_TX_SIZE 640
#define IMU_TX_SIZE 224
#define CONTROL_TX_SIZE 96
#define CONTROL_TX_DEPTH 4

#define CALIBRATION_MAGIC 0x41524553UL
#define CALIBRATION_VERSION 4
#define MOTION_LATCH_MAGIC 0x4D4C5448UL
#define MOTION_LATCH_VERSION 1
#define MOTION_LATCH_ACTIVE 1

#define DHTPIN 8
#define DHTTYPE DHT11
#define TRIG 2
#define ECHO 3
#define GAS A0

DHT dht(DHTPIN, DHTTYPE);

// Antdroid antfirm의 좌/우 관절 범위와 기본 기립 명령.
const float JOINT_MIN[2][3] = {
    {-45.0f, -100.0f, -85.0f},
    {-45.0f,  -10.0f, -85.0f}
};
const float JOINT_MAX[2][3] = {
    {45.0f,  10.0f, 85.0f},
    {45.0f, 100.0f, 85.0f}
};
// 사진의 조립 자세에서 모든 축이 90도다. gait.py가 좌우 관절 부호를
// 이미 변환하므로 Arduino에서는 양쪽에 같은 축 방향을 적용한다.
const float SERVO_DIRECTION[2][3] = {
    {1.0f, 1.0f, 1.0f},
    {1.0f, 1.0f, 1.0f}
};
// Antdroid FootHeight=-110 mm, FootDistance=120 mm의 기본 자세.
// 이 논리 명령이 각 서보의 물리적 90도 중심에 대응한다.
const float STAND_COMMAND[2][3] = {
    {0.0f, -39.5f,  35.1f},
    {0.0f,  39.5f, -35.1f}
};

struct ServoCalibration {
    uint16_t pwmMin;
    uint16_t pwmCenter;
    uint16_t pwmMax;
    float calibrationDeg;
    float trimDeg;
};

// 반드시 실제 조립 상태에서 18개 값을 각각 측정해 바꾼다.
// 순서: [보드(0=왼쪽,1=오른쪽)][다리][coxa/femur/tibia]
// calibrationDeg=90은 혼 체결 중심이며, trimDeg만 개별 조립 오차를 보정한다.
// 164/307/451은 50 Hz에서 약 800/1500/2200 us이다.
ServoCalibration servoCalibration[2][3][3] = {
    {
        {{164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}},
        {{164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}},
        {{164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}}
    },
    {
        {{164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}},
        {{164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}},
        {{164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}, {164, 307, 451, 90.0f, 0.0f}}
    }
};

// Arduino/ARES/ARES.ino가 저장한 18개 trim을 같은 형식으로 읽는다.
struct __attribute__((packed)) StoredCalibration {
    uint32_t magic;
    uint16_t version;
    float trims[2][3][3];
    uint32_t checksum;
};

struct __attribute__((packed)) PersistentMotionLatch {
    uint32_t magic;
    uint16_t version;
    uint8_t state;
    uint8_t reserved;
    uint32_t checksum;
};

static_assert(sizeof(StoredCalibration) == 82,
              "calibration EEPROM contract changed");
static_assert(sizeof(PersistentMotionLatch) == 12,
              "motion latch EEPROM contract changed");

bool motionLatchStorageReady = false;
bool persistentMotionTimeoutLatched = false;
bool motionLatchClearPendingReset = false;
bool calibrationLoaded = false;

uint32_t calibrationChecksum(const StoredCalibration &data) {
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&data);
    uint32_t value = 2166136261UL;
    for (size_t i = 0; i < offsetof(StoredCalibration, checksum); ++i) {
        value ^= bytes[i];
        value *= 16777619UL;
    }
    return value;
}

uint16_t motionLatchAddress() {
    return (uint16_t)(EEPROM.length() - sizeof(PersistentMotionLatch));
}

bool motionLatchRegionSeparated() {
    return EEPROM.length()
        >= (int)(sizeof(StoredCalibration) + sizeof(PersistentMotionLatch));
}

uint32_t motionLatchChecksum(const PersistentMotionLatch &data) {
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&data);
    uint32_t value = 2166136261UL;
    for (size_t i = 0; i < offsetof(PersistentMotionLatch, checksum); ++i) {
        value ^= bytes[i];
        value *= 16777619UL;
    }
    return value;
}

bool motionLatchRecordIsClear(const PersistentMotionLatch &data) {
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&data);
    bool allZero = true;
    bool allErased = true;
    for (size_t i = 0; i < sizeof(PersistentMotionLatch); ++i) {
        allZero = allZero && bytes[i] == 0x00;
        allErased = allErased && bytes[i] == 0xFF;
    }
    return allZero || allErased;
}

bool motionLatchRecordIsValid(const PersistentMotionLatch &data) {
    return data.magic == MOTION_LATCH_MAGIC
        && data.version == MOTION_LATCH_VERSION
        && data.state == MOTION_LATCH_ACTIVE
        && data.checksum == motionLatchChecksum(data);
}

bool loadPersistentMotionLatch() {
    PersistentMotionLatch stored;
    EEPROM.get(motionLatchAddress(), stored);
    if (motionLatchRecordIsClear(stored)) return false;
    // A torn write or checksum corruption is not proof that recovery was
    // authorized. Any non-clear record therefore fails closed.
    return motionLatchRecordIsValid(stored) || !motionLatchRecordIsClear(stored);
}

bool persistMotionTimeoutLatch() {
    if (persistentMotionTimeoutLatched) return true;
    if (!motionLatchStorageReady) return false;

    PersistentMotionLatch stored = {};
    stored.magic = MOTION_LATCH_MAGIC;
    stored.version = MOTION_LATCH_VERSION;
    stored.state = MOTION_LATCH_ACTIVE;
    stored.checksum = motionLatchChecksum(stored);
    EEPROM.put(motionLatchAddress(), stored);

    PersistentMotionLatch verified;
    EEPROM.get(motionLatchAddress(), verified);
    persistentMotionTimeoutLatched = motionLatchRecordIsValid(verified);
    return persistentMotionTimeoutLatched;
}

bool clearPersistentMotionLatchForSupportedRecovery() {
    if (!motionLatchStorageReady) return false;
    PersistentMotionLatch cleared = {};
    EEPROM.put(motionLatchAddress(), cleared);

    PersistentMotionLatch verified;
    EEPROM.get(motionLatchAddress(), verified);
    return motionLatchRecordIsClear(verified);
}

bool loadStoredCalibration() {
    StoredCalibration stored;
    EEPROM.get(0, stored);
    if (stored.magic != CALIBRATION_MAGIC
        || stored.version != CALIBRATION_VERSION
        || stored.checksum != calibrationChecksum(stored)) {
        return false;
    }

    for (uint8_t board = 0; board < 2; ++board) {
        for (uint8_t leg = 0; leg < 3; ++leg) {
            for (uint8_t joint = 0; joint < 3; ++joint) {
                const float trim = stored.trims[board][leg][joint];
                if (!isfinite(trim) || fabs(trim) > 30.0f) return false;
            }
        }
    }

    for (uint8_t board = 0; board < 2; ++board)
        for (uint8_t leg = 0; leg < 3; ++leg)
            for (uint8_t joint = 0; joint < 3; ++joint)
                servoCalibration[board][leg][joint].trimDeg = stored.trims[board][leg][joint];
    return true;
}

char inputBuffer[MAX_FRAME_LEN + 1];
uint16_t inputLength = 0;
uint32_t lastSerialByteAt = 0;
bool discardInputUntilNewline = false;
char controlTx[CONTROL_TX_DEPTH][CONTROL_TX_SIZE];
uint16_t controlTxLength[CONTROL_TX_DEPTH] = {0};
uint8_t controlTxHead = 0;
uint8_t controlTxTail = 0;
uint8_t controlTxCount = 0;
uint16_t controlTxOffset = 0;
char frameTx[CONTROL_TX_SIZE];
uint16_t frameTxLength = 0;
uint16_t frameTxOffset = 0;
char sensorTx[SENSOR_TX_SIZE];
uint16_t sensorTxLength = 0;
uint16_t sensorTxOffset = 0;
char imuTx[IMU_TX_SIZE];
uint16_t imuTxLength = 0;
uint16_t imuTxOffset = 0;

unsigned long lastCommandAt = 0;
unsigned long lastSensorAt = 0;
unsigned long lastDhtAt = 0;
uint32_t lastDhtSuccessAt = 0;
bool failSafeActive = false;
bool handshakeComplete = false;
bool mpuConnected = false;
uint8_t imuIdentity = 0;
bool i2cBusTimedOut = false;
bool preArmImuTimeout = false;
bool runtimeImuTimeoutPending = false;
enum I2cFaultSource : uint8_t {
    I2C_FAULT_NONE, I2C_FAULT_PCA_0X40, I2C_FAULT_PCA_0X41,
    I2C_FAULT_PCA_BOTH, I2C_FAULT_OTHER
};
I2cFaultSource i2cFaultSource = I2C_FAULT_NONE;
enum ImuMode : uint8_t { IMU_MODE_UNSELECTED, IMU_MODE_ENABLED, IMU_MODE_DISABLED };
ImuMode imuMode = IMU_MODE_UNSELECTED;
bool dhtAfterAcceptedFrame = false;
uint32_t dhtAfterAcceptedFrameAt = 0;
bool pcaReady[2] = {false, false};
bool servoHardwareReady = false;
bool servoOutputsArmed = false;
float lastAppliedCommand[2][3][3] = {};
bool lastAppliedCommandValid = false;
bool lastAppliedWasNeutralStand = false;
uint32_t lastAppliedAtMs = 0;
// Keep the exact last accepted wire record. If its ACK is lost, the Pi may
// resend it once with the same sequence. An exact replay only repeats the ACK:
// it must not write PWM again or renew the motion watchdog lease.
bool lastAcceptedFrameValid = false;
unsigned long lastAcceptedFrameSequence = 0;
char lastAcceptedFrame[MAX_FRAME_LEN + 1] = {};
bool replayedAcceptedFrame = false;

uint32_t frameChecksum(const char *begin, const char *end) {
    uint32_t value = 2166136261UL;
    while (begin < end) {
        value ^= (uint8_t)*begin++;
        value *= 16777619UL;
    }
    return value;
}

const char *i2cFaultSourceName() {
    switch (i2cFaultSource) {
        case I2C_FAULT_PCA_0X40: return "PCA_0X40";
        case I2C_FAULT_PCA_0X41: return "PCA_0X41";
        case I2C_FAULT_PCA_BOTH: return "PCA_BOTH";
        case I2C_FAULT_OTHER: return "OTHER";
        default: return "NONE";
    }
}

bool probeI2cRegisterReadOnly(uint8_t address, uint8_t reg) {
    Wire.clearWireTimeoutFlag();
    Wire.beginTransmission(address);
    Wire.write(reg);
    const uint8_t txStatus = Wire.endTransmission(false);
    const bool txTimedOut = Wire.getWireTimeoutFlag();
    Wire.clearWireTimeoutFlag();
    if (txTimedOut || txStatus != 0) return false;

    const uint8_t received = Wire.requestFrom(address, (uint8_t)1);
    const bool rxTimedOut = Wire.getWireTimeoutFlag();
    Wire.clearWireTimeoutFlag();
    if (rxTimedOut || received != 1 || Wire.available() < 1) return false;
    (void)Wire.read();
    return true;
}

bool recoverSharedBusAfterRuntimeImuTimeout() {
    if (!runtimeImuTimeoutPending) return true;
    runtimeImuTimeoutPending = false;

    // An MPU timeout alone does not prove actuator I/O is lost. Read MODE1
    // without changing either PCA9685. Only an unreachable actuator controller
    // escalates the transient IMU timeout into the reboot-latched bus fault.
    const bool leftReachable = probeI2cRegisterReadOnly(0x40, 0x00);
    const bool rightReachable = probeI2cRegisterReadOnly(0x41, 0x00);
    if (leftReachable && rightReachable) return true;

    if (!leftReachable) pcaReady[0] = false;
    if (!rightReachable) pcaReady[1] = false;
    i2cFaultSource = !leftReachable && !rightReachable
        ? I2C_FAULT_PCA_BOTH
        : (!leftReachable ? I2C_FAULT_PCA_0X40 : I2C_FAULT_PCA_0X41);
    i2cBusTimedOut = true;
    servoHardwareReady = false;
    servoOutputsArmed = false;
    return false;
}

bool preArmPcaControllersReachableReadOnly() {
    // Outputs are still OFF. A sensor can temporarily hold the shared bus
    // during power-up, so do not convert the first failed probe into a reboot
    // latch. Refuse ARM and let the bounded Pi handshake retry instead.
    const bool leftReachable = probeI2cRegisterReadOnly(0x40, 0x00);
    const bool rightReachable = probeI2cRegisterReadOnly(0x41, 0x00);
    return leftReachable && rightReachable;
}

struct ImuState {
    uint32_t sequence;
    uint32_t lastAttemptAtUs;
    uint32_t lastSuccessAtUs;
    uint32_t sampleMillis;
    uint32_t lastTxAtUs;
    uint32_t lastTxSequence;
    uint16_t consecutiveFailures;
    uint16_t lastTxConsecutiveFailures;
    uint16_t missedSamples;
    uint16_t calibrationCount;
    float biasSumX;
    float biasSumY;
    float biasSumZ;
    float biasX;
    float biasY;
    float biasZ;
    float accelX;
    float accelY;
    float accelZ;
    float gyroX;
    float gyroY;
    float gyroZ;
    float roll;
    float pitch;
    bool calibrated;
    bool filterInitialized;
    bool txStateInitialized;
    bool lastTxBusFault;
};

ImuState imu = {};
float cachedHumidity = NAN;
float cachedAirTemp = NAN;

enum UltrasonicState : uint8_t { US_IDLE, US_TRIGGER_LOW, US_TRIGGER_HIGH, US_WAIT_ECHO };
UltrasonicState ultrasonicState = US_IDLE;
unsigned long ultrasonicStateAtUs = 0;
unsigned long ultrasonicWaitAtUs = 0;
volatile unsigned long echoRiseAtUs = 0;
volatile unsigned long echoDurationUs = 0;
volatile bool echoReady = false;

void onEchoChanged() {
    unsigned long now = micros();
    if (digitalRead(ECHO) == HIGH) {
        echoRiseAtUs = now;
    } else if (echoRiseAtUs != 0) {
        echoDurationUs = now - echoRiseAtUs;
        echoRiseAtUs = 0;
        echoReady = true;
    }
}

int16_t decodeInt16(const uint8_t *bytes) {
    return (int16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
}

struct ImuRegisterIO {
    bool finish(bool success) {
        const bool timeout = Wire.getWireTimeoutFlag();
        if (timeout) {
            if (!servoOutputsArmed && !handshakeComplete) {
                preArmImuTimeout = true;
            } else {
                runtimeImuTimeoutPending = true;
            }
        }
        Wire.clearWireTimeoutFlag();
        return success && !i2cBusTimedOut && !preArmImuTimeout
            && !runtimeImuTimeoutPending;
    }
    bool read(uint8_t reg, uint8_t &value) {
        if (i2cBusTimedOut || preArmImuTimeout
            || runtimeImuTimeoutPending) return false;
        return finish(I2Cdev::readBytes(MPU6050_DEFAULT_ADDRESS, reg, 1,
            &value, I2CDEV_READ_TIMEOUT_MS) == 1);
    }
    bool write(uint8_t reg, uint8_t value) {
        if (i2cBusTimedOut || preArmImuTimeout
            || runtimeImuTimeoutPending) return false;
        return finish(I2Cdev::writeByte(MPU6050_DEFAULT_ADDRESS, reg, value));
    }
    void settle() { delay(30); }
};

bool initializeConnectedImu() {
    ImuRegisterIO io;
    return initializeImuDevice(io, imuIdentity);
}

bool readMpuMotion14(int16_t &ax, int16_t &ay, int16_t &az,
                     int16_t &gx, int16_t &gy, int16_t &gz) {
    uint8_t bytes[14];
    Wire.clearWireTimeoutFlag();
    const int8_t count = I2Cdev::readBytes(
        MPU6050_DEFAULT_ADDRESS, MPU6050_RA_ACCEL_XOUT_H, 14, bytes,
        I2CDEV_READ_TIMEOUT_MS);
    const bool timedOut = Wire.getWireTimeoutFlag();
    Wire.clearWireTimeoutFlag();
    if (timedOut) {
        if (!servoOutputsArmed && !handshakeComplete) {
            preArmImuTimeout = true;
        } else {
            runtimeImuTimeoutPending = true;
        }
    }
    if (count != 14 || timedOut) return false;

    ax = decodeInt16(bytes + 0);
    ay = decodeInt16(bytes + 2);
    az = decodeInt16(bytes + 4);
    gx = decodeInt16(bytes + 8);
    gy = decodeInt16(bytes + 10);
    gz = decodeInt16(bytes + 12);
    return true;
}

void updateImuEstimate(uint32_t sampleAtUs, int16_t ax, int16_t ay, int16_t az,
                       int16_t gx, int16_t gy, int16_t gz) {
    const uint32_t previousSuccessAtUs = imu.lastSuccessAtUs;
    imu.lastSuccessAtUs = sampleAtUs;
    imu.sampleMillis = millis();
    imu.sequence++;
    imu.consecutiveFailures = 0;
    mpuConnected = true;

    imu.accelX = ax * (9.80665f / 16384.0f);
    imu.accelY = ay * (9.80665f / 16384.0f);
    imu.accelZ = az * (9.80665f / 16384.0f);
    const float accelNormG = sqrtf(
        (float)ax * ax + (float)ay * ay + (float)az * az) / 16384.0f;
    const float rollAccel = atan2f((float)ay, (float)az) * RAD_TO_DEG;
    const float pitchAccel = atan2f(
        -(float)ax, sqrtf((float)ay * ay + (float)az * az)) * RAD_TO_DEG;

    if (!imu.calibrated) {
        const bool stationary = accelNormG >= 0.8f && accelNormG <= 1.2f
            && fabsf(gx / 131.0f) <= GYRO_CALIBRATION_STATIONARY_DPS
            && fabsf(gy / 131.0f) <= GYRO_CALIBRATION_STATIONARY_DPS
            && fabsf(gz / 131.0f) <= GYRO_CALIBRATION_STATIONARY_DPS;
        if (stationary) {
            imu.biasSumX += gx;
            imu.biasSumY += gy;
            imu.biasSumZ += gz;
            imu.calibrationCount++;
            if (imu.calibrationCount >= GYRO_CALIBRATION_SAMPLES) {
                imu.biasX = imu.biasSumX / imu.calibrationCount;
                imu.biasY = imu.biasSumY / imu.calibrationCount;
                imu.biasZ = imu.biasSumZ / imu.calibrationCount;
                imu.calibrated = true;
            }
        } else {
            // Bias is valid only after 200 consecutive stationary samples.
            imu.biasSumX = imu.biasSumY = imu.biasSumZ = 0.0f;
            imu.calibrationCount = 0;
        }
        imu.roll = rollAccel;
        imu.pitch = pitchAccel;
        imu.filterInitialized = true;
    }

    imu.gyroX = (gx - imu.biasX) / 131.0f;
    imu.gyroY = (gy - imu.biasY) / 131.0f;
    imu.gyroZ = (gz - imu.biasZ) / 131.0f;
    if (!imu.calibrated) return;

    float dt = IMU_SAMPLE_INTERVAL_US / 1000000.0f;
    if (previousSuccessAtUs != 0) {
        dt = (uint32_t)(sampleAtUs - previousSuccessAtUs) / 1000000.0f;
    }
    if (!imu.filterInitialized || dt < 0.002f || dt > 0.05f) {
        imu.roll = rollAccel;
        imu.pitch = pitchAccel;
        imu.filterInitialized = true;
        return;
    }

    const float gyroRoll = imu.roll + imu.gyroX * dt;
    const float gyroPitch = imu.pitch + imu.gyroY * dt;
    if (accelNormG >= 0.8f && accelNormG <= 1.2f) {
        const float alpha = 0.5f / (0.5f + dt);
        imu.roll = alpha * gyroRoll + (1.0f - alpha) * rollAccel;
        imu.pitch = alpha * gyroPitch + (1.0f - alpha) * pitchAccel;
    } else {
        imu.roll = gyroRoll;
        imu.pitch = gyroPitch;
    }
}

void serviceImu() {
    // IMU_OFF is selected before ARM and deliberately performs no MPU I/O.
    // A runtime MPU timeout is isolated only if read-only probes prove that
    // both shared-bus actuator controllers remain reachable.
    if (imuMode != IMU_MODE_ENABLED || i2cBusTimedOut
        || preArmImuTimeout) return;
    if (runtimeImuTimeoutPending) {
        mpuConnected = false;
        recoverSharedBusAfterRuntimeImuTimeout();
        return;
    }
    const uint32_t nowUs = micros();
    const uint32_t interval = mpuConnected
        ? IMU_SAMPLE_INTERVAL_US : IMU_RETRY_INTERVAL_US;
    const uint32_t elapsed = (uint32_t)(nowUs - imu.lastAttemptAtUs);
    if (elapsed < interval) return;

    if (mpuConnected && elapsed >= IMU_SAMPLE_INTERVAL_US * 2UL) {
        const uint32_t missed = elapsed / IMU_SAMPLE_INTERVAL_US - 1UL;
        const uint32_t total = (uint32_t)imu.missedSamples + missed;
        imu.missedSamples = total > 65535UL ? 65535U : (uint16_t)total;
    }
    // Do not run catch-up bursts after a long servo/DHT transaction.
    imu.lastAttemptAtUs = nowUs;

    // Never accept motion bytes from an unidentified/unconfigured device.
    if (!mpuConnected) {
        mpuConnected = initializeConnectedImu();
        if (runtimeImuTimeoutPending) {
            if (imu.consecutiveFailures < 65535U) imu.consecutiveFailures++;
            mpuConnected = false;
            recoverSharedBusAfterRuntimeImuTimeout();
            return;
        }
        if (!mpuConnected) return;
        // Initialization may wait for the sensor clock; sample on the next tick.
        return;
    }

    int16_t ax, ay, az, gx, gy, gz;
    if (!readMpuMotion14(ax, ay, az, gx, gy, gz)) {
        if (imu.consecutiveFailures < 65535U) imu.consecutiveFailures++;
        if (runtimeImuTimeoutPending) {
            mpuConnected = false;
            recoverSharedBusAfterRuntimeImuTimeout();
            return;
        }
        if (imu.consecutiveFailures >= 3U) mpuConnected = false;
        return;
    }
    updateImuEstimate(nowUs, ax, ay, az, gx, gy, gz);
}

bool imuFresh(uint32_t nowUs) {
    return imu.lastSuccessAtUs != 0
        && (uint32_t)(nowUs - imu.lastSuccessAtUs) <= IMU_STALE_US;
}

uint32_t imuSampleAgeMs(uint32_t nowUs) {
    if (imu.lastSuccessAtUs == 0) return 300000UL;
    const uint32_t ageMs = (uint32_t)(nowUs - imu.lastSuccessAtUs) / 1000UL;
    return ageMs > 300000UL ? 300000UL : ageMs;
}

const char *imuPostureState(uint32_t nowUs) {
    if (imuMode == IMU_MODE_DISABLED) return "DISABLED";
    if (imu.lastSuccessAtUs == 0 || i2cBusTimedOut
        || imu.consecutiveFailures >= 3U) return "FAULT";
    if (!imuFresh(nowUs) || imu.consecutiveFailures > 0) return "STALE";
    if (!imu.calibrated) return "CALIBRATING";
    return "ACTIVE";
}

bool isValidJointAngle(float angle, uint8_t board, uint8_t joint) {
    return !isnan(angle) && isfinite(angle)
        && angle >= JOINT_MIN[board][joint] && angle <= JOINT_MAX[board][joint];
}

bool angleToCalibratedPwm(float angle, uint8_t board, uint8_t leg,
                          uint8_t joint, uint16_t &pwm) {
    const ServoCalibration &cal = servoCalibration[board][leg][joint];
    if (cal.pwmMin == 0 || cal.pwmMax > 4095
        || !(cal.pwmMin < cal.pwmCenter && cal.pwmCenter < cal.pwmMax)) {
        return false;
    }

    // Check the logical IK command before converting around the horn center.
    if (!isValidJointAngle(angle, board, joint)) return false;
    const float servoAngle = cal.calibrationDeg
        + SERVO_DIRECTION[board][joint]
            * (angle - STAND_COMMAND[board][joint])
        + cal.trimDeg;
    if (!isfinite(servoAngle) || servoAngle <= 0.0f || servoAngle >= 180.0f) {
        return false;
    }

    float value;
    if (servoAngle <= 90.0f) {
        const float ratio = servoAngle / 90.0f;
        value = cal.pwmMin + ratio * (cal.pwmCenter - cal.pwmMin);
    } else {
        const float ratio = (servoAngle - 90.0f) / 90.0f;
        value = cal.pwmCenter + ratio * (cal.pwmMax - cal.pwmCenter);
    }
    pwm = (uint16_t)lroundf(value);
    return true;
}

Adafruit_PWMServoDriver &servoDriver(uint8_t board) {
    return board == 0 ? pcaLeft : pcaRight;
}

bool frameMatchesNeutralStand(float left[3][3], float right[3][3]) {
    for (uint8_t leg = 0; leg < 3; ++leg) {
        for (uint8_t joint = 0; joint < 3; ++joint) {
            if (fabsf(left[leg][joint] - STAND_COMMAND[0][joint])
                    > STAND_MATCH_TOLERANCE_DEG
                || fabsf(right[leg][joint] - STAND_COMMAND[1][joint])
                    > STAND_MATCH_TOLERANCE_DEG) {
                return false;
            }
        }
    }
    return true;
}

float allowedFrameDeltaDeg(uint32_t elapsedMs) {
    const float timeLimitedDelta = MAX_JOINT_SPEED_DEG_PER_SEC
        * elapsedMs / 1000.0f;
    return timeLimitedDelta < MAX_FRAME_DELTA_DEG
        ? timeLimitedDelta : MAX_FRAME_DELTA_DEG;
}

bool frameWithinSlewLimit(float left[3][3], float right[3][3],
                          uint32_t nowMs) {
    if (!lastAppliedCommandValid) return false;
    const uint32_t elapsedMs = (uint32_t)(nowMs - lastAppliedAtMs);
    const float allowedDelta = allowedFrameDeltaDeg(elapsedMs);
    for (uint8_t leg = 0; leg < 3; ++leg) {
        for (uint8_t joint = 0; joint < 3; ++joint) {
            if (fabsf(left[leg][joint] - lastAppliedCommand[0][leg][joint])
                    > allowedDelta + SLEW_FLOAT_EPSILON_DEG
                || fabsf(right[leg][joint] - lastAppliedCommand[1][leg][joint])
                    > allowedDelta + SLEW_FLOAT_EPSILON_DEG) {
                return false;
            }
        }
    }
    return true;
}

// Only call after all 18 hardware writes have succeeded. No interrupt reads
// this state, so copying the arrays before publishing the valid/stand flags is
// one logical commit for the motion watchdog and the next frame validator.
void commitAppliedFrame(float left[3][3], float right[3][3]) {
    for (uint8_t leg = 0; leg < 3; ++leg) {
        for (uint8_t joint = 0; joint < 3; ++joint) {
            lastAppliedCommand[0][leg][joint] = left[leg][joint];
            lastAppliedCommand[1][leg][joint] = right[leg][joint];
        }
    }
    lastAppliedWasNeutralStand = frameMatchesNeutralStand(left, right);
    lastAppliedAtMs = millis();
    lastAppliedCommandValid = true;
}

void commitAppliedStand() {
    for (uint8_t board = 0; board < 2; ++board) {
        for (uint8_t leg = 0; leg < 3; ++leg) {
            for (uint8_t joint = 0; joint < 3; ++joint) {
                lastAppliedCommand[board][leg][joint] =
                    STAND_COMMAND[board][joint];
            }
        }
    }
    lastAppliedWasNeutralStand = true;
    lastAppliedAtMs = millis();
    lastAppliedCommandValid = true;
}

void markServoBoardFault(uint8_t board) {
    if (Wire.getWireTimeoutFlag()) {
        i2cFaultSource = board == 0
            ? I2C_FAULT_PCA_0X40 : I2C_FAULT_PCA_0X41;
        i2cBusTimedOut = true;
        Wire.clearWireTimeoutFlag();
    }
    pcaReady[board] = false;
    servoHardwareReady = false;
    servoOutputsArmed = false;
}

void disableAvailableServoOutputs() {
    for (uint8_t board = 0; board < 2; ++board) {
        // 실패한 보드도 OFF를 재시도하여 순간적인 I2C 오류에 대비한다.
        for (uint8_t channel = 0; channel < 9; ++channel) {
            if (servoDriver(board).setPWM(channel, 0, 0) != 0) {
                markServoBoardFault(board);
                break;
            }
        }
    }
    servoOutputsArmed = false;
}

bool revalidateServoHardwareOutputsOff() {
    // An IMU timeout before ARM is recoverable only after the shared bus and
    // both actuator controllers have been proven healthy again. Any timeout
    // in this PCA path remains a reboot-latched actuator safety fault.
    Wire.clearWireTimeoutFlag();
    pcaReady[0] = pcaLeft.begin();
    if (Wire.getWireTimeoutFlag()) {
        i2cFaultSource = I2C_FAULT_PCA_0X40;
        i2cBusTimedOut = true;
        Wire.clearWireTimeoutFlag();
        pcaReady[0] = false;
    }
    pcaReady[1] = pcaRight.begin();
    if (Wire.getWireTimeoutFlag()) {
        i2cFaultSource = I2C_FAULT_PCA_0X41;
        i2cBusTimedOut = true;
        Wire.clearWireTimeoutFlag();
        pcaReady[1] = false;
    }
    if (pcaReady[0]) {
        pcaLeft.setPWMFreq(SERVO_FREQ);
        if (Wire.getWireTimeoutFlag()) {
            i2cFaultSource = I2C_FAULT_PCA_0X40;
            i2cBusTimedOut = true;
            Wire.clearWireTimeoutFlag();
            pcaReady[0] = false;
        }
    }
    if (pcaReady[1]) {
        pcaRight.setPWMFreq(SERVO_FREQ);
        if (Wire.getWireTimeoutFlag()) {
            i2cFaultSource = I2C_FAULT_PCA_0X41;
            i2cBusTimedOut = true;
            Wire.clearWireTimeoutFlag();
            pcaReady[1] = false;
        }
    }
    servoHardwareReady = pcaReady[0] && pcaReady[1] && !i2cBusTimedOut;
    disableAvailableServoOutputs();
    return servoHardwareReady && !i2cBusTimedOut;
}

// 18개 값을 모두 먼저 검증하여, 오류 프레임이 일부 관절에만 적용되지 않게 한다.
bool setAllServos(float left[3][3], float right[3][3]) {
    if (!servoHardwareReady) return false;

    uint16_t pwm[2][3][3];
    for (uint8_t leg = 0; leg < 3; ++leg) {
        for (uint8_t joint = 0; joint < 3; ++joint) {
            if (!angleToCalibratedPwm(left[leg][joint], 0, leg, joint,
                                      pwm[0][leg][joint])
                || !angleToCalibratedPwm(right[leg][joint], 1, leg, joint,
                                         pwm[1][leg][joint])) {
                return false;
            }
        }
    }

    for (uint8_t leg = 0; leg < 3; ++leg) {
        const uint8_t channel = leg * 3;
        for (uint8_t joint = 0; joint < 3; ++joint) {
            if (pcaLeft.setPWM(channel + joint, 0, pwm[0][leg][joint]) != 0) {
                markServoBoardFault(0);
                disableAvailableServoOutputs();
                return false;
            }
            if (pcaRight.setPWM(channel + joint, 0, pwm[1][leg][joint]) != 0) {
                markServoBoardFault(1);
                disableAvailableServoOutputs();
                return false;
            }
        }
    }
    return true;
}

bool standDefault() {
    float neutral[3][3];
    for (uint8_t leg = 0; leg < 3; ++leg) {
        for (uint8_t joint = 0; joint < 3; ++joint) {
            neutral[leg][joint] = STAND_COMMAND[0][joint];
        }
    }
    float neutralRight[3][3];
    for (uint8_t leg = 0; leg < 3; ++leg) {
        for (uint8_t joint = 0; joint < 3; ++joint) {
            neutralRight[leg][joint] = STAND_COMMAND[1][joint];
        }
    }
    if (!setAllServos(neutral, neutralRight)) return false;
    commitAppliedFrame(neutral, neutralRight);
    return true;
}

// HELLO is the explicit arm boundary. At boot every PCA9685 channel remains
// off. Once the supported robot has completed the serial handshake, enable
// one joint at a time in the neutral stand pose. This cannot infer an
// unpowered servo's physical angle, but it avoids an 18-servo simultaneous
// current/position step and makes startup deterministic.
bool armStandSlowly() {
    if (!calibrationLoaded || !servoHardwareReady) return false;
    if (servoOutputsArmed) return true;

    uint16_t pwm[2][3][3];
    for (uint8_t board = 0; board < 2; ++board) {
        const float *stand = STAND_COMMAND[board];
        for (uint8_t leg = 0; leg < 3; ++leg) {
            for (uint8_t joint = 0; joint < 3; ++joint) {
                if (!angleToCalibratedPwm(
                        stand[joint], board, leg, joint, pwm[board][leg][joint])) {
                    return false;
                }
            }
        }
    }

    // Alternate left/right legs so no whole side is energised first.
    const uint8_t legOrder[6][2] = {
        {0, 0}, {1, 1}, {0, 2}, {1, 0}, {0, 1}, {1, 2}
    };
    for (uint8_t index = 0; index < 6; ++index) {
        const uint8_t board = legOrder[index][0];
        const uint8_t leg = legOrder[index][1];
        for (uint8_t joint = 0; joint < 3; ++joint) {
            if (servoDriver(board).setPWM(leg * 3 + joint, 0,
                                          pwm[board][leg][joint]) != 0) {
                markServoBoardFault(board);
                disableAvailableServoOutputs();
                return false;
            }
            delay(ARM_CHANNEL_DELAY_MS);
        }
    }
    commitAppliedStand();
    servoOutputsArmed = true;
    return true;
}

bool controlTxBusy() {
    return controlTxCount > 0;
}

bool frameTxBusy() {
    return frameTxOffset < frameTxLength;
}

bool queueControl(const char *message) {
    if (controlTxCount >= CONTROL_TX_DEPTH) return false;
    char *slot = controlTx[controlTxTail];
    uint16_t length = (uint16_t)snprintf(slot, CONTROL_TX_SIZE, "%s\n", message);
    if (length >= CONTROL_TX_SIZE) length = CONTROL_TX_SIZE - 1;
    controlTxLength[controlTxTail] = length;
    controlTxTail = (uint8_t)((controlTxTail + 1U) % CONTROL_TX_DEPTH);
    controlTxCount++;
    return true;
}

bool queueFrameResult(bool accepted, unsigned long sequence, const char *reason) {
    if (frameTxBusy()) return false;
    uint16_t length;
    if (accepted) {
        length = (uint16_t)snprintf(
            frameTx, sizeof(frameTx), "ACK:FRAME:%lu\n", sequence);
    } else {
        length = (uint16_t)snprintf(
            frameTx, sizeof(frameTx), "NACK:FRAME:%lu:%s\n",
            sequence, reason == NULL ? "UNKNOWN" : reason);
    }
    if (length >= sizeof(frameTx)) length = sizeof(frameTx) - 1;
    frameTxLength = length;
    frameTxOffset = 0;
    return true;
}

void writePending(char *buffer, uint16_t length, uint16_t &offset) {
    if (offset >= length) return;
    int available = Serial.availableForWrite();
    if (available <= 0) return;
    uint16_t remaining = length - offset;
    uint16_t count = remaining < (uint16_t)available ? remaining : (uint16_t)available;
    offset += (uint16_t)Serial.write((const uint8_t *)buffer + offset, count);
}

void serviceSerialTransmit() {
    // Once any telemetry line starts, finish it so records never interleave.
    // At a line boundary control/ACK records always win.
    if (sensorTxOffset > 0 && sensorTxOffset < sensorTxLength) {
        writePending(sensorTx, sensorTxLength, sensorTxOffset);
        if (sensorTxOffset >= sensorTxLength) sensorTxLength = sensorTxOffset = 0;
        return;
    }
    if (imuTxOffset > 0 && imuTxOffset < imuTxLength) {
        writePending(imuTx, imuTxLength, imuTxOffset);
        if (imuTxOffset >= imuTxLength) imuTxLength = imuTxOffset = 0;
        return;
    }
    if (controlTxBusy() && controlTxOffset > 0) {
        writePending(controlTx[controlTxHead], controlTxLength[controlTxHead],
                     controlTxOffset);
        if (controlTxOffset >= controlTxLength[controlTxHead]) {
            controlTxLength[controlTxHead] = 0;
            controlTxOffset = 0;
            controlTxHead = (uint8_t)((controlTxHead + 1U) % CONTROL_TX_DEPTH);
            controlTxCount--;
        }
        return;
    }
    if (frameTxBusy()) {
        writePending(frameTx, frameTxLength, frameTxOffset);
        if (frameTxOffset >= frameTxLength) {
            frameTxLength = frameTxOffset = 0;
        }
        return;
    }
    if (controlTxBusy()) {
        writePending(controlTx[controlTxHead], controlTxLength[controlTxHead],
                     controlTxOffset);
        if (controlTxOffset >= controlTxLength[controlTxHead]) {
            controlTxLength[controlTxHead] = 0;
            controlTxOffset = 0;
            controlTxHead = (uint8_t)((controlTxHead + 1U) % CONTROL_TX_DEPTH);
            controlTxCount--;
        }
        return;
    }
    if (imuTxLength > 0) {
        writePending(imuTx, imuTxLength, imuTxOffset);
        if (imuTxOffset >= imuTxLength) imuTxLength = imuTxOffset = 0;
        return;
    }
    if (sensorTxLength > 0) {
        writePending(sensorTx, sensorTxLength, sensorTxOffset);
        if (sensorTxOffset >= sensorTxLength) sensorTxLength = sensorTxOffset = 0;
    }
}

void prepareImuFrame() {
    if (!handshakeComplete || imuMode != IMU_MODE_ENABLED) return;
    const uint32_t nowUs = micros();
    if ((uint32_t)(nowUs - imu.lastTxAtUs) < IMU_TX_INTERVAL_US) return;

    const bool busFault = i2cBusTimedOut;
    const bool stateChanged = !imu.txStateInitialized
        || imu.sequence != imu.lastTxSequence
        || imu.consecutiveFailures != imu.lastTxConsecutiveFailures
        || busFault != imu.lastTxBusFault;
    if (!stateChanged) return;

    // Latest-only: send a new sample or changed failure state once. Repeating
    // the same stale sequence at 25 Hz violates the Pi monotonic contract and
    // hides useful diagnostics in log spam.
    if (imuTxOffset > 0) return;
    StaticJsonDocument<224> doc;
    doc["seq"] = imu.sequence;
    doc["millis"] = imu.sampleMillis;
    doc["roll"] = roundf(imu.roll * 100.0f) / 100.0f;
    doc["pitch"] = roundf(imu.pitch * 100.0f) / 100.0f;
    doc["valid"] = !i2cBusTimedOut && imu.calibrated && imuFresh(nowUs)
        && imu.consecutiveFailures == 0;
    doc["calibrated"] = imu.calibrated;
    doc["sampleAgeMs"] = imuSampleAgeMs(nowUs);
    doc["consecutiveFailures"] = imu.consecutiveFailures;
    // The MPU6050 and PCA9685 share this bus.  Once Wire reports a timeout,
    // software can no longer prove that either sensing or servo writes are
    // healthy, so expose the reboot-latched hardware fault to the Pi.
    doc["busFault"] = busFault;
    if (busFault) doc["busFaultSource"] = i2cFaultSourceName();

    if (doc.overflowed()) return;
    const size_t measuredLength = measureJson(doc);
    if (measuredLength == 0 || measuredLength + 6 > sizeof(imuTx)) return;
    memcpy(imuTx, "IMU:", 4);
    const size_t jsonLength = serializeJson(doc, imuTx + 4, sizeof(imuTx) - 5);
    imuTx[4 + jsonLength] = '\n';
    imuTx[5 + jsonLength] = '\0';
    imuTxLength = (uint16_t)(jsonLength + 5);
    imuTxOffset = 0;
    imu.lastTxAtUs = nowUs;
    imu.lastTxSequence = imu.sequence;
    imu.lastTxConsecutiveFailures = imu.consecutiveFailures;
    imu.lastTxBusFault = busFault;
    imu.txStateInitialized = true;
}

void prepareSensorFrame(long distanceMm) {
    if (sensorTxLength > 0) return;

    const uint32_t nowUs = micros();
    const uint32_t nowMs = millis();
    StaticJsonDocument<640> doc;
    doc["millis"] = nowMs;
    JsonObject gyro = doc.createNestedObject("gyro");
    if (imu.lastSuccessAtUs != 0) {
        gyro["gyroX"] = imu.gyroX;
        gyro["gyroY"] = imu.gyroY;
        gyro["gyroZ"] = imu.gyroZ;
        gyro["accelX"] = imu.accelX;
        gyro["accelY"] = imu.accelY;
        gyro["accelZ"] = imu.accelZ;
    } else {
        gyro["gyroX"] = nullptr; gyro["gyroY"] = nullptr; gyro["gyroZ"] = nullptr;
        gyro["accelX"] = nullptr; gyro["accelY"] = nullptr; gyro["accelZ"] = nullptr;
    }
    JsonObject distance = doc.createNestedObject("distance");
    if (distanceMm < 0) distance["front"] = nullptr;
    else distance["front"] = (distanceMm + 5L) / 10L;
    distance["unit"] = "cm";
    JsonObject gas = doc.createNestedObject("gas");
    gas["level"] = analogRead(GAS);
    gas["unit"] = "adc";
    JsonObject dht11 = doc.createNestedObject("dht11");
    // RX traffic may prevent a safe DHT read indefinitely. Do not stamp an
    // old cached environment as fresh on every new SENSOR frame.
    if (!isfinite(cachedAirTemp) || !isfinite(cachedHumidity)
        || (uint32_t)(nowMs - lastDhtSuccessAt) > DHT_CACHE_MAX_AGE_MS) {
        dht11["temperature"] = nullptr;
        dht11["humidity"] = nullptr;
        dht11["sampleAgeMs"] = nullptr;
    } else {
        dht11["temperature"] = cachedAirTemp;
        dht11["humidity"] = cachedHumidity;
        dht11["sampleAgeMs"] = (uint32_t)(nowMs - lastDhtSuccessAt);
    }
    JsonObject posture = doc.createNestedObject("posture");
    posture["imuEnabled"] = imuMode == IMU_MODE_ENABLED;
    if (imuMode == IMU_MODE_DISABLED) {
        posture["roll"] = nullptr;
        posture["pitch"] = nullptr;
    } else {
        posture["roll"] = imu.roll;
        posture["pitch"] = imu.pitch;
    }
    posture["state"] = imuPostureState(nowUs);
    if (imuMode == IMU_MODE_DISABLED) {
        // Disabled is an intentional current state, not a 300-second-old
        // failed sample. Keep its diagnostics unambiguously fresh/idle.
        posture["sampleAgeMs"] = 0;
        posture["sequence"] = 0;
        posture["sampleRateHz"] = 0;
        posture["consecutiveFailures"] = 0;
    } else {
        posture["sampleAgeMs"] = imuSampleAgeMs(nowUs);
        posture["sequence"] = imu.sequence;
        posture["sampleRateHz"] = 100.0f;
        posture["consecutiveFailures"] = imu.consecutiveFailures;
    }
    posture["busFault"] = i2cBusTimedOut;
    if (i2cBusTimedOut) posture["busFaultSource"] = i2cFaultSourceName();

    if (doc.overflowed()) return;
    const size_t measuredLength = measureJson(doc);
    if (measuredLength == 0 || measuredLength + 9 > sizeof(sensorTx)) return;
    memcpy(sensorTx, "SENSOR:", 7);
    size_t jsonLength = serializeJson(doc, sensorTx + 7, sizeof(sensorTx) - 8);
    sensorTx[7 + jsonLength] = '\n';
    sensorTx[8 + jsonLength] = '\0';
    sensorTxLength = (uint16_t)(jsonLength + 8);
    sensorTxOffset = 0;
}

void serviceDht() {
    const uint32_t nowMs = millis();
    if (!handshakeComplete || nowMs - lastDhtAt < SENSOR_INTERVAL_MS) return;

    // DHT11 holds the CPU for about 20 ms. A newly accepted joint frame is a
    // safe slot because Pi waits for this frame's ACK and then holds the pose
    // for at least 80 ms before sending another frame. In legacy stopped/HOLD
    // mode, retain the conservative 250 ms serial-quiet requirement.
    const bool ackWindow = dhtAfterAcceptedFrame && !frameTxBusy()
        && nowMs - dhtAfterAcceptedFrameAt <= DHT_ACK_WINDOW_MAX_MS;
    const bool holdWindow = failSafeActive
        && nowMs - lastCommandAt >= DHT_QUIET_WINDOW_MS;
    if ((!ackWindow && !holdWindow) || controlTxBusy()
        || frameTxBusy() || Serial.available() > 0) return;

    // Consume the one-shot ACK window before entering the blocking driver.
    dhtAfterAcceptedFrame = false;
    lastDhtAt = nowMs;
    const float humidity = dht.readHumidity();
    const float airTemp = dht.readTemperature();
    cachedHumidity = humidity;
    cachedAirTemp = airTemp;
    if (isfinite(humidity) && isfinite(airTemp)) lastDhtSuccessAt = nowMs;
}

void startUltrasonicMeasurement() {
    noInterrupts();
    echoReady = false;
    echoRiseAtUs = 0;
    interrupts();
    digitalWrite(TRIG, LOW);
    ultrasonicStateAtUs = micros();
    ultrasonicState = US_TRIGGER_LOW;
}

void serviceSensors() {
    const unsigned long nowMs = millis();
    const unsigned long nowUs = micros();

    if (ultrasonicState == US_IDLE) {
        if (handshakeComplete && sensorTxLength == 0
            && nowMs - lastSensorAt >= SENSOR_INTERVAL_MS) {
            lastSensorAt = nowMs;
            startUltrasonicMeasurement();
        }
        return;
    }
    if (ultrasonicState == US_TRIGGER_LOW && nowUs - ultrasonicStateAtUs >= 2UL) {
        digitalWrite(TRIG, HIGH);
        ultrasonicStateAtUs = nowUs;
        ultrasonicState = US_TRIGGER_HIGH;
        return;
    }
    if (ultrasonicState == US_TRIGGER_HIGH && nowUs - ultrasonicStateAtUs >= 10UL) {
        digitalWrite(TRIG, LOW);
        ultrasonicWaitAtUs = nowUs;
        ultrasonicState = US_WAIT_ECHO;
        return;
    }
    if (ultrasonicState != US_WAIT_ECHO) return;

    bool ready;
    unsigned long duration;
    noInterrupts();
    ready = echoReady;
    duration = echoDurationUs;
    if (ready) echoReady = false;
    interrupts();

    if (ready || nowUs - ultrasonicWaitAtUs >= ULTRASONIC_TIMEOUT_US) {
        const long distanceMm = ready ? (long)(duration * 0.17f) : -1L;
        ultrasonicState = US_IDLE;
        prepareSensorFrame(distanceMm);
    }
}

void serviceMotionWatchdog() {
    const uint32_t now = millis();
    if (handshakeComplete && !failSafeActive
        && (uint32_t)(now - lastCommandAt) > SERIAL_TIMEOUT_MS) {
        // Never infer contact or support from elapsed time. A verified neutral
        // stand may resume from idle, but a non-neutral motion pose remains
        // latched until an operator performs the documented supported recovery.
        // Neither path automatically moves to stand or disables servo torque.
        failSafeActive = true;
        if (!servoHardwareReady || !servoOutputsArmed) {
            queueControl("STATUS:SERIAL_TIMEOUT:SERVO_HW_FAILED");
        } else if (lastAppliedWasNeutralStand) {
            queueControl("STATUS:SERIAL_TIMEOUT:IDLE_HOLD");
        } else {
            const bool persisted = persistMotionTimeoutLatch();
            queueControl(persisted
                ? "STATUS:SERIAL_TIMEOUT:MOTION_HOLD_LATCHED"
                : "STATUS:SERIAL_TIMEOUT:MOTION_HOLD_LATCH_PERSIST_FAILED");
        }
    }

}

bool processCommand(const char *json, unsigned long &sequence, const char *&reason) {
    replayedAcceptedFrame = false;
    StaticJsonDocument<512> doc;
    DeserializationError error = deserializeJson(doc, json);
    if (error) { reason = "BAD_JSON"; return false; }
    if (!doc["seq"].is<unsigned long>()) { reason = "NO_SEQ"; return false; }
    sequence = doc["seq"].as<unsigned long>();
    const char *crcMarker = strstr(json, ",\"crc\":");
    if (crcMarker == NULL || !doc["crc"].is<unsigned long>()
        || doc["crc"].as<unsigned long>() != frameChecksum(json, crcMarker)) {
        reason = "CHECKSUM"; return false;
    }
    if (i2cBusTimedOut) { reason = "I2C_TIMEOUT"; return false; }
    if (failSafeActive && !lastAppliedWasNeutralStand) {
        reason = "SERIAL_TIMEOUT_LATCHED"; return false;
    }
    if (!servoOutputsArmed) { reason = "NOT_ARMED"; return false; }
    if (lastAcceptedFrameValid && sequence == lastAcceptedFrameSequence) {
        if (strcmp(json, lastAcceptedFrame) == 0) {
            replayedAcceptedFrame = true;
            return true;
        }
        reason = "SEQUENCE_REUSE";
        return false;
    }
    if (!doc["L"].is<JsonArray>() || !doc["R"].is<JsonArray>()
        || doc["L"].size() != 3 || doc["R"].size() != 3) {
        reason = "BAD_SHAPE"; return false;
    }

    float left[3][3], right[3][3];
    for (uint8_t leg = 0; leg < 3; ++leg) {
        if (!doc["L"][leg].is<JsonArray>() || !doc["R"][leg].is<JsonArray>()
            || doc["L"][leg].size() != 3 || doc["R"][leg].size() != 3) {
            reason = "BAD_SHAPE"; return false;
        }
        for (uint8_t joint = 0; joint < 3; ++joint) {
            left[leg][joint] = doc["L"][leg][joint] | NAN;
            right[leg][joint] = doc["R"][leg][joint] | NAN;
            if (!isValidJointAngle(left[leg][joint], 0, joint)
                || !isValidJointAngle(right[leg][joint], 1, joint)) {
                reason = "ANGLE_RANGE"; return false;
            }
        }
    }
    const uint32_t frameValidatedAtMs = millis();
    if (!frameWithinSlewLimit(left, right, frameValidatedAtMs)) {
        reason = "SLEW_LIMIT"; return false;
    }
    if (!setAllServos(left, right)) {
        reason = servoHardwareReady ? "CALIBRATION_RANGE" : "SERVO_HW";
        return false;
    }

    commitAppliedFrame(left, right);
    lastCommandAt = millis();
    failSafeActive = false;
    return true;
}

void processLine(const char *line) {
    // Check at the complete-line boundary as RX processing may cross the
    // deadline. A late frame or HELLO must not renew an expired motion lease.
    serviceMotionWatchdog();
    if (strcmp(line, "CLEAR_MOTION_TIMEOUT_LATCH") == 0) {
        if (!motionLatchStorageReady) {
            queueControl("NACK:CLEAR_MOTION_TIMEOUT_LATCH:STORAGE");
            return;
        }
        if (!persistentMotionTimeoutLatched) {
            queueControl("NACK:CLEAR_MOTION_TIMEOUT_LATCH:NO_LATCH");
            return;
        }
        if (servoOutputsArmed || handshakeComplete) {
            queueControl("NACK:CLEAR_MOTION_TIMEOUT_LATCH:OUTPUTS_ARMED");
            return;
        }
        if (!clearPersistentMotionLatchForSupportedRecovery()) {
            queueControl("NACK:CLEAR_MOTION_TIMEOUT_LATCH:VERIFY_FAILED");
            return;
        }
        // Keep the SRAM latch asserted. Only a deliberate reset after the
        // supported on-site procedure may observe the cleared EEPROM record.
        motionLatchClearPendingReset = true;
        queueControl("ACK:CLEAR_MOTION_TIMEOUT_LATCH:RESET_REQUIRED");
        return;
    }
    const bool helloImuEnabled = strcmp(line, "HELLO") == 0;
    const bool helloImuDisabled = strcmp(line, "HELLO:IMU_OFF") == 0;
    if (helloImuEnabled || helloImuDisabled) {
        const ImuMode requestedMode = helloImuDisabled
            ? IMU_MODE_DISABLED : IMU_MODE_ENABLED;
        if (!motionLatchStorageReady) {
            queueControl("NACK:HELLO:MOTION_LATCH_STORAGE");
            return;
        }
        if (persistentMotionTimeoutLatched || motionLatchClearPendingReset) {
            queueControl("NACK:HELLO:SERIAL_TIMEOUT_LATCHED");
            return;
        }
        if (i2cBusTimedOut) {
            queueControl("NACK:HELLO:I2C_TIMEOUT");
            return;
        }
        if (failSafeActive && !lastAppliedWasNeutralStand) {
            queueControl("NACK:HELLO:SERIAL_TIMEOUT_LATCHED");
            return;
        }
        if (!servoHardwareReady) {
            queueControl("NACK:HELLO:SERVO_HW");
            return;
        }
        if (!calibrationLoaded) {
            queueControl("NACK:HELLO:CALIBRATION_REQUIRED");
            return;
        }
        // The sensor mode is a boot-session safety decision. Never allow a
        // client to escape an enabled-mode timeout by downgrading to IMU_OFF,
        // or to start MPU traffic after outputs have been armed without reset.
        if (imuMode != IMU_MODE_UNSELECTED && imuMode != requestedMode) {
            queueControl("NACK:HELLO:IMU_MODE_LOCKED");
            return;
        }
        if (handshakeComplete && !failSafeActive) {
            // A retry only repeats the response; it is not a motion heartbeat.
            queueControl(helloImuDisabled ? "ACK:HELLO:IMU_OFF" : "ACK:HELLO");
            return;
        }
        if (imuMode == IMU_MODE_UNSELECTED) {
            imuMode = requestedMode;
            if (imuMode == IMU_MODE_ENABLED) {
                mpuConnected = initializeConnectedImu();
                if (i2cBusTimedOut) {
                    queueControl("NACK:HELLO:I2C_TIMEOUT");
                    return;
                }
            }
        }
        if (imuMode == IMU_MODE_ENABLED && preArmImuTimeout) {
            mpuConnected = false;
            if (!preArmPcaControllersReachableReadOnly()) {
                queueControl("NACK:HELLO:IMU_WARMING_UP");
                return;
            }
            if (!revalidateServoHardwareOutputsOff()) {
                queueControl(i2cBusTimedOut
                    ? "NACK:HELLO:I2C_TIMEOUT"
                    : "NACK:HELLO:SERVO_HW");
                return;
            }
            preArmImuTimeout = false;
            imu.lastAttemptAtUs = micros();
            queueControl("NACK:HELLO:IMU_WARMING_UP");
            return;
        }
        if (imuMode == IMU_MODE_ENABLED && !mpuConnected) {
            queueControl("NACK:HELLO:IMU_WARMING_UP");
            return;
        }
        if (imuMode == IMU_MODE_ENABLED && !imu.calibrated) {
            // Calibrate while every servo output is still OFF. This avoids
            // servo vibration continually resetting the stationary window and
            // prevents ARM with an uncalibrated attitude estimate.
            queueControl("NACK:HELLO:IMU_WARMING_UP");
            return;
        }
        if (!armStandSlowly()) {
            queueControl("NACK:HELLO:ARM_FAILED");
            return;
        }
        handshakeComplete = true;
        lastCommandAt = millis();
        lastSensorAt = millis();
        failSafeActive = false;
        queueControl(helloImuDisabled ? "ACK:HELLO:IMU_OFF" : "ACK:HELLO");
        return;
    }
    if (strcmp(line, "PING") == 0) { queueControl("ACK:PING"); return; }
    if (!handshakeComplete) { queueControl("NACK:NO_HANDSHAKE"); return; }

    unsigned long sequence = 0;
    const char *reason = NULL;
    bool accepted = processCommand(line, sequence, reason);
    if (accepted && !replayedAcceptedFrame) {
        lastAcceptedFrameValid = true;
        lastAcceptedFrameSequence = sequence;
        strncpy(lastAcceptedFrame, line, MAX_FRAME_LEN);
        lastAcceptedFrame[MAX_FRAME_LEN] = '\0';
    }
    const bool responseQueued = queueFrameResult(accepted, sequence, reason);
    dhtAfterAcceptedFrame = accepted && !replayedAcceptedFrame && responseQueued
        && millis() - lastDhtAt >= SENSOR_INTERVAL_MS;
    if (dhtAfterAcceptedFrame) dhtAfterAcceptedFrameAt = millis();
}

void serviceSerialReceive() {
    // Any newly arriving writer invalidates the previous one-shot DHT slot.
    if (Serial.available() > 0) dhtAfterAcceptedFrame = false;
    while (Serial.available() > 0 && controlTxCount < CONTROL_TX_DEPTH
           && !frameTxBusy()) {
        const char c = (char)Serial.read();
        lastSerialByteAt = millis();
        // Accept LF (Pi protocol), CR (arduino-cli monitor), and CRLF.
        // With CRLF the second delimiter sees an empty buffer and is ignored.
        if (c == '\n' || c == '\r') {
            if (discardInputUntilNewline) {
                discardInputUntilNewline = false;
                inputLength = 0;
                continue;
            }
            if (inputLength > 0) {
                inputBuffer[inputLength] = '\0';
                processLine(inputBuffer);
                inputLength = 0;
            }
        } else {
            if (discardInputUntilNewline) continue;
            if (inputLength >= MAX_FRAME_LEN) {
                inputLength = 0;
                discardInputUntilNewline = true;
                queueControl("NACK:FRAME:0:FRAME_TOO_LONG");
            } else {
                inputBuffer[inputLength++] = c;
            }
        }
    }
}


// Keep the UART draining while a command is arriving. A gap timeout releases
// sensor work after a truncated line; discard its tail through the delimiter
// rather than accidentally treating a suffix as a new command. This timer
// never renews the motion watchdog.
bool serviceSerialPriority() {
    serviceSerialReceive();
    serviceSerialTransmit();
    serviceSerialReceive();
    if (inputLength > 0
        && (uint32_t)(millis() - lastSerialByteAt) >= SERIAL_RX_GAP_TIMEOUT_MS) {
        inputLength = 0;
        discardInputUntilNewline = true;
    }
    return inputLength > 0 || Serial.available() > 0
        || frameTxBusy() || controlTxBusy();
}

void setup() {
    Serial.begin(115200);
    Wire.begin();
    Wire.setWireTimeout(I2C_WIRE_TIMEOUT_US, true);
    I2Cdev::readTimeout = I2CDEV_READ_TIMEOUT_MS;
    dht.begin();

    pinMode(TRIG, OUTPUT);
    pinMode(ECHO, INPUT);
    pinMode(GAS, INPUT);
    digitalWrite(TRIG, LOW);
    attachInterrupt(digitalPinToInterrupt(ECHO), onEchoChanged, CHANGE);

    pcaReady[0] = pcaLeft.begin();
    pcaReady[1] = pcaRight.begin();
    if (pcaReady[0]) pcaLeft.setPWMFreq(SERVO_FREQ);
    if (pcaReady[1]) pcaRight.setPWMFreq(SERVO_FREQ);
    servoHardwareReady = pcaReady[0] && pcaReady[1];
    disableAvailableServoOutputs();
    if (Wire.getWireTimeoutFlag()) {
        if (!pcaReady[0] && !pcaReady[1]) {
            i2cFaultSource = I2C_FAULT_PCA_BOTH;
        } else if (!pcaReady[0]) {
            i2cFaultSource = I2C_FAULT_PCA_0X40;
        } else if (!pcaReady[1]) {
            i2cFaultSource = I2C_FAULT_PCA_0X41;
        } else {
            i2cFaultSource = I2C_FAULT_OTHER;
        }
        i2cBusTimedOut = true;
        Wire.clearWireTimeoutFlag();
    }
    calibrationLoaded = loadStoredCalibration();
    motionLatchStorageReady = motionLatchRegionSeparated();
    persistentMotionTimeoutLatched = !motionLatchStorageReady
        || loadPersistentMotionLatch();
    if (persistentMotionTimeoutLatched) failSafeActive = true;
    lastCommandAt = millis();
    lastSensorAt = millis();
    lastDhtAt = millis();
    imu.lastAttemptAtUs = micros();
    imu.lastTxAtUs = micros();

    Serial.println(calibrationLoaded
        ? "CALIBRATION:EEPROM_LOADED"
        : "CALIBRATION:REQUIRED:OUTPUTS_OFF");
    if (!pcaReady[0]) Serial.println("SERVO_HW:PCA9685_0X40_FAILED");
    if (!pcaReady[1]) Serial.println("SERVO_HW:PCA9685_0X41_FAILED");
    Serial.println(!servoHardwareReady ? "ARES_NOT_READY:SERVO_HW"
        : !calibrationLoaded ? "ARES_NOT_READY:CALIBRATION_REQUIRED"
        : "ARES_READY:OUTPUTS_OFF:HELLO_TO_ARM");
    if (!motionLatchStorageReady) {
        Serial.println("SAFETY_LOCKOUT:MOTION_LATCH_STORAGE");
    } else if (persistentMotionTimeoutLatched) {
        Serial.println("SAFETY_LOCKOUT:MOTION_TIMEOUT_LATCHED:OUTPUTS_OFF");
    }
    // Do not touch address 0x68 before the host explicitly selects HELLO or
    // HELLO:IMU_OFF. This lets an intentionally disabled, unstable IMU remain
    // isolated while PCA9685 bus failures continue to fail closed.
    Serial.println("IMU:DEFERRED:HELLO_SELECTS_MODE");
}

void loop() {
    serviceMotionWatchdog();
    serviceSerialReceive();

    const unsigned long now = millis();
    if (!handshakeComplete && now - lastCommandAt > HANDSHAKE_TIMEOUT_MS) {
        lastCommandAt = now;
        if (i2cBusTimedOut) {
            queueControl("ARES_NOT_READY:I2C_TIMEOUT");
        } else if (!servoHardwareReady) {
            queueControl("ARES_NOT_READY:SERVO_HW");
        } else {
            queueControl("ARES_READY");
        }
    }

    // Recheck between sensor tasks: bytes can arrive during any one of them.
    // Do not start another blocking I2C/JSON/DHT task in a partial command.
    if (serviceSerialPriority()) return;
    serviceImu();
    if (serviceSerialPriority()) return;
    prepareImuFrame();
    if (serviceSerialPriority()) return;
    serviceSensors();
    if (serviceSerialPriority()) return;
    serviceDht();
    serviceSerialTransmit();
}
