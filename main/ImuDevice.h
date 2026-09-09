#pragma once
#include <stdint.h>

// Register contracts: MPU-6050 RM-MPU-6000A and MPU-6500 RM-MPU-6500A.
// IO must provide bounded read/write operations and preserve bus timeout latches.
template <typename IO>
bool initializeImuDevice(IO &io, uint8_t &identity) {
    identity = 0;
    if (!io.read(0x75, identity) || (identity != 0x68 && identity != 0x70))
        return false;
    const uint8_t registers[] = {0x6B, 0x6C, 0x1A, 0x1B, 0x1C, 0x19};
    // Wake/PLL, all axes enabled, gyro DLPF, +/-250 dps, +/-2 g, 100 Hz.
    const uint8_t values[] = {0x01, 0x00, 0x03, 0x00, 0x00, 0x09};
    for (uint8_t i = 0; i < sizeof(registers); ++i) {
        uint8_t actual = 0;
        if (!io.write(registers[i], values[i])) return false;
        if (i == 0) io.settle();
        if (!io.read(registers[i], actual) || actual != values[i]) return false;
    }
    if (identity == 0x70) {
        // MPU6500 has a separate accelerometer filter register. Do not write
        // this address on MPU6050 (where it is the free-fall threshold).
        uint8_t actual = 0;
        if (!io.write(0x1D, 0x03) || !io.read(0x1D, actual) || actual != 0x03)
            return false;
    }
    return true;
}
