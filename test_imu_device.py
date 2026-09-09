"""Execute IMU initialization against a fault-injecting register bus."""
import pathlib
import subprocess
import tempfile
import unittest


class ImuDeviceTest(unittest.TestCase):
    def test_identity_configuration_and_bus_failures(self):
        source = r'''
#include "ImuDevice.h"
#include <cassert>
#include <map>
struct Bus {
    std::map<int,int> regs;
    int writes = 0, operations = 0, failAt = -1;
    bool corrupt = false;
    bool read(uint8_t r, uint8_t &v) {
        if (++operations == failAt) return false;
        v = regs[r];
        if (corrupt && r == 0x1B) v = 0x08;
        return true;
    }
    bool write(uint8_t r, uint8_t v) {
        if (++operations == failAt) return false;
        ++writes; regs[r] = v; return true;
    }
    void settle() {}
};
int main() {
    for (int id : {0x68, 0x70}) {
        Bus b; b.regs[0x75] = id; uint8_t identity;
        assert(initializeImuDevice(b, identity));
        assert(identity == id);
        assert(b.regs[0x1B] == 0 && b.regs[0x1C] == 0);
        assert(b.regs[0x19] == 9 && b.regs[0x6B] == 1);
        assert(b.regs.count(0x1D) == (id == 0x70 ? 1 : 0));
        if (id == 0x70) assert(b.regs[0x1D] == 3);
        for (int n = 1; n <= b.operations; ++n) {
            Bus fail; fail.regs[0x75] = id; fail.failAt = n;
            assert(!initializeImuDevice(fail, identity));
        }
        Bus wrong; wrong.regs[0x75] = id; wrong.corrupt = true;
        assert(!initializeImuDevice(wrong, identity));
    }
    for (int id : {0, 0xFF, 0x71, 0x69}) {
        Bus b; b.regs[0x75] = id; uint8_t identity;
        assert(!initializeImuDevice(b, identity)); assert(b.writes == 0);
    }
}
'''
        with tempfile.TemporaryDirectory() as d:
            cpp = pathlib.Path(d) / 'test.cpp'
            exe = pathlib.Path(d) / 'test'
            cpp.write_text(source)
            subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                            '-I', str(pathlib.Path(__file__).parent / 'main'),
                            str(cpp), '-o', str(exe)], check=True)
            subprocess.run([str(exe)], check=True)
