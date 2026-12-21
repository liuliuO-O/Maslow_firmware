"""验证官方 v1.26 水平测量流程及 main 上带安全保护。"""
from pathlib import Path
from host_compiler import compiler_command, executable
from test_spider_v2_feedback import production_methods
import subprocess
import tempfile
import unittest


class HorizontalTighteningTest(unittest.TestCase):
    def test_official_tightening_order_and_repeated_measurements(self):
        methods = production_methods('Calibration.cpp', (
            'bool Calibration::horizontalHoldConflict(',
            'bool Calibration::take_measurement(',
        ))
        harness = r'''
#include <cassert>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
using std::abs;
#define log_info(...) ((void)0)
#define log_error(...) ((void)0)
enum { _TL, _TR, _BL, _BR, ARM_COUNT };
enum { HORIZONTAL, VERTICAL };
enum { UP, DOWN, LEFT, RIGHT };
int tick;
uint32_t clockMs;
uint32_t millis() { return clockMs; }
void serviceCalibrationWatchdogs(bool) {}
struct MotorUnit {
    int finish = 0, calls = 0, stops = 0, pwm = 0, pidCalls = 0;
    float target = -1, position = 42;
    bool pull_tight(int) {
        ++calls;
        pwm = -500;
        if (tick >= finish) { stop(); return true; }
        return false;
    }
    void stop() { ++stops; pwm = 0; }
    void recomputePID() { ++pidCalls; }
    float getPosition() { return position; }
    float getTarget() { return target; }
    int getMotorPower() { return pwm; }
    void setTarget(float p) { target = p; }
};
struct { MotorUnit axis[4]; int x = 1, y = 1; } Maslow;
struct Kinematics {
    float getTlZ() { return 0; }
    float getTrZ() { return 0; }
    float getBlZ() { return 0; }
    float getBrZ() { return 0; }
    float getSpoilboardThickness() { return 0; }
    float getWorkThickness() { return 0; }
} kin;
float* get_mpos() { static float p[3] = {}; return p; }
class Calibration {
public:
    int orientation = HORIZONTAL, diagnosticRun = -1, diagnosticCurrentThreshold = 0;
    unsigned diagnosticTightMask = 0;
    bool horizontalTight[ARM_COUNT] = {};
    bool horizontalInitialTensionComplete = false, horizontalMeasurementFault = false;
    unsigned long horizontalHoldConflictStart = 0;
    bool verticalBLTight = false, verticalBRTight = false, pull1Tight = false, pull2Tight = false;
    void diagnosticStage(const char*) {}
    Kinematics* getKinematics() { return &kin; }
    float measurementToXYPlane(float v, float) { return v; }
    bool horizontalHoldConflict();
    bool take_measurement(float result[4], int dir, int run, int current, int waypoint);
};
METHODS
void resetAxes() {
    for (auto& axis : Maslow.axis) axis = MotorUnit{};
    tick = 0;
    clockMs = 100;
}
void testOrder() {
    std::array<int,4> order = {0,1,2,3};
    do {
        resetAxes();
        Calibration c;
        float result[4] = {};
        for (int i=0; i<4; ++i) Maslow.axis[order[i]].finish = i;
        for (tick=0; tick<4; ++tick) {
            assert(!c.take_measurement(result, UP, 0, 900, 0));
            // 官方初始阶段每轮调用四轴拉紧，已判紧轴尚不切换为位置保持。
            for (auto& axis : Maslow.axis) {
                assert(axis.calls == tick + 1);
                assert(axis.pidCalls == 0);
            }
            assert(c.horizontalInitialTensionComplete == (tick == 3));
        }
        assert(c.horizontalTight[_TL] && c.horizontalTight[_TR]);
        assert(!c.horizontalTight[_BL] && !c.horizontalTight[_BR]);
        assert(Maslow.axis[_BL].pwm == 0 && Maslow.axis[_BR].pwm == 0);
        assert(Maslow.axis[_TL].target == 42 && Maslow.axis[_TR].target == 42);
        assert(Maslow.axis[_BL].target == -1 && Maslow.axis[_BR].target == -1);
    } while (std::next_permutation(order.begin(),order.end()));
}
void testSequential(int x) {
    resetAxes();
    Calibration c;
    float result[4] = {};
    Maslow.x = x;
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    assert(c.horizontalInitialTensionComplete);
    const int first = x < 0 ? _BL : _BR;
    const int second = first == _BL ? _BR : _BL;
    Maslow.axis[first].finish = 1;
    Maslow.axis[second].finish = 2;
    tick=1;
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    assert(c.horizontalTight[first] && !c.horizontalTight[second]);
    tick=2;
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    assert(c.horizontalTight[second]);
    // 官方后两带均判紧后直接测量；没有自研的750 ms等待。
    tick=3;
    assert(c.take_measurement(result, UP, 0, 900, 0));
    assert(Maslow.axis[_TL].pidCalls == 3 && Maslow.axis[_TR].pidCalls == 3);
    assert(Maslow.axis[_BL].pidCalls == 0 && Maslow.axis[_BR].pidCalls == 0);
    for (int arm=0; arm<4; ++arm) {
        assert(result[arm] == 42);
        assert(!c.horizontalTight[arm]);
    }
    assert(!c.horizontalInitialTensionComplete);
    auto calls = Maslow.axis[_TL].calls;
    assert(!c.take_measurement(result, UP, 1, 900, 0));
    assert(Maslow.axis[_TL].calls == calls + 1);
}
void testProtection() {
    resetAxes();
    Calibration c;
    float result[4] = {};
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    Maslow.axis[_TL].position = 80;
    Maslow.axis[_TL].pwm = 1023;
    Maslow.axis[_BR].finish = 100;
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    clockMs = 1599;
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    assert(!c.horizontalMeasurementFault);
    clockMs = 1600;
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    assert(c.horizontalMeasurementFault);
    for (auto& axis : Maslow.axis) assert(axis.pwm == 0);
}
int main() {
    testOrder();
    testSequential(-1);
    testSequential(1);
    testProtection();
}
'''.replace('METHODS', methods)
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(harness, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++17', str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
