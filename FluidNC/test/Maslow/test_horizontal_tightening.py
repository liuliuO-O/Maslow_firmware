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
            'bool Calibration::takeStableHorizontalMeasurement(',
            'bool Calibration::take_measurement(',
        ))
        harness = r'''
#include <cassert>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "CalibrationStabilityWindow.h"
#include "CalibrationSamplingHold.h"
using std::abs;
#define log_info(...) ((void)0)
#define log_error(...) ((void)0)
enum { _TL, _TR, _BL, _BR, ARM_COUNT };
enum { HORIZONTAL, VERTICAL };
enum { UP, DOWN, LEFT, RIGHT };
enum { TAKING_SLACK, CALIBRATION_IN_PROGRESS };
int tick;
uint32_t clockMs;
uint32_t millis() { return clockMs; }
void serviceCalibrationWatchdogs(bool) {}
struct MotorUnit {
    int finish = 0, calls = 0, stops = 0, pwm = 0, pidCalls = 0, samplingCalls = 0;
    float target = -1, position = 42;
    bool loaded = false, feedbackFresh = true;
    bool pull_tight(int, bool retainLoad=false) {
        ++calls;
        pwm = -500;
        if (loaded && retainLoad) return true;
        if (tick >= finish) { if (retainLoad) loaded=true; else stop(); return true; }
        return false;
    }
    void stop() { ++stops; pwm = 0; loaded = false; }
    void reset() { loaded = false; }
    void resetPID() {}
    bool encoderFeedbackFresh(uint32_t) { return feedbackFresh; }
    void recomputePID() { ++pidCalls; }
    bool recomputeCalibrationSamplingHold() { ++samplingCalls; return feedbackFresh; }
    float getPosition() { return position; }
    float getTarget() { return target; }
    int getMotorPower() { return pwm; }
    void setTarget(float p) { target = p; }
};
struct { MotorUnit axis[4]; int x = 1, y = 1; void stopMotors(){for(auto& a:axis)a.stop();} } Maslow;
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
    int currentState = TAKING_SLACK;
    unsigned diagnosticTightMask = 0;
    bool horizontalTight[ARM_COUNT] = {};
    bool horizontalInitialTensionComplete = false, horizontalMeasurementFault = false;
    unsigned long horizontalHoldConflictStart = 0;
    int stableMeasurementPoint = -1;
    uint32_t stablePointStarted = 0, stablePhaseStarted = 0, stableSampleStarted = 0;
    bool stableSampling = false;
    MaslowCalibrationStability::Window stableWindow;
    bool verticalBLTight = false, verticalBRTight = false, pull1Tight = false, pull2Tight = false;
    void diagnosticStage(const char*) {}
    Kinematics* getKinematics() { return &kin; }
    float measurementToXYPlane(float v, float) { return v; }
    bool horizontalHoldConflict();
    bool takeStableHorizontalMeasurement(float result[4], int dir, int run, int current, int waypoint);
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
void testStableSampling(bool initial) {
    resetAxes();
    Calibration c;
    c.currentState = CALIBRATION_IN_PROGRESS;
    float result[4] = {};
    int wp = initial ? 0 : 8;
    Maslow.x = -1;
    Maslow.y = 1;
    if (initial) assert(!c.take_measurement(result, UP, 0, 900, wp));
    // 后续测量点的保持轴已在转点结束时捕获参考。
    for (auto& axis : Maslow.axis) axis.setTarget(axis.position);
    assert(!c.take_measurement(result, UP, 0, 900, wp));
    assert(c.stableSampling);
    const int upperCalls = Maslow.axis[_TL].calls;
    int samples = 0;
    for (int i=0; i<100 && samples<6; ++i) {
        clockMs+=50;
        if (c.take_measurement(result, UP, samples, 900, wp)) ++samples;
    }
    assert(samples==6 && !c.horizontalMeasurementFault);
    assert(Maslow.axis[_TL].calls == upperCalls);
    if (initial) for (auto& axis : Maslow.axis) assert(axis.samplingCalls>0);
    else for (auto& axis : Maslow.axis) assert(axis.samplingCalls==0);
    for (float value : result) assert(value==42);
    if (!initial) assert(Maslow.axis[_BL].loaded && Maslow.axis[_BR].loaded);
    // 缺少有效反馈时稳定窗口失败，超时后全轴停止。
    Maslow.axis[_TL].feedbackFresh=false;
    clockMs+=8000;
    assert(!c.take_measurement(result, UP, 5, 900, wp));
    assert(c.horizontalMeasurementFault);
    for (auto& axis : Maslow.axis) assert(axis.pwm==0);
}
void testDampedSamplingHold() {
    using MaslowCalibrationSamplingHold::Controller;
    Controller hold;
    assert(hold.update(100, 50.0, 50.0, -600.0));
    assert(hold.output()==-600.0);
    assert(hold.update(100, 50.0, 50.0, 0.0));
    assert(hold.output()==-600.0); // repeated calls must not ramp within the same sample
    assert(hold.update(110, 50.0, 50.0, 0.0));
    assert(hold.output()==-575.0);
    assert(!hold.update(211, 50.0, 50.0, 0.0));
    hold.reset();
    assert(hold.update(300, 50.0, 50.0, 0.0));
    assert(hold.update(310, 50.01, 50.0, 0.0));
    // Tiny positive measurement movement produces a small negative duty, without a 75 PWM step.
    assert(hold.output()<0 && hold.output()>-25.0);
    const double last = hold.output();
    assert(hold.update(320, 52.0, 50.0, 0.0));
    assert(std::abs(hold.output()-last)<=25.0+1e-8);
    assert(hold.update(330, 50.0, 50.0, 0.0));
    assert(std::abs(hold.output())<=800.0);
    hold.reset();
    assert(hold.update(400, 50.0, 50.0, 1023.0));
    assert(hold.output()==800.0);
}
void testSamplingHoldConflict() {
    resetAxes();
    Calibration c;
    c.currentState = CALIBRATION_IN_PROGRESS;
    float result[4] = {};
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    assert(c.stableSampling);
    auto& axis = Maslow.axis[_TR];
    axis.position = 75;
    axis.pwm = 800;
    clockMs += 50;
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    assert(!c.horizontalMeasurementFault);
    clockMs += 1500;
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    assert(c.horizontalMeasurementFault);
    for (auto& motor : Maslow.axis) assert(motor.pwm==0);
}
int main() {
    testOrder();
    testSequential(-1);
    testSequential(1);
    testProtection();
    testStableSampling(true);
    testStableSampling(false);
    testDampedSamplingHold();
    testSamplingHoldConflict();
}
'''.replace('METHODS', methods)
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(harness, encoding='utf-8')
            header_dir = Path(__file__).resolve().parents[2] / 'src' / 'Maslow'
            subprocess.run(compiler_command() + ['-std=c++17', '-I', str(header_dir), str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
