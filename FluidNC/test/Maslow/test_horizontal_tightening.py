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
enum { CALIBRATION_IN_PROGRESS, TAKING_SLACK };
int tick;
uint32_t clockMs;
uint32_t millis() { return clockMs; }
void serviceCalibrationWatchdogs(bool) {}
struct MotorUnit {
    int finish = 0, calls = 0, stops = 0, pwm = 0, pidCalls = 0, pullPWM = -500;
    bool feedbackFresh = true;
    float target = -1, position = 42;
    bool pull_tight(int, bool retainLoad=false) {
        ++calls;
        pwm = pullPWM;
        if (tick >= finish) {
            if (retainLoad) pwm = std::max(pullPWM, -700);
            else stop();
            return true;
        }
        return false;
    }
    void stop() { ++stops; pwm = 0; }
    void recomputePID() { ++pidCalls; }
    float getPosition() { return position; }
    float getTarget() { return target; }
    int getMotorPower() { return pwm; }
    double getMotorCurrent() { return 900; }
    bool encoderFeedbackFresh(uint32_t) { return feedbackFresh; }
    void setTarget(float p) { target = p; }
};
struct MotionDiagnostics { enum class Mode { Hold }; };
struct {
    MotorUnit axis[4];
    int x = 1, y = 1;
    unsigned holdMask = 0;
    void recordMotion(MotionDiagnostics::Mode, int, unsigned mask) { holdMask = mask; }
    void stopMotors() { for (auto& a : axis) a.stop(); }
} Maslow;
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
    int currentState = CALIBRATION_IN_PROGRESS;
    unsigned diagnosticTightMask = 0;
    bool horizontalTight[ARM_COUNT] = {};
    bool horizontalInitialTensionComplete = false, horizontalMeasurementFault = false;
    unsigned long horizontalHoldConflictStart = 0;
    struct TighteningStallMonitor {
        bool active = false;
        uint32_t since = 0, last = 0;
        double minimum = 0, maximum = 0;
    };
    TighteningStallMonitor tighteningStall[ARM_COUNT] = {};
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
            // 已判紧轴等待其余轴，本阶段不会反复张紧或切换位置保持。
            for (auto& axis : Maslow.axis) {
                assert(axis.calls == std::min(tick, axis.finish) + 1);
                assert(axis.pidCalls == 0);
                if (tick >= axis.finish && tick < 3) assert(axis.pwm == -500);
            }
            assert(c.horizontalInitialTensionComplete == (tick == 3));
        }
        assert(c.horizontalTight[_TL] && c.horizontalTight[_TR]);
        assert(!c.horizontalTight[_BL] && !c.horizontalTight[_BR]);
        assert(Maslow.axis[_BL].pwm == 0 && Maslow.axis[_BR].pwm == 0);
        assert(Maslow.axis[_TL].pwm == -500 && Maslow.axis[_TR].pwm == -500);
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
    assert(Maslow.axis[first].pwm == -500);
    tick=2;
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    assert(c.horizontalTight[second]);
    assert(Maslow.axis[first].pwm == -500 && Maslow.axis[second].pwm == -500);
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
    assert(Maslow.axis[first].pwm == 0 && Maslow.axis[second].pwm == 0);
    auto calls = Maslow.axis[_TL].calls;
    assert(!c.take_measurement(result, UP, 1, 900, 0));
    assert(Maslow.axis[_TL].calls == calls + 1);
}
void testSimultaneous(int orientation, int dir, int first, int second) {
    resetAxes();
    Calibration c;
    c.orientation = orientation;
    float result[4] = {};
    Maslow.axis[second].finish = 3;
    for (tick=0; tick<3; ++tick) {
        assert(!c.take_measurement(result, dir, 0, 900, 8));
        assert(Maslow.axis[first].calls == 1 && Maslow.axis[first].pwm == -500);
        assert(Maslow.axis[second].calls == tick + 1);
    }
    assert(c.take_measurement(result, dir, 0, 900, 8));
    assert(Maslow.axis[first].calls == 1 && Maslow.axis[second].calls == 4);
    assert(Maslow.axis[first].pwm == 0 && Maslow.axis[second].pwm == 0);
    if (orientation == HORIZONTAL) {
        assert(Maslow.holdMask == (15U ^ (1U << first) ^ (1U << second)));
    }
    for (int arm=0; arm<4; ++arm) {
        assert(result[arm] == 42);
        if (arm != first && arm != second) assert(Maslow.axis[arm].calls == 0);
    }
    // The second sample starts a new, independent tightening cycle.
    assert(c.take_measurement(result, dir, 1, 900, 8));
    assert(Maslow.axis[first].calls == 2 && Maslow.axis[second].calls == 5);
}
void testSixIndependentRounds() {
    resetAxes();
    Calibration c;
    float result[4] = {};
    Maslow.x = 1;
    for (int run=0; run<6; ++run) {
        assert(!c.take_measurement(result, UP, run, 1000, 0)); // four-belt pre-tension
        assert(!c.take_measurement(result, UP, run, 1000, 0)); // BR
        assert(Maslow.axis[_BR].pwm == -500);
        assert(!c.take_measurement(result, UP, run, 1000, 0)); // BL
        assert(Maslow.axis[_BR].pwm == -500 && Maslow.axis[_BL].pwm == -500);
        assert(c.take_measurement(result, UP, run, 1000, 0));
        assert(Maslow.axis[_BR].pwm == 0 && Maslow.axis[_BL].pwm == 0);
        assert(Maslow.axis[_TL].calls == run+1 && Maslow.axis[_TR].calls == run+1);
        assert(Maslow.axis[_BR].calls == 2*(run+1) && Maslow.axis[_BL].calls == 2*(run+1));
        assert(!c.horizontalInitialTensionComplete);
        for (bool tight : c.horizontalTight) assert(!tight);
    }
}
void testApplyTensionRepeatedCalls() {
    resetAxes();
    Calibration c;
    c.currentState = TAKING_SLACK;
    float result[4] = {};
    Maslow.axis[_BR].finish = 3;
    for (tick=0; tick<3; ++tick) {
        assert(!c.take_measurement(result, UP, 0, 900, 0));
        assert(Maslow.axis[_TL].calls == tick + 1 && Maslow.axis[_TL].pwm == 0);
    }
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
void testTighteningStall(int waypoint, int orientation, bool initial) {
    resetAxes();
    Calibration c;
    c.orientation = orientation;
    Maslow.x = 1;
    float result[4] = {};
    auto& stalled = Maslow.axis[_BR];
    if (waypoint <= 5 && orientation == HORIZONTAL && !initial) {
        assert(!c.take_measurement(result, UP, 0, 1000, waypoint));
    }
    stalled.finish = 10000;
    stalled.pullPWM = -1023;
    const int otherCalls = Maslow.axis[_BL].calls;
    uint32_t start = clockMs;
    for (unsigned elapsed = 0; elapsed < 2000; elapsed += 50) {
        clockMs = start + elapsed;
        assert(!c.take_measurement(result, UP, 0, 1000, waypoint));
        assert(!c.horizontalMeasurementFault);
    }
    clockMs = start + 2000;
    assert(!c.take_measurement(result, UP, 0, 1000, waypoint));
    assert(c.horizontalMeasurementFault);
    for (auto& axis : Maslow.axis) assert(axis.pwm == 0);
    if (waypoint <= 5 && !initial) assert(Maslow.axis[_BL].calls == otherCalls);
}
void testTighteningMotionAndRecovery() {
    resetAxes();
    Calibration c;
    float result[4] = {};
    assert(!c.take_measurement(result, UP, 0, 1000, 0));
    auto& axis = Maslow.axis[_BR];
    axis.finish = 10000;
    axis.pullPWM = -1023;
    for (int i=0; i<60; ++i) {
        clockMs += 50;
        axis.position += 0.1f;
        assert(!c.take_measurement(result, UP, 0, 1000, 0));
        assert(!c.horizontalMeasurementFault);
    }
    // Output below the threshold and a successful pull must clear the window.
    axis.pullPWM = -999;
    clockMs += 50;
    assert(!c.take_measurement(result, UP, 0, 1000, 0));
    assert(!c.tighteningStall[_BR].active);
    axis.pullPWM = -1023;
    uint32_t start = clockMs;
    for (unsigned elapsed=0; elapsed<2000; elapsed+=50) {
        clockMs = start + elapsed;
        assert(!c.take_measurement(result, UP, 0, 1000, 0));
        assert(!c.horizontalMeasurementFault);
    }
    tick = axis.finish;
    clockMs = start + 2000;
    assert(!c.take_measurement(result, UP, 0, 1000, 0));
    assert(c.horizontalTight[_BR] && !c.horizontalMeasurementFault);
    assert(!c.tighteningStall[_BR].active);
}
void testApplyTensionKeepsOriginalBehavior() {
    resetAxes();
    Calibration c;
    c.currentState = TAKING_SLACK;
    float result[4] = {};
    assert(!c.take_measurement(result, UP, 0, 1000, 0));
    auto& axis = Maslow.axis[_BR];
    axis.finish = 10000;
    axis.pullPWM = -1023;
    for (int i=0; i<50; ++i) {
        clockMs += 50;
        assert(!c.take_measurement(result, UP, 0, 1000, 0));
        assert(!c.horizontalMeasurementFault);
    }
}
int main() {
    testOrder();
    testSequential(-1);
    testSequential(1);
    testSimultaneous(HORIZONTAL, UP, _BL, _BR);
    testSimultaneous(HORIZONTAL, DOWN, _TL, _TR);
    testSimultaneous(HORIZONTAL, LEFT, _TR, _BR);
    testSimultaneous(HORIZONTAL, RIGHT, _TL, _BL);
    testSimultaneous(VERTICAL, UP, _BL, _BR);
    testSixIndependentRounds();
    testApplyTensionRepeatedCalls();
    testProtection();
    testTighteningStall(0, HORIZONTAL, true);
    testTighteningStall(0, HORIZONTAL, false);
    testTighteningStall(8, HORIZONTAL, false);
    testTighteningStall(0, VERTICAL, false);
    testTighteningMotionAndRecovery();
    testApplyTensionKeepsOriginalBehavior();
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
