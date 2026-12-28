"""验证水平找锚点四轴保长、稳定采样及保护。"""
from pathlib import Path
from host_compiler import compiler_command, executable
from test_spider_v2_feedback import production_methods
import subprocess
import tempfile
import unittest


class HorizontalTighteningTest(unittest.TestCase):
    def test_horizontal_hold_and_repeated_measurements(self):
        methods = production_methods('Calibration.cpp', (
            'bool Calibration::horizontalHoldConflict(',
            'bool Calibration::horizontalStable(',
            'bool Calibration::take_measurement(',
            'bool Calibration::take_measurement_avg_with_check(',
        ))
        harness = r'''
#include <cassert>
#include <algorithm>
#include <array>
#include <string>
#include <cmath>
#include <cstdint>
using std::abs;
using std::max;
#define log_info(...) ((void)0)
#define log_error(...) ((void)0)
enum { _TL, _TR, _BL, _BR, ARM_COUNT };
enum { HORIZONTAL, VERTICAL };
enum { UP, DOWN, LEFT, RIGHT };
enum { CALIBRATION_IN_PROGRESS, TAKING_SLACK, EXTENDEDOUT };
int tick;
uint32_t clockMs;
uint32_t millis() { return clockMs; }
void serviceCalibrationWatchdogs(bool) {}
struct MotorUnit {
    int finish = 0, calls = 0, stops = 0, pwm = 0, pidCalls = 0, pullPWM = -500;
    bool feedbackFresh = true;
    bool useCalibrationRamp = false;
    float target = -1, position = 42;
    bool pull_tight(int, bool retainLoad=false) {
        assert(retainLoad == useCalibrationRamp);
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
    int16_t getDrivePWM() { return pwm; }
    uint16_t getCachedADC() { return 900; }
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
    void eStop(const char*) { assert(false); }
    void stopMotors() { for (auto& a : axis) a.stop(); }
} Maslow;
struct Kinematics {
    float computeTL(float, float, int) { return 42; }
    float computeTR(float, float, int) { return 42; }
    float computeBL(float, float, int) { return 42; }
    float computeBR(float, float, int) { return 42; }
    float getTlZ() { return 0; }
    float getTrZ() { return 0; }
    float getBlZ() { return 0; }
    float getBrZ() { return 0; }
    float getSpoilboardThickness() { return 0; }
    float getWorkThickness() { return 0; }
} kin;
float* get_mpos() { static float p[3] = {}; return p; }
#include "TightTrace.h"
float buffer[4][4];
float* rows[] = {buffer[0], buffer[1], buffer[2], buffer[3]};
float** measurements = nullptr;
void allocateMeasurements() { measurements = rows; }
void freeMeasurements() { measurements = nullptr; }
class Calibration {
public:
    TightTrace tightTrace;
    int measurementRun = 0, measurementCriticalCounter = 0, retractCurrentThreshold = 900;
    float calibration_data[9][4] = {}, calibrationGrid[9][2] = {};
    bool take_measurement_avg_with_check(int, int);
    bool computeXYfromLengths(float, float, float&, float&) { return true; }
    bool adjustFrameSizeToMatchFirstMeasurement() { return false; }
    void requestStateChange(int state) { currentState = state; }
    void resetCalibrationState() { measurementRun = 0; }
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
    bool verticalBLTight = false, verticalBRTight = false;
    void diagnosticStage(const char*) {}
    Kinematics* getKinematics() { return &kin; }
    float measurementToXYPlane(float v, float) { return v; }
    bool horizontalHoldConflict();
    struct HorizontalStability {
        bool active = false, windowValid = false;
        uint32_t start = 0, window = 0, lastLog = 0, lastSample = 0;
        double minimum[ARM_COUNT] = {}, maximum[ARM_COUNT] = {};
    } horizontalStability;
    bool horizontalStable(int waypoint, int run);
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
            for (auto& axis : Maslow.axis) {
                assert(axis.calls == std::min(tick, axis.finish) + 1);
                assert(axis.pidCalls == std::max(0, tick - axis.finish + 1));
                if (tick >= axis.finish) {
                    assert(axis.target == 42 && axis.pwm == 0);
                    axis.position = 43;
                }
            }
            assert(c.horizontalInitialTensionComplete == (tick == 3));
        }
        assert(c.horizontalTight[_TL] && c.horizontalTight[_TR]);
        assert(c.horizontalTight[_BL] && c.horizontalTight[_BR]);
        assert(Maslow.axis[_BL].pwm == 0 && Maslow.axis[_BR].pwm == 0);
        assert(Maslow.axis[_TL].pwm == 0 && Maslow.axis[_TR].pwm == 0);
        assert(Maslow.axis[_TL].target == 42 && Maslow.axis[_TR].target == 42);
        assert(Maslow.axis[_BL].target == 42 && Maslow.axis[_BR].target == 42);
    } while (std::next_permutation(order.begin(),order.end()));
}
void testStableWindow(int x) {
    resetAxes();
    Calibration c;
    float result[4] = {};
    Maslow.x = x;
    clockMs = 0xffffff00U;
    assert(!c.take_measurement(result, UP, 0, 900, 5));
    clockMs += 400;
    Maslow.axis[_BL].position += 0.3f;
    assert(!c.take_measurement(result, UP, 0, 900, 5));
    clockMs += 100;
    Maslow.axis[_BL].position += 0.3f;
    assert(!c.take_measurement(result, UP, 0, 900, 5));
    clockMs += 499;
    Maslow.axis[_BR].feedbackFresh = false;
    assert(!c.take_measurement(result, UP, 0, 900, 5));
    Maslow.axis[_BR].feedbackFresh = true;
    clockMs += 100;
    assert(!c.take_measurement(result, UP, 0, 900, 5));
    clockMs += 499;
    assert(!c.take_measurement(result, UP, 0, 900, 5));
    ++clockMs;
    assert(!c.take_measurement(result, UP, 0, 900, 5));
    clockMs += 100;
    assert(c.take_measurement(result, UP, 0, 900, 5));
    for (int arm=0; arm<4; ++arm) {
        auto& axis = Maslow.axis[arm];
        assert(axis.calls == 1 && axis.pidCalls == 8 && axis.target == 42);
        assert(result[arm] == axis.position && c.horizontalTight[arm]);
        assert(axis.stops == 1);
    }
}
void testUnstableTimeout() {
    resetAxes();
    Calibration c;
    float result[4] = {};
    for (int i=0; i<=20; ++i) {
        Maslow.axis[_BR].position += 1;
        assert(!c.take_measurement(result, UP, 0, 900, 0));
        assert(c.horizontalMeasurementFault == (i == 20));
        clockMs += 250;
    }
    for (auto& axis : Maslow.axis) assert(axis.stops == 2);
}
void testSimultaneous(int orientation, int dir, int first, int second) {
    resetAxes();
    Calibration c;
    c.orientation = orientation;
    for (auto& axis : Maslow.axis) axis.useCalibrationRamp = orientation == VERTICAL;
    float result[4] = {};
    Maslow.axis[second].finish = 3;
    for (tick=0; tick<3; ++tick) {
        assert(!c.take_measurement(result, dir, 0, 900, 8));
        assert(Maslow.axis[first].calls == 1);
        assert(Maslow.axis[first].pwm == (orientation == HORIZONTAL ? 0 : -500));
        assert(Maslow.axis[first].pidCalls == (orientation == HORIZONTAL ? tick + 1 : 0));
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
void testFourSamples(int waypoint) {
    resetAxes();
    Calibration c;
    const uint32_t start = clockMs;
    assert(!c.take_measurement_avg_with_check(waypoint, UP));
    for (int sample=0; sample<4; ++sample) {
        clockMs = start + 599 + sample * 100;
        assert(!c.take_measurement_avg_with_check(waypoint, UP));
        assert(c.measurementRun == sample);
        for (auto& axis : Maslow.axis) {
            assert(axis.calls == 1 && axis.stops == 1);
            axis.position = 42 + 0.1f * sample;
        }
        ++clockMs;
        assert(c.take_measurement_avg_with_check(waypoint, UP) == (sample == 3));
        assert(c.measurementRun == (sample + 1) % 4);
        assert(Maslow.holdMask == 15);
    }
    for (int arm=0; arm<4; ++arm) {
        assert(abs(c.calibration_data[waypoint][arm] - 42.15f) < 0.001f);
        assert(!c.horizontalTight[arm] && Maslow.axis[arm].calls == 1);
        assert(Maslow.axis[arm].stops == (arm >= _BL ? 2 : 1));
    }
    assert(!c.horizontalInitialTensionComplete && !c.horizontalStability.active);
}
void testInterruptedSampling() {
    resetAxes();
    Calibration c;
    assert(!c.take_measurement_avg_with_check(1, UP));
    clockMs += 600;
    assert(!c.take_measurement_avg_with_check(1, UP));
    assert(c.measurementRun == 1);
    Maslow.axis[_TL].position = 43;
    clockMs += 50;
    assert(!c.take_measurement_avg_with_check(1, UP));
    assert(c.measurementRun == 0);
    clockMs += 600;
    assert(!c.take_measurement_avg_with_check(1, UP));
    assert(c.measurementRun == 1);
    Maslow.axis[_BR].feedbackFresh = false;
    clockMs += 50;
    assert(!c.take_measurement_avg_with_check(1, UP));
    assert(c.measurementRun == 0);
    Maslow.axis[_BR].feedbackFresh = true;
    clockMs += 10;
    assert(!c.take_measurement_avg_with_check(1, UP));
    for (int sample=0; sample<4; ++sample) {
        clockMs += sample ? 100 : 600;
        assert(c.take_measurement_avg_with_check(1, UP) == (sample == 3));
    }
    assert(c.calibration_data[1][_TL] == 43);
    for (auto& axis : Maslow.axis) assert(axis.calls == 1);
}
void testSaturatedHold() {
    resetAxes();
    Calibration c;
    assert(!c.take_measurement_avg_with_check(1, UP));
    Maslow.axis[_BR].position = 51;
    Maslow.axis[_BR].pwm = -1023;
    clockMs += 600;
    assert(!c.take_measurement_avg_with_check(1, UP));
    assert(c.measurementRun == 0);
    clockMs += 4400;
    assert(!c.take_measurement_avg_with_check(1, UP));
    assert(c.currentState == EXTENDEDOUT && c.calibration_data[1][_BR] == 0);
    for (auto& axis : Maslow.axis) assert(axis.pwm == 0);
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
    Maslow.axis[_BL].position = 80;
    Maslow.axis[_BL].pwm = 1023;
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    clockMs = 1599;
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    assert(!c.horizontalMeasurementFault);
    clockMs = 1600;
    assert(!c.take_measurement(result, UP, 0, 900, 0));
    assert(c.horizontalMeasurementFault);
    for (auto& axis : Maslow.axis) assert(axis.pwm == 0);
}
void testTighteningStall(int waypoint, int orientation) {
    resetAxes();
    Calibration c;
    c.orientation = orientation;
    for (auto& axis : Maslow.axis) axis.useCalibrationRamp = orientation == VERTICAL;
    Maslow.x = 1;
    float result[4] = {};
    auto& stalled = Maslow.axis[_BR];
    stalled.finish = 10000;
    stalled.pullPWM = -1023;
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
}
void testTighteningMotionAndRecovery() {
    resetAxes();
    Calibration c;
    float result[4] = {};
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
    auto& axis = Maslow.axis[_BR];
    axis.finish = 10000;
    axis.pullPWM = -1023;
    for (int i=0; i<50; ++i) {
        clockMs += 50;
        assert(!c.take_measurement(result, UP, 0, 1000, 0));
        assert(!c.horizontalMeasurementFault);
    }
}
void testTightTrace() {
    resetAxes();
    TightTrace trace;
    auto& axis = Maslow.axis[_BL];
    const uint32_t event = 0xfffffff0U;
    char line[224];
    for (int dt = -750; dt < 0; dt += 10) {
        axis.pwm = -600;
        trace.observe(Maslow.axis, event + dt, 1, 3, false);
    }
    axis.pwm = 0;
    trace.trigger(axis, _BL, event, false);
    for (int dt = 10; dt <= 500; dt += 10) {
        axis.pwm = -40;
        assert(!trace.service(Maslow.axis, event + dt, line, sizeof(line)));
    }
    trace.finishRound();
    std::string output;
    for (int dt = 520; dt < 1200; dt += 20) {
        if (trace.service(Maslow.axis, event + dt, line, sizeof(line))) output += line;
    }
    assert(output.find("wp=1 run=3 pre/BL") != std::string::npos);
    assert(output.find("n=0/101 -500,42000,-1000,-600,-600,900") != std::string::npos);
    assert(output.find(" 0,42000,-1000,0,0,900") != std::string::npos);
    assert(output.find("n=100/101 500,42000,-1000,-40,-40,900") != std::string::npos);
    assert(!trace.active());
}
int main() {
    testTightTrace();
    testOrder();
    testStableWindow(-1);
    testStableWindow(1);
    testUnstableTimeout();
    testSimultaneous(VERTICAL, UP, _BL, _BR);
    testFourSamples(0);
    testFourSamples(5);
    testFourSamples(8);
    testInterruptedSampling();
    testSaturatedHold();
    testApplyTensionRepeatedCalls();
    testProtection();
    testTighteningStall(0, HORIZONTAL);
    testTighteningStall(8, HORIZONTAL);
    testTighteningStall(0, VERTICAL);
    testTighteningMotionAndRecovery();
    testApplyTensionKeepsOriginalBehavior();
}
'''.replace('METHODS', methods)
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(harness, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++17', '-I', str(Path(__file__).resolve().parents[2] / 'src' / 'Maslow'), str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
