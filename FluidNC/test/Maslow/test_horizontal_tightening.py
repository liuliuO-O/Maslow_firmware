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
#include "CalibrationSamplingHold.h"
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
    void reset() {}
    void resetPID() {}
    uint32_t getEncoderFeedbackAge(uint32_t) { return 0; }
    void driveLinear(double u) { pwm = std::lround(u); }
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
    float dynamicZ(float z) const { return z; }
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
    CalibrationTrace tightTrace;
    int measurementRun = 0, measurementCriticalCounter = 0, retractCurrentThreshold = 900;
    float calibration_data[9][4] = {}, calibrationGrid[9][2] = {};
    bool take_measurement_avg_with_check(int, int);
    bool computeXYfromLengths(float, float, float&, float&) { return true; }
    bool adjustFrameSizeToMatchFirstMeasurement() { return false; }
    void requestStateChange(int state) { currentState = state; }
    void resetCalibrationState() { measurementRun = 0; }
    int orientation = HORIZONTAL, diagnosticRun = -1, diagnosticCurrentThreshold = 0;
    int currentState = CALIBRATION_IN_PROGRESS;
    unsigned horizontalTightMask = 0;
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
    bool abortBeltOperation(const char*) { assert(false); return true; }
    Kinematics* getKinematics() { return &kin; }
    float measurementToXYPlane(float v, float) { return v; }
    bool horizontalHoldConflict();
    struct HorizontalStability {
        bool started = false, active = false, windowValid = false;
        uint32_t pointStart = 0, phaseStart = 0, lastObservation = 0;
        double arrival[ARM_COUNT] = {};
        MaslowCalibrationSamplingHold::Controller hold[ARM_COUNT];
        uint32_t start = 0, window = 0, lastLog = 0;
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
                if (tick == axis.finish) assert(axis.target == 42 && axis.pwm == 0);
                if (tick > axis.finish) assert(axis.target == 42 && axis.pwm == -25 * (tick - axis.finish));
            }
            assert(c.horizontalStability.active == (tick == 3));
            clockMs += 10;
        }
    } while (std::next_permutation(order.begin(),order.end()));
}
void testPair(int wp, int dir, unsigned mask) {
    resetAxes();
    Calibration c;
    float result[4] = {};
    for (auto& a : Maslow.axis) { a.finish = 2; a.pwm = -100; }
    assert(!c.take_measurement(result,dir,0,700,wp));
    assert(c.horizontalTightMask == mask);
    int early = -1;
    for (int i=0;i<4;++i) {
        auto& a = Maslow.axis[i];
        if (mask & (1U<<i)) {
            assert(a.calls==0 && a.stops==0 && a.target==42 && a.pwm==-100);
            a.position += .2f;
        } else {
            assert(a.calls==1 && a.pwm==-500);
            early=i;
        }
    }
    Maslow.axis[early].finish=1;
    Maslow.axis[early].position=40;
    ++tick; clockMs+=20;
    assert(!c.take_measurement(result,dir,0,700,wp));
    assert(Maslow.axis[early].target==40 && Maslow.axis[early].pwm==0);
    Maslow.axis[early].position=40.2f;
    ++tick; clockMs+=20;
    assert(!c.take_measurement(result,dir,0,700,wp));
    assert(c.horizontalStability.active && Maslow.axis[early].calls==2);
    for (auto& a : Maslow.axis) assert(a.target == a.position);
}
void testRelockAndStableSaturation() {
    resetAxes();
    Calibration c;
    float result[4] = {};
    auto& br = Maslow.axis[_BR];
    auto step = [&]() { return c.take_measurement(result,UP,0,700,0); };
    Maslow.axis[_TL].finish = 1;
    br.position = 452.436f;
    assert(!step() && br.target == 452.436f);
    br.position = 454.691f;
    ++tick;
    clockMs += 50;
    assert(!step() && c.horizontalStability.active && br.target == 454.691f);
    // 采样中再次偏移 2.255 mm，实际带长稳定后允许采样，目标不随读数漂移。
    br.position += 2.255f;
    bool sampled = false;
    for (int i=0; i<20 && !sampled; ++i) {
        clockMs += 50;
        sampled = step();
        assert(br.target == 454.691f && !c.horizontalMeasurementFault);
    }
    assert(sampled && br.pwm == -800 && result[_BR] == br.position);

    resetAxes();
    Calibration apply;
    apply.currentState = TAKING_SLACK;
    for (auto& a : Maslow.axis) a.useCalibrationRamp = true;
    assert(!apply.take_measurement(result,UP,0,700,0));
    assert(!apply.take_measurement(result,UP,0,700,0));
    br.position += 4;
    for (int i=0; i<110 && !apply.horizontalMeasurementFault; ++i) {
        clockMs += 50;
        assert(!apply.take_measurement(result,UP,0,700,0));
    }
    assert(apply.horizontalMeasurementFault);
}
void testWindows(int wp, bool apply, bool drift) {
    resetAxes();
    Calibration c;
    if (apply) { c.currentState = TAKING_SLACK; for (auto& a : Maslow.axis) a.useCalibrationRamp=true; }
    clockMs = UINT32_MAX - 300;
    bool done = false;
    int frames = 0;
    for (int step=0; step<140 && !done && c.currentState != EXTENDEDOUT; ++step) {
        int prev = c.measurementRun;
        for (auto& a : Maslow.axis) a.position = 42 + (drift ? (prev < 2 ? 0.0f : prev - 3.5f) : prev * 0.1f);
        done = c.take_measurement_avg_with_check(wp,UP);
        if (prev != c.measurementRun) ++frames;
        clockMs += 50;
    }
    assert(frames == 6 && done == !drift);
    assert((c.currentState == EXTENDEDOUT) == drift);
    for (int a=0; a<4; ++a) {
        assert(Maslow.axis[a].calls == (apply ? (a<2 ? 1 : 2) : (wp && a<2 ? 0 : 1)));
        assert(Maslow.axis[a].pwm == 0);
        if (!drift) assert(abs(c.calibration_data[wp][a] - 42.35f) < 0.001f);
    }
}
void testInterruptedWindow() {
    resetAxes();
    Calibration c;
    for (int i=0;i<24;++i) {
        assert(!c.take_measurement_avg_with_check(5,UP));
        clockMs+=50;
    }
    assert(c.measurementRun==1);
    Maslow.axis[_TL].position+=0.6f;
    assert(!c.take_measurement_avg_with_check(5,UP));
    assert(c.measurementRun==0 && Maslow.axis[_TL].target==42);
    assert(Maslow.axis[_TL].calls==0 && Maslow.axis[_BL].calls==1);
    freeMeasurements();
}
void testWindowFault(int kind) {
    resetAxes();
    Calibration c;
    float result[4] = {};
    auto step = [&](){ return c.take_measurement(result,UP,0,900,0); };
    assert(!step());
    if (kind == 0) clockMs += 20000;
    assert(!step());
    for (int i=0;i<110 && !c.horizontalMeasurementFault;++i) {
        clockMs += 50;
        auto& axis=Maslow.axis[_BR];
        if (kind==1) axis.feedbackFresh = false;
        if (kind==2) axis.position += 0.3f;
        if (kind==3) axis.position = 80;
        assert(!step());
    }
    assert(c.horizontalMeasurementFault);
    for (auto& axis : Maslow.axis) assert(axis.pwm == 0);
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
    assert(c.horizontalStability.active && !c.horizontalMeasurementFault);
    assert(!c.tighteningStall[_BR].active);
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
    resetAxes();
    Calibration drag;
    float result[4] = {};
    for (auto& a : Maslow.axis) a.finish = 100;
    assert(!drag.take_measurement(result, UP, 0, 700, 1));
    Maslow.axis[_TL].position += 1.2;
    Maslow.axis[_BR].position -= 1.5;
    clockMs += 30;
    assert(!drag.take_measurement(result, UP, 0, 700, 1));
    assert(Maslow.axis[_TL].target == 42 && Maslow.axis[_TL].calls == 0);
    Maslow.axis[_TL].position += 7;
    assert(!drag.take_measurement(result, UP, 0, 700, 1));
    assert(drag.horizontalMeasurementFault);
    for (auto& a : Maslow.axis) assert(!a.pwm);
    testOrder();
    testRelockAndStableSaturation();
    testPair(1,RIGHT,3);
    testPair(5,DOWN,3);
    testPair(6,UP,3);
    testPair(7,DOWN,12);
    testPair(8,LEFT,5);
    testPair(8,RIGHT,10);
    testSimultaneous(VERTICAL, UP, _BL, _BR);
    testInterruptedWindow();
    testWindows(0,false,false);
    testWindows(8,false,false);
    testWindows(0,true,false);
    testWindows(1,false,true);
    for (int i=0;i<4;++i) testWindowFault(i);
    testTighteningStall(0, HORIZONTAL);
    testTighteningStall(8, HORIZONTAL);
    testTighteningStall(0, VERTICAL);
    testTighteningMotionAndRecovery();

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
