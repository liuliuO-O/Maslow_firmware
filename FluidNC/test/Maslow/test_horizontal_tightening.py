"""验证水平前六点的锁定参考稳定采样流程（下带对称同步重拉）。"""
from pathlib import Path
from host_compiler import compiler_command, executable
from test_spider_v2_feedback import production_methods
import subprocess
import tempfile
import unittest

FIRMWARE = Path(__file__).resolve().parents[2] / 'src/Maslow'


class HorizontalTighteningTest(unittest.TestCase):
    def test_locked_reference_sampling(self):
        methods = production_methods('Calibration.cpp', (
            'void Calibration::clearHorizontalSampleState(',
            'bool Calibration::takeStableHorizontalMeasurement(',
        ))
        harness = r'''
#include <cassert>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
using std::abs;
using std::max;
#define log_info(...) ((void)0)
#define log_error(...) ((void)0)
#include "CalibrationStabilityWindow.h"
#include "CalibrationSamplingHold.h"
enum { _TL, _TR, _BL, _BR, ARM_COUNT };
enum { HORIZONTAL, VERTICAL };
enum { UP, DOWN, LEFT, RIGHT };
enum { CALIBRATION_IN_PROGRESS, TAKING_SLACK };
int tick;
uint32_t clockMs;
uint32_t millis() { return clockMs; }
void serviceCalibrationWatchdogs(bool) {}
struct MotorUnit {
    int finish = 0, calls = 0, stops = 0, resets = 0, pidCalls = 0, resetPidCalls = 0;
    double pwm = 0;
    uint16_t holdPwm = 0;
    float target = -1, position = 42;
    bool holdOk = true, feedbackFresh = true;
    bool pull_tight(int, bool retainLoad = false) {
        ++calls;
        pwm = -300;
        if (tick >= finish) {
            if (retainLoad) {
                holdPwm = 500;
                pwm = -500;
            } else {
                stop();
            }
            return true;
        }
        return false;
    }
    void stop() { ++stops; pwm = 0; holdPwm = 0; }
    void reset() { ++resets; holdPwm = 0; }
    void resetPID() { ++resetPidCalls; }
    void recomputePID() { ++pidCalls; }
    bool recomputeCalibrationSamplingHold() { return holdOk; }
    float getPosition() { return position; }
    float getTarget() { return target; }
    void setTarget(float t) { target = t; }
    double getMotorPower() { return pwm; }
    double getMotorCurrent() { return 900; }
    uint16_t getCalibrationHoldPwm() { return holdPwm; }
    bool encoderFeedbackFresh(uint32_t) { return feedbackFresh; }
};
struct {
    MotorUnit axis[4];
    int x = 1, y = 1;
    int stopCalls = 0;
    void stopMotors() { ++stopCalls; for (auto& a : axis) a.stop(); }
    std::string axis_id_to_label(int) { return "AX"; }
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
    int stableMeasurementPoint = -1;
    uint32_t stablePointStarted = 0, stablePhaseStarted = 0, stableSampleStarted = 0;
    bool stableSampling = false;
    MaslowCalibrationStability::Window stableWindow;
    struct TighteningStallMonitor {
        bool active = false;
        uint32_t since = 0, last = 0;
        double minimum = 0, maximum = 0;
    };
    TighteningStallMonitor tighteningStall[ARM_COUNT] = {};
    void diagnosticStage(const char*) {}
    Kinematics* getKinematics() { return &kin; }
    float measurementToXYPlane(float v, float) { return v; }
    void clearHorizontalSampleState();
    bool takeStableHorizontalMeasurement(float result[4], int dir, int run, int current, int waypoint);
};
METHODS
void resetAxes() {
    for (auto& axis : Maslow.axis) axis = MotorUnit{};
    Maslow.x = 1; Maslow.y = 1; Maslow.stopCalls = 0;
    tick = 0;
    clockMs = 100;
}
// Drives phase 1 until all four axes are tight; returns the tick at completion.
void runPhase1(Calibration& c) {
    for (tick = 0; tick < 4; ++tick) {
        float result[4] = {};
        assert(!c.takeStableHorizontalMeasurement(result, UP, 0, 900, 0));
    }
}
void runPhase2(Calibration& c) {
    tick = 4;
    for (int i = 0; i < 4; ++i) {
        float result[4] = {};
        assert(!c.takeStableHorizontalMeasurement(result, UP, 0, 900, 0));
    }
}
void testPhase1Parallel() {
    std::array<int,4> order = {0,1,2,3};
    do {
        resetAxes();
        Calibration c;
        float result[4] = {};
        for (int i=0; i<4; ++i) Maslow.axis[order[i]].finish = i;
        for (tick=0; tick<4; ++tick) {
            assert(!c.takeStableHorizontalMeasurement(result, UP, 0, 900, 0));
            for (auto& axis : Maslow.axis) {
                assert(axis.calls == tick + 1);
                assert(axis.pidCalls == 0);
                if (tick >= axis.finish && tick < 3) assert(axis.holdPwm == 500 && axis.pwm == -500);
            }
            assert(c.horizontalInitialTensionComplete == (tick == 3));
        }
        assert(c.horizontalTight[_TL] && c.horizontalTight[_TR]);
        // 下带在进入阶段二前被释放，TL/TR 锁定在当前位置。
        assert(!c.horizontalTight[_BL] && !c.horizontalTight[_BR]);
        assert(Maslow.axis[_BL].pwm == 0 && Maslow.axis[_BR].pwm == 0);
        assert(Maslow.axis[_TL].target == 42 && Maslow.axis[_TR].target == 42);
        assert(c.stableSampling == false);
    } while (std::next_permutation(order.begin(), order.end()));
}
void testSymmetricBottomAndSampling() {
    resetAxes();
    Calibration c;
    for (int i=0; i<4; ++i) Maslow.axis[i].finish = i;
    runPhase1(c);
    // Phase 2: both bottom belts are pulled in the same call with the same finish.
    int callsBefore[4];
    for (int i=0; i<4; ++i) callsBefore[i] = Maslow.axis[i].calls;
    Maslow.axis[_BR].finish = 5;
    Maslow.axis[_BL].finish = 5;
    tick = 4;
    float result[4] = {};
    clockMs = 200;
    assert(!c.takeStableHorizontalMeasurement(result, UP, 0, 900, 0));
    assert(Maslow.axis[_BR].calls == callsBefore[_BR] + 1);
    assert(Maslow.axis[_BL].calls == callsBefore[_BL] + 1);
    assert(Maslow.axis[_TL].pidCalls == 1 && Maslow.axis[_TR].pidCalls == 1);
    assert(!c.stableSampling);
    tick = 5;
    clockMs = 300;
    assert(!c.takeStableHorizontalMeasurement(result, UP, 0, 900, 0));
    assert(c.stableSampling);
    assert(c.horizontalTight[_BR] && c.horizontalTight[_BL]);
    assert(Maslow.axis[_BR].calls == callsBefore[_BR] + 2);
    assert(Maslow.axis[_BL].calls == callsBefore[_BL] + 2);
    for (int i=0; i<4; ++i) {
        assert(Maslow.axis[i].target == 42);
        assert(Maslow.axis[i].resetPidCalls >= 2);
    }
    int pullCalls[4];
    for (int i=0; i<4; ++i) pullCalls[i] = Maslow.axis[i].calls;
    bool done = false;
    for (clockMs = 400; clockMs <= 1300 && !done; clockMs += 100) {
        tick = 7;
        done = c.takeStableHorizontalMeasurement(result, UP, 0, 900, 0);
    }
    assert(done);
    // 采样阶段不再调用 pull_tight，避免重复拉紧拖动滑座。
    for (int i=0; i<4; ++i) assert(Maslow.axis[i].calls == pullCalls[i]);
    for (int i=0; i<4; ++i) assert(std::abs(result[i] - 42.0f) < 1e-4);
    assert(c.stableWindow.update(2000, result, false) == false);
    // A second run on the same waypoint re-samples without re-tensioning.
    for (clockMs = 2100; clockMs <= 3100; clockMs += 100) {
        float again[4] = {};
        tick = 100;
        if (c.takeStableHorizontalMeasurement(again, UP, 1, 900, 0)) break;
    }
    for (int i=0; i<4; ++i) assert(Maslow.axis[i].calls == pullCalls[i]);
}
void testConflict() {
    resetAxes();
    Calibration c;
    for (int i=0; i<4; ++i) Maslow.axis[i].finish = i;
    runPhase1(c);
    tick = 9;
    // Force a top-hold conflict: target far from position with full PWM.
    Maslow.axis[_TL].finish = 99;
    Maslow.axis[_TL].target = 0;
    Maslow.axis[_TL].pwm = -1023;
    Maslow.axis[_BR].finish = 99;
    Maslow.axis[_BL].finish = 99;
    float result[4] = {};
    clockMs = 500;
    assert(!c.takeStableHorizontalMeasurement(result, UP, 0, 900, 0));
    assert(!c.horizontalMeasurementFault);
    clockMs = 500 + 1500;
    assert(!c.takeStableHorizontalMeasurement(result, UP, 0, 900, 0));
    assert(c.horizontalMeasurementFault);
    assert(Maslow.stopCalls == 1);
}
int main() {
    testPhase1Parallel();
    testSymmetricBottomAndSampling();
    testConflict();
}
'''.replace('METHODS', methods)
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(harness, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++17', '-I', str(FIRMWARE), str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


    def test_apply_tension_reuses_locked_reference_sampling(self):
        source = (FIRMWARE / 'Calibration.cpp').read_text(encoding='utf-8-sig')
        self.assertIn('currentState == CALIBRATION_IN_PROGRESS || currentState == TAKING_SLACK', source)
        methods = production_methods('Calibration.cpp', (
            'void Calibration::clearHorizontalSampleState(',
            'bool Calibration::takeStableHorizontalMeasurement(',
            'bool Calibration::take_measurement_avg_with_check(',
        ))
        harness = r'''
#include <cassert>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
using std::abs;
using std::max;
#define log_info(...) ((void)0)
#define log_error(...) ((void)0)
#include "CalibrationStabilityWindow.h"
#include "CalibrationSamplingHold.h"
enum { _TL, _TR, _BL, _BR, ARM_COUNT };
enum { HORIZONTAL, VERTICAL };
enum { UP, DOWN, LEFT, RIGHT };
enum { CALIBRATION_IN_PROGRESS, TAKING_SLACK, EXTENDEDOUT };
int tick = 100;
uint32_t clockMs = 100;
uint32_t millis() { return clockMs; }
void serviceCalibrationWatchdogs(bool) {}
struct MotorUnit {
    int calls = 0, stops = 0, resets = 0, pidCalls = 0, resetPidCalls = 0;
    double pwm = 0;
    uint16_t holdPwm = 0;
    float target = -1, position = 42;
    bool holdOk = true, feedbackFresh = true;
    bool pull_tight(int, bool retainLoad = false) {
        ++calls;
        pwm = -300;
        if (tick >= 4) {
            if (retainLoad) {
                holdPwm = 500;
                pwm = -500;
            } else {
                stop();
            }
            return true;
        }
        return false;
    }
    void stop() { ++stops; pwm = 0; holdPwm = 0; }
    void reset() { ++resets; holdPwm = 0; }
    void resetPID() { ++resetPidCalls; }
    void recomputePID() { ++pidCalls; }
    bool recomputeCalibrationSamplingHold() { return holdOk; }
    float getPosition() { return position; }
    float getTarget() { return target; }
    void setTarget(float t) { target = t; }
    double getMotorPower() { return pwm; }
    double getMotorCurrent() { return 900; }
    uint16_t getCalibrationHoldPwm() { return holdPwm; }
    bool encoderFeedbackFresh(uint32_t) { return feedbackFresh; }
};
struct {
    MotorUnit axis[4];
    int x = 0, y = 0;
    int stopCalls = 0;
    void stopMotors() { ++stopCalls; for (auto& a : axis) a.stop(); }
    void eStop(const char*) {}
    std::string axis_id_to_label(int) { return "AX"; }
} Maslow;
struct Kinematics {
    float getTlZ() { return 0; }
    float getTrZ() { return 0; }
    float getBlZ() { return 0; }
    float getBrZ() { return 0; }
    float getSpoilboardThickness() { return 0; }
    float getWorkThickness() { return 0; }
    float computeTL(float, float, float) { return 0; }
    float computeTR(float, float, float) { return 0; }
    float computeBL(float, float, float) { return 0; }
    float computeBR(float, float, float) { return 0; }
} kin;
float* get_mpos() { static float p[3] = {}; return p; }
static float** measurements = nullptr;
void allocateMeasurements() {
    measurements = new float*[4];
    for (int i = 0; i < 4; ++i) measurements[i] = new float[4];
}
void freeMeasurements() {
    if (!measurements) return;
    for (int i = 0; i < 4; ++i) delete[] measurements[i];
    delete[] measurements;
    measurements = nullptr;
}
class Calibration {
public:
    int orientation = HORIZONTAL, diagnosticRun = -1, diagnosticCurrentThreshold = 0;
    int currentState = TAKING_SLACK, waypoint = 0;
    int retractCurrentThreshold = 900;
    unsigned diagnosticTightMask = 0;
    bool horizontalTight[ARM_COUNT] = {};
    bool horizontalInitialTensionComplete = false, horizontalMeasurementFault = false;
    unsigned long horizontalHoldConflictStart = 0;
    int measurementRun = 0, measurementCriticalCounter = 0;
    int stableMeasurementPoint = -1;
    uint32_t stablePointStarted = 0, stablePhaseStarted = 0, stableSampleStarted = 0;
    bool stableSampling = false;
    float calibration_data[10][ARM_COUNT] = {};
    float (*calibrationGrid)[2] = nullptr;
    MaslowCalibrationStability::Window stableWindow;
    struct TighteningStallMonitor {
        bool active = false;
        uint32_t since = 0, last = 0;
        double minimum = 0, maximum = 0;
    };
    TighteningStallMonitor tighteningStall[ARM_COUNT] = {};
    void diagnosticStage(const char*) {}
    Kinematics* getKinematics() { return &kin; }
    float measurementToXYPlane(float v, float) { return v; }
    float measurementFromXYPlane(float v, float) { return v; }
    bool computeXYfromLengths(double, double, float&, float&) { return true; }
    bool adjustFrameSizeToMatchFirstMeasurement() { return true; }
    void resetCalibrationState() {}
    void requestStateChange(int) {}
    void clearHorizontalSampleState();
    bool takeStableHorizontalMeasurement(float result[4], int dir, int run, int current, int waypoint);
    bool take_measurement(float result[4], int dir, int run, int current, int waypoint) {
        return takeStableHorizontalMeasurement(result, dir, run, current, waypoint);
    }
    bool take_measurement_avg_with_check(int waypoint, int dir);
};
METHODS
int main() {
    Calibration c;
    bool done = false;
    // 6 个快照各需 750 ms 连续稳定窗，每拍推进 100 ms。
    for (int step = 0; step < 100 && !done; ++step) {
        clockMs += 100;
        done = c.take_measurement_avg_with_check(0, UP);
    }
    assert(done);
    assert(c.measurementCriticalCounter == 0);
    assert(Maslow.stopCalls == 1);
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        assert(std::abs(c.calibration_data[0][arm] - 42.0f) < 1e-4);
        // 一次张紧（Phase1 四带 + Phase2 下带），六轮采样期间不再重新拉紧。
        assert(Maslow.axis[arm].calls <= 2);
    }
    assert(!c.stableSampling);
}
'''.replace('METHODS', methods)
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(harness, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++17', '-I', str(FIRMWARE), str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
