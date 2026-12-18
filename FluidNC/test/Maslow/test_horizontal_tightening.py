"""验证水平找锚点的张紧顺序、位置保持及稳定采样。"""
from pathlib import Path
from host_compiler import compiler_command, executable
import subprocess
import tempfile
import unittest


class HorizontalTighteningTest(unittest.TestCase):
    def test_tension_and_stable_sampling(self):
        root = Path(__file__).resolve().parents[2]
        source = (root / 'src/Maslow/Calibration.cpp').read_text(encoding='utf-8-sig')
        header = (root / 'src/Maslow/Calibration.h').read_text(encoding='utf-8-sig')
        start = source.index('            bool* tight                     = horizontalTight;')
        end = source.index('            // Once both bottom belts are tight, take the measurement', start)
        block = source[start:end]
        methods = source[source.index('bool Calibration::horizontalHoldConflict()'):
                         source.index('/**\n * Takes one measurement')]
        fields = header[header.index('    bool horizontalTight['):
                        header.index('    //Variables used for retracting state')]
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
constexpr int CALIBRATION_IN_PROGRESS = 7;
int tick;
uint32_t clockMs;
uint32_t millis() { return clockMs; }
struct Axis {
    int finish = 0, calls = 0, stops = 0, pwm = 0, pidCalls = 0, resets = 0;
    double target = -1, position = 42;
    bool fresh = true;
    bool pull_tight(int) {
        ++calls;
        pwm = -500;
        if (tick >= finish) { stop(); return true; }
        return false;
    }
    void stop() { ++stops; pwm = 0; }
    void reset() {}
    void resetPID() { ++resets; }
    void recomputePID() { ++pidCalls; }
    double getPosition() { return position; }
    double getTarget() { return target; }
    double getMotorPower() { return pwm; }
    void setTarget(double p) { target = p; }
    bool encoderFeedbackFresh(uint32_t) { return fresh; }
};
struct { Axis axis[4]; int x = 1; } Maslow;
void diagnosticStage(const char*) {}
class Calibration {
public:
    int currentState = CALIBRATION_IN_PROGRESS;
    unsigned diagnosticTightMask = 0;
FIELDS
    bool step(int current, int waypoint) {
BLOCK
        return true;
    }
};
METHODS
void resetAxes() {
    for (auto& axis : Maslow.axis) axis = Axis{};
    tick = 0;
    clockMs = 100;
}
void testOrder() {
    std::array<int,4> order = {0,1,2,3};
    do {
        resetAxes();
        Calibration c;
        for (int i=0;i<4;++i) Maslow.axis[order[i]].finish=i;
        for (tick=0;tick<4;++tick) {
            assert(!c.step(900, 0));
            for (int i=0;i<4;++i) {
                auto& axis=Maslow.axis[i];
                assert(axis.calls == std::min(tick, axis.finish)+1);
                assert(axis.pidCalls == std::max(0, tick-axis.finish));
            }
            assert(c.horizontalInitialTensionComplete == (tick==3));
        }
        assert(c.horizontalTight[_TL] && c.horizontalTight[_TR]);
        assert(!c.horizontalTight[_BL] && !c.horizontalTight[_BR]);
        assert(Maslow.axis[_BL].pwm==0 && Maslow.axis[_BR].pwm==0);
        for (auto& axis : Maslow.axis) assert(axis.target==42);
    } while(std::next_permutation(order.begin(),order.end()));
}
void testSequential(int x) {
    resetAxes();
    Calibration c;
    Maslow.x = x;
    assert(!c.step(900, 0));
    const int first = x < 0 ? _BL : _BR;
    const int second = x < 0 ? _BR : _BL;
    Maslow.axis[first].finish = 1;
    Maslow.axis[second].finish = 3;
    tick=1;
    assert(!c.step(900, 0));
    assert(c.horizontalTight[first] && !c.horizontalTight[second]);
    const int firstCalls=Maslow.axis[first].calls;
    const int firstPid=Maslow.axis[first].pidCalls;
    tick=2;
    assert(!c.step(900, 0));
    assert(Maslow.axis[first].calls==firstCalls);
    assert(Maslow.axis[first].pidCalls==firstPid+1);
    tick=3;
    assert(!c.step(900, 0));
    assert(c.horizontalTight[second]);
    for (int sample=0;sample<2;++sample) {
        for (int t=0;t<=750;t+=50) {
            assert(c.step(900, 0)==(t==750));
            clockMs+=50;
        }
        assert(Maslow.axis[first].calls==firstCalls);
        assert(Maslow.axis[first].target==42 && Maslow.axis[second].target==42);
    }
    assert(!c.step(900, 1)); // 新点重新张紧
    assert(c.horizontalSampleWaypoint == 1);
    assert(Maslow.axis[first].calls==firstCalls+1);
}
void testStability() {
    resetAxes();
    Calibration c;
    for (auto& axis : Maslow.axis) axis.target=42;
    c.horizontalSampleStarted=clockMs;
    assert(!c.horizontalSampleStable());
    clockMs+=50;
    Maslow.axis[_BR].position=42.6;
    assert(!c.horizontalSampleStable()); // 超过波动范围，重新计时
    assert(c.horizontalStableSince==clockMs);
    clockMs+=101;
    assert(!c.horizontalSampleStable()); // 采样间隔过大，重新计时
    assert(c.horizontalStableSince==clockMs);
    Maslow.axis[_TR].fresh=false;
    clockMs+=50;
    assert(!c.horizontalSampleStable() && !c.horizontalStableActive);
    clockMs=c.horizontalSampleStarted+8000;
    assert(!c.horizontalSampleStable() && c.horizontalMeasurementFault);
    for (auto& axis : Maslow.axis) assert(axis.stops==1);
}
void testConflict() {
    resetAxes();
    Calibration c;
    c.horizontalTight[_BR]=true;
    Maslow.axis[_BR].target=10;
    Maslow.axis[_BR].pwm=-1023;
    assert(!c.horizontalHoldConflict());
    clockMs+=1499;
    assert(!c.horizontalHoldConflict());
    ++clockMs;
    assert(c.horizontalHoldConflict() && c.horizontalMeasurementFault);
    for (auto& axis : Maslow.axis) assert(axis.pwm==0 && axis.stops==1);
}
int main() {
    testOrder();
    testSequential(-1);
    testSequential(1);
    testStability();
    testConflict();
}
'''.replace('BLOCK', block).replace('FIELDS', fields).replace('METHODS', methods)
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(harness, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++11', str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
