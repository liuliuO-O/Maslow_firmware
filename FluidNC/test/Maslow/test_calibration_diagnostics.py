"""测试实际校准诊断方法是否只记录信息。"""
from pathlib import Path
from host_compiler import compiler_command, executable
import subprocess
import tempfile
import unittest


class CalibrationDiagnosticsTest(unittest.TestCase):
    def test_motion_summary_tracks_axes_without_changing_commands(self):
        root = Path(__file__).resolve().parents[2] / 'src/Maslow'
        source = (root / 'Maslow.cpp').read_text(encoding='utf-8-sig')
        methods = source[source.index('void Maslow_::recordJogCommand('):source.index('void Maslow_::recomputePID()')]
        kinematics = (root.parent / 'Kinematics/MaslowKinematics.cpp').read_text(encoding='utf-8-sig')
        limits = kinematics[kinematics.index('// Apply work area constraints to the target position'):
                            kinematics.index('// Calculate cartesian distance of the move')]
        harness = r'''
#include "MotionDiagnostics.h"
#include <cassert>
#include <sstream>
#include <string>
uint32_t now = UINT32_MAX - 2;
uint32_t millis() { return now; }
std::ostringstream logs;
#define log_info(message) logs << message << '\n'
enum { X_AXIS, Y_AXIS };
#define log_error(msg) ((void)0)
bool inRange=true;
bool reachable(const float*, const float*) {return inRange;}
struct Motor {
    double pos = 20, target = 21, pwm = -1023;
    double getPosition() const { return pos; }
    double getTarget() const { return target; }
    double getMotorPower() const { return pwm; }
    double getBeltSpeed() const { return 2; }
    double getMotorCurrent() const { return 300; }
    uint32_t getEncoderReadFailures() const { return 1; }
    bool encoderFeedbackFresh(uint32_t) const { return true; }
};
struct Maslow_ {
    Motor axis[ARM_COUNT];
    MotionDiagnostics motionDiagnostics;
    JogHistory jogHistory, pendingJog;
    struct { int currentState = READY_TO_CUT; } calibration;
    float jogRequestedX = 300, jogRequestedY = 0, workAreaX = 500, workAreaY = 300;
    float workAreaCenterOffsetX = 0, workAreaCenterOffsetY = 0;
    uint32_t jogCommandId = 0;
    bool jogCancelled = false;
    void recordJogCommand(const float*, const float*, float);
    void recordJogEvent(uint32_t);
    JogHistory::Frame jogFrame(uint32_t);
    void printJogFrame();
    void recordMotion(MotionDiagnostics::Mode, int, unsigned);
    void finishMotion(bool stopped = false);
};
METHODS
int main() {
    using Mode = MotionDiagnostics::Mode;
    Maslow_ m;
    float start[] = {0, 0, 0}, target[] = {300, 0, 0};
    const auto plan = [&](bool _isSegmenting, bool jog) {
        auto& Maslow = m;
        struct { bool is_jog; float feed_rate; bool beltTravelRejected; } data{jog, 500, false};
        auto* pl_data = &data;
        auto* position = start;
        LIMITS
        return true;
    };
    plan(false, true);
    plan(true, true);
    plan(false, false);
    assert(m.jogCommandId == 1 && target[0] == 250);
    target[0]=300;
    assert(!plan(false, false) && target[0]==300);
    target[0]=200;
    inRange=false;
    assert(!plan(false, false));
    inRange=true;
    target[2]=NAN;
    assert(!plan(false, false));
    target[2]=0;
    target[0]=250;
    assert(logs.str().find("requested=300/0 limited=250/0 clipped=1 feed=500") != std::string::npos);
    logs.str("");
    m.recordMotion(Mode::Jog, -1, 15);
    now += 4;
    m.recordMotion(Mode::Jog, -1, 15);
    assert(m.motionDiagnostics.samples == 1);
    now += 1;
    m.axis[_BL].target = 24;
    m.axis[_BL].pwm = 0;
    m.recordMotion(Mode::Jog, -1, 15);
    now += 10;
    m.axis[_BL].pwm = 120;
    m.recordMotion(Mode::Jog, -1, 15);
    assert(logs.str().empty());
    const auto& a = m.motionDiagnostics.axes[_BL];
    assert(a.peakError == 4 && a.peakErrorMs == 5 && a.peakStep == 3);
    assert(a.saturatedMs == 5 && a.reversals == 1 && a.peakPWM == 1023);
    assert(a.loadedFlips == 1 && a.atLimitMs == 5);
    MotionDiagnostics::Axis sample;
    sample.sample(0,0,-800,0,0,true);
    sample.sample(0,0,10,10,10,true);
    assert(sample.atLimitMs==10 && sample.reversals==1 && !sample.loadedFlips);
    m.finishMotion();
    assert(m.axis[_BL].pwm == 120 && m.axis[_BL].target == 24 && m.axis[_BL].pos == 20);
    const auto summary = logs.str();
    assert(summary.find("mode=jog wp=-1 axis=BL ms=15 n=3") != std::string::npos);
    m.finishMotion();
    assert(logs.str() == summary);
    m.printJogFrame();
    assert(logs.str().find("JOGTRACE phase=start ms=0 id=1 TL=21/20/-1023") != std::string::npos);
    m.printJogFrame();
    assert(logs.str().find("phase=end") == std::string::npos);
    now += 20;
    m.printJogFrame();
    assert(logs.str().find("phase=end ms=15") != std::string::npos);
    now += 20;
    m.printJogFrame();
    assert(logs.str().find("phase=stop") == std::string::npos);
    logs.str("");
    m.recordMotion(Mode::Move, 14, 15);
    now += 200;
    m.recordMotion(Mode::Move, 14, 15);
    assert(m.motionDiagnostics.axes[_TL].saturatedMs == 0);
    m.finishMotion();
    assert(logs.str().find("mode=move wp=14") != std::string::npos);
    logs.str("");
    m.recordMotion(Mode::Hold, 14, 12);
    m.finishMotion();
    assert(logs.str().find("mode=hold wp=14 axis=BL") != std::string::npos);
    assert(logs.str().find("axis=BR") != std::string::npos);
    assert(logs.str().find("axis=TL") == std::string::npos);
    assert(logs.str().find("axis=TR") == std::string::npos);

    // Long jog: keep a chronological rolling tail and the last sub-interval frame.
    logs.str("");
    m.recordJogCommand(start, target, 500);
    logs.str("");
    for (auto& axis : m.axis) axis.pwm = 0;
    for (int i = 0; i <= 20; ++i) {
        m.axis[_TR].target = m.axis[_TR].pos = i;
        if (i == 10) m.axis[_BL].target = 30;
        m.recordMotion(Mode::Jog, -1, 15);
        now += 50;
    }
    now -= 48;
    m.axis[_TR].pwm = -700;
    m.recordMotion(Mode::Jog, -1, 15);
    assert(logs.str().empty());
    ++now;
    for (auto& axis : m.axis) axis.pwm = 0;
    m.jogCancelled = true;
    m.finishMotion(true);
    for (int i = 0; i < 30; ++i) {
        if (i == 10) m.axis[_TR].pos = 21;
        m.printJogFrame();
        now += 20;
    }
    const auto history = logs.str();
    assert(history.find("JOGEVENT id=2 ms=250 trigger_ms=500 axis=BL reason=error") != std::string::npos);
    assert(history.find("JOGEVENT id=2 ms=750 ") != std::string::npos);
    assert(history.find("JOGEVENT id=2 ms=800 ") == std::string::npos);
    assert(history.find("reason=cancel") != std::string::npos);
    assert(history.find("settled=1 settled_ms=1203 drift=0/1/0/0 pos=20/21/20/20") != std::string::npos);
    assert(history.find("phase=start ms=250 ") != std::string::npos);
    assert(history.find("phase=end ms=700 ") == std::string::npos);
    assert(history.find("phase=end ms=750 ") < history.find("phase=end ms=1000 "));
    assert(history.find("phase=end ms=1002 ") < history.find("phase=stop ms=1003 "));
    assert(history.find("TR=20/20/-700") != std::string::npos);
    assert(history.find("TR=20/20/0") != std::string::npos);
    assert(!m.pendingJog.count);
    JogHistory::Event event;
    JogHistory::Frame frame{};
    frame.pwm[_BL] = -1000;
    event.wantsFrame(frame);
    frame.elapsed = 99;
    event.wantsFrame(frame);
    assert(!event.reason);
    frame.elapsed = 100;
    event.wantsFrame(frame);
    assert(event.reason && event.axis == _BL && event.trigger == 100);
}
'''.replace('METHODS', methods).replace('LIMITS', limits)
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(harness, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++11', '-I', str(root), str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)

    def test_logging_does_not_control_motion(self):
        root = Path(__file__).resolve().parents[2]
        source = (root / 'src/Maslow/Calibration.cpp').read_text(encoding='utf-8-sig')
        methods = source[source.index('void Calibration::diagnosticStage('):
                         source.index('// -Maslow homing loop.')]
        header = (root / 'src/Maslow/Calibration.h').read_text(encoding='utf-8-sig')
        fields = header[header.index('    void diagnosticStage('):
                        header.index('    //Variables used for retracting state')]
        harness = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
#include <sstream>
#include "CalibrationSamplingHold.h"
std::string lastLog;
#define log_info(...) do { std::ostringstream line; line << __VA_ARGS__; lastLog = line.str(); } while (0)
#define log_error(...) ((void)0)
constexpr int ARM_COUNT = 4, CALIBRATION_IN_PROGRESS = 7, HORIZONTAL = 0;
enum { _TL, _TR, _BL, _BR };
unsigned long clockMs = 0;
unsigned long millis() { return clockMs; }
struct Axis {
    double position = 0;
    double getPosition() { return position; }
    double getTarget() { return 0; }
    double getMotorPower() { return 0; }
    double getMotorCurrent() { return 123; }
    unsigned getEncoderReadFailures() { return 0; }
};
// 模拟对象不提供停止或报警接口，仅允许诊断读取。
struct Machine { Axis axis[4]; } Maslow;
class Calibration {
public:
    bool calibrationInProgress = true;
    int currentState = CALIBRATION_IN_PROGRESS, waypoint = 0, orientation = HORIZONTAL;
    bool overridesCleared = false;
    void clearMotorOverrides() { overridesCleared = true; }
FIELDS
};
METHODS
int main() {
    Calibration c;
    c.diagnosticUpdate();
    c.diagnosticStage("return");
    for (auto t : {10000UL, 20000UL, 30000UL, 90000UL, 180000UL}) {
        clockMs = t;
        c.diagnosticUpdate();
        c.diagnosticStage("return");
        assert(c.calibrationInProgress);
        assert(c.currentState == CALIBRATION_IN_PROGRESS);
        assert(c.waypoint == 0);
        assert(c.diagnosticPhaseStart == 0); // 同阶段保持计时起点。
    }
    c.waypoint = 1;
    c.diagnosticUpdate();
    c.diagnosticStage("return");
    assert(c.diagnosticPhaseStart == clockMs);
    auto lastLogTime = c.diagnosticLastLog;
    clockMs += 2999;
    c.diagnosticUpdate();
    assert(c.diagnosticLastLog == lastLogTime);
    clockMs += 1;
    c.diagnosticUpdate();
    assert(c.diagnosticLastLog == clockMs);
    c.diagnosticStage("move");
    assert(lastLog.find("event=start") != std::string::npos);
    Maslow.axis[_BL].position = 12.5;
    clockMs += 3000;
    c.diagnosticUpdate();
    assert(lastLog.find("BL=12.5,123") != std::string::npos);
    c.diagnosticBeltChange("arrival");
    assert(lastLog.find("event=arrival") != std::string::npos);
    c.diagnosticStage("horizontal_initial_tighten");
    assert(lastLog.find("BL=0,123") != std::string::npos);
    Maslow.axis[_BL].position = 10;
    c.diagnosticBeltChange("periodic");
    assert(lastLog.find("BL=-2.5,123") != std::string::npos);
    c.diagnosticStage("horizontal_hold");
    Calibration idle;
    idle.calibrationInProgress = false;
    idle.diagnosticUpdate();
    idle.diagnosticStage("unused");
    assert(idle.diagnosticPhase == nullptr);
    assert(idle.diagnosticLastLog == 0);
}

'''.replace('FIELDS', fields).replace('METHODS', methods)
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(harness)
            subprocess.run(compiler_command() + ['-std=c++11', '-I', str(root / 'src/Maslow'), str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
