"""测试实际校准诊断方法是否只记录信息。"""
from pathlib import Path
from host_compiler import compiler_command, executable
import subprocess
import tempfile
import unittest


class CalibrationDiagnosticsTest(unittest.TestCase):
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
#define log_info(...) ((void)0)
#define log_error(...) ((void)0)
constexpr int ARM_COUNT = 4, CALIBRATION_IN_PROGRESS = 7, TAKING_SLACK = 8, UNKNOWN = 0;
unsigned long clockMs = 0;
unsigned long millis() { return clockMs; }
struct Axis {};
// 模拟对象不提供停止或报警接口，仅允许诊断读取。
struct Machine { Axis axis[4]; } Maslow;
class Calibration {
public:
    bool calibrationInProgress = true;
    int currentState = CALIBRATION_IN_PROGRESS, waypoint = 0;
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
    auto lastLog = c.diagnosticLastLog;
    clockMs += 499;
    c.diagnosticUpdate();
    assert(c.diagnosticLastLog == lastLog);
    clockMs += 1;
    c.diagnosticUpdate();
    assert(c.diagnosticLastLog == clockMs);
    Calibration idle;
    idle.calibrationInProgress = false;
    idle.currentState = UNKNOWN;
    idle.diagnosticUpdate();
    idle.diagnosticStage("unused");
    assert(idle.diagnosticPhase == nullptr);
    assert(idle.diagnosticLastLog == 0);
    // Apply Tension 也启用诊断快照，便于核对锁定参考采样阶段的四轴状态。
    Calibration slack;
    slack.calibrationInProgress = false;
    slack.currentState = TAKING_SLACK;
    clockMs = 200000;
    slack.diagnosticUpdate();
    slack.diagnosticStage("horizontal_settle_fixed_reference");
    assert(slack.diagnosticPhase != nullptr);
}

'''.replace('FIELDS', fields).replace('METHODS', methods)
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(harness)
            subprocess.run(compiler_command() + ['-std=c++11', str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
