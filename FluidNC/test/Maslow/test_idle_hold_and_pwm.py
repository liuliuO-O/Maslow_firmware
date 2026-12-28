"""测试空闲柔性保力与 PID 输出过零平滑。"""
from pathlib import Path
import subprocess
import tempfile
import unittest

from host_compiler import compiler_command, executable


FIRMWARE = Path(__file__).resolve().parents[2] / 'src/Maslow'


def extract(source, signature):
    start = source.index(signature)
    opening = source.index('{', start)
    depth = 1
    for index in range(opening + 1, len(source)):
        if source[index] == '{':
            depth += 1
        elif source[index] == '}':
            depth -= 1
            if depth == 0:
                return source[start:index + 1]
    raise ValueError(signature)


def production_methods(file, signatures, class_name):
    source = (FIRMWARE / file).read_text(encoding='utf-8-sig')
    return '\n'.join(extract(source, signature).replace(class_name + '::', '')
                     for signature in signatures)


class IdleHoldAndPwmTest(unittest.TestCase):
    def compile_and_run(self, source):
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(source, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++17', '-I', str(FIRMWARE), str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)

    def test_run_at_pwm_is_linear_without_minimum_drive_jump(self):
        methods = production_methods('DCMotor.cpp', ('void DCMotor::runAtPWM(',), 'DCMotor')
        self.compile_and_run(r'''
#include <algorithm>
#include <cassert>
#include <cstdint>
enum direction { BACKWARD, FORWARD };
static int lastChannel1 = 0, lastChannel2 = 0;
class DCMotor {
public:
    int _maxSpeed = 1023;
    int dir = -1;
    void ledcWriteStub(int ch, int v) {
        if (ch == 0) lastChannel1 = v; else lastChannel2 = v;
    }
    void runAtSpeed(uint8_t direction, uint16_t speed) {
        dir = direction;
        if (direction == 0) {
            ledcWriteStub(0, _maxSpeed);
            ledcWriteStub(1, _maxSpeed - speed);
        } else {
            ledcWriteStub(1, _maxSpeed);
            ledcWriteStub(0, _maxSpeed - speed);
        }
    }
    void stop() { lastChannel1 = 0; lastChannel2 = 0; dir = -1; }
''' + methods + r'''
};
int effectiveDuty() {
    if (lastChannel1 == 0 && lastChannel2 == 0) return 0;
    return 1023 - std::min(lastChannel1, lastChannel2);
}
int main() {
    DCMotor m;
    m.runAtPWM(0);
    assert(effectiveDuty() == 0 && m.dir == -1);
    m.runAtPWM(1);
    assert(effectiveDuty() == 1 && m.dir == FORWARD);
    m.runAtPWM(75);
    assert(effectiveDuty() == 75 && m.dir == FORWARD);
    m.runAtPWM(1023);
    assert(effectiveDuty() == 1023 && m.dir == FORWARD);
    m.runAtPWM(-300);
    assert(effectiveDuty() == 300 && m.dir == BACKWARD);
    // 过零邻域输出连续，不再有 75 占空比的硬跳变
    m.runAtPWM(-1);
    assert(effectiveDuty() == 1 && m.dir == BACKWARD);
    m.runAtPWM(1);
    assert(effectiveDuty() == 1 && m.dir == FORWARD);
}
''')

    def test_idle_hold_uses_current_position_with_preload_and_resets_on_stop(self):
        methods = production_methods('MotorUnit.cpp', (
            'void MotorUnit::resetIdleHold(',
            'bool MotorUnit::holdIdleReference(',
            'void MotorUnit::stop(',
        ), 'MotorUnit')
        self.compile_and_run(r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include "CalibrationSamplingHold.h"
enum direction { BACKWARD, FORWARD };
#define millis() fakeMillis
static uint32_t fakeMillis = 1000;
class DCMotor {
public:
    int dir = -1, duty = 0, stops = 0;
    void runAtSpeed(uint8_t direction, uint16_t speed) { dir = direction; duty = speed; }
    void stop() { ++stops; dir = -1; duty = 0; }
};
class MotorUnit {
public:
    DCMotor motor;
    double position = 500.0;
    double setpoint = 999.0;
    double _commandPWM = 0;
    uint16_t calibrationHoldPwm = 0;
    bool calibrationRampActive = false;
    bool feedbackFresh = true;
    struct MiniPID { int resets = 0; void reset() { ++resets; } } positionPID;
    MaslowCalibrationSamplingHold::Controller samplingHold;
    MaslowCalibrationSamplingHold::Controller idleHoldController{180.0};
    bool idleHoldActive = false;
    double getPosition() { return position; }
    bool encoderFeedbackFresh(uint32_t) { return feedbackFresh; }
''' + methods + r'''
};
int main() {
    MotorUnit u;
    // 首次进入以当前实测位置为参考，不沿用旧目标 999，也不会猛拉
    assert(u.holdIdleReference(1000));
    assert(std::abs(u.setpoint - 500.0) < 1e-9);
    assert(u.positionPID.resets == 1);
    assert(u._commandPWM <= -50 && u._commandPWM >= -70);
    assert(u.motor.dir == BACKWARD);
    const double base = u._commandPWM;

    // 静止时保持恒定微收带偏置，不衰减到 0（否则又变成高阻滑行）
    fakeMillis += 50;
    assert(u.holdIdleReference(fakeMillis));
    assert(std::abs(u._commandPWM - base) < 1e-6);

    // 带子松掉（pos 增大）时加大收带力矩纠偏
    u.position = 501.0;
    fakeMillis += 50;
    assert(u.holdIdleReference(fakeMillis));
    assert(u._commandPWM < base && u.motor.dir == BACKWARD);

    // 带子被过度收进（pos 减小）时放带抵消偏置；保持环有斜率限制，需数拍收敛
    u.position = 499.0;
    for (int i = 0; i < 3; ++i) {
        fakeMillis += 50;
        assert(u.holdIdleReference(fakeMillis));
    }
    assert(u._commandPWM > base);
    assert(u.motor.dir == FORWARD);

    // 编码器失效时立即停带
    u.feedbackFresh = false;
    assert(!u.holdIdleReference(fakeMillis));
    assert(!u.idleHoldActive && u.motor.stops == 1 && u._commandPWM == 0);

    // stop() 统一清除保持状态
    u.feedbackFresh = true;
    assert(u.holdIdleReference(fakeMillis + 50));
    assert(u.idleHoldActive);
    u.stop();
    assert(!u.idleHoldActive && u.motor.stops == 2 && u._commandPWM == 0);
}
''')


if __name__ == '__main__':
    unittest.main()
