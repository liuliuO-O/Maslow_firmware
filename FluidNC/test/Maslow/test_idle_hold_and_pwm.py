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

    def test_run_at_pwm_scales_to_floor_minimum_drive(self):
        methods = production_methods('DCMotor.cpp', ('void DCMotor::runAtPWM(',), 'DCMotor')
        self.compile_and_run(r'''
#include <algorithm>
#include <cassert>
#include <cstdint>
enum direction { BACKWARD, FORWARD };
static int lastChannel1 = 0, lastChannel2 = 0;
long map(long x, long a, long b, long c, long d) { return c + (x - a) * (d - c) / (b - a); }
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
''' + methods + r'''
};
int effectiveDuty() {
    if (lastChannel1 == 0 && lastChannel2 == 0) return 0;
    return 1023 - std::min(lastChannel1, lastChannel2);
}
int main() {
    DCMotor m;
    // 官方映射：0 映射到 floor 最小驱动 75，保证零误差时齿轮箱仍咬合、带子有基础张力
    m.runAtPWM(0, 75);
    assert(effectiveDuty() == 75 && m.dir == FORWARD);
    m.runAtPWM(1, 75);
    assert(effectiveDuty() == 75 && m.dir == FORWARD);
    m.runAtPWM(75, 75);
    assert(effectiveDuty() == 144 && m.dir == FORWARD);
    m.runAtPWM(1023, 75);
    assert(effectiveDuty() == 1023 && m.dir == FORWARD);
    m.runAtPWM(-300, 75);
    assert(effectiveDuty() == 353 && m.dir == BACKWARD);
    m.runAtPWM(-1, 75);
    assert(effectiveDuty() == 75 && m.dir == BACKWARD);
    // 自定义 floor 生效
    m.runAtPWM(512, 50);
    assert(effectiveDuty() >= 50 && m.dir == FORWARD);
}
''')


    def test_run_at_pwm_ramp_is_continuous_through_zero(self):
        methods = production_methods('DCMotor.cpp', ('void DCMotor::runAtPWMRamp(',), 'DCMotor')
        self.compile_and_run(r'''
#include <algorithm>
#include <cassert>
#include <cstdint>
enum direction { BACKWARD, FORWARD };
class DCMotor {
public:
    int _maxSpeed = 700;
    int dir = -1;
    int sent = -1;
    void runAtSpeed(uint8_t direction, uint16_t speed) {
        dir = direction;
        sent = speed;
    }
''' + methods + r'''
};
int main() {
    DCMotor m;
    // 零点连续：0 -> 0、floor -> floor，不再有 0 -> +floor 的阶跃
    m.runAtPWMRamp(0, 75);
    assert(m.sent == 0 && m.dir == FORWARD);
    m.runAtPWMRamp(30, 75);
    assert(m.sent == 30 && m.dir == FORWARD);
    m.runAtPWMRamp(75, 75);
    assert(m.sent == 75 && m.dir == FORWARD);
    m.runAtPWMRamp(-40, 75);
    assert(m.sent == 40 && m.dir == BACKWARD);
    // 超过 floor 后线性接回上限：1023 -> _maxSpeed，中间点按比例
    m.runAtPWMRamp(1023, 75);
    assert(m.sent == 700 && m.dir == FORWARD);
    m.runAtPWMRamp(600, 75);
    assert(m.sent == 421);
    m.runAtPWMRamp(-300, 75);
    assert(m.sent == 223 && m.dir == BACKWARD);
}
''')


if __name__ == '__main__':
    unittest.main()
