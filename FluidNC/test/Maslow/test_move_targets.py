"""验证官方 v1.26 转点使用理论带长、解带方向及到点交接。"""
from test_spider_v2_feedback import production_methods
from pathlib import Path
from host_compiler import compiler_command, executable
import subprocess
import tempfile
import unittest


class MoveTargetsTest(unittest.TestCase):
    def test_official_move_uses_kinematic_targets(self):
        methods = production_methods('Calibration.cpp', (
            'bool Calibration::move_with_slack(', 'int Calibration::get_direction(',
        ))
        harness = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
using std::abs;
enum { _TL, _TR, _BL, _BR, ARM_COUNT };
#define UP 1
#define DOWN 2
#define LEFT 3
#define RIGHT 4
#define HORIZONTAL 0
#define VERTICAL 1
uint32_t clockMs = 1000;
uint32_t millis() { return clockMs; }
void serviceCalibrationWatchdogs(bool) {}
#define diagnosticStage(x) ((void)0)
struct Kinematics {
    double computeTL(double x, double, double) { return 500 + x; }
    double computeTR(double x, double, double) { return 300 - x; }
    double computeBL(double x, double, double) { return 400 + 0.5 * x; }
    double computeBR(double x, double, double) { return 350 - 0.5 * x; }
} kin;
Kinematics* getKinematics() { return &kin; }
struct Axis {
    double position = 0, target = -999;
    int decompress = 0, complyCalls = 0, pid = 0, stops = 0, resets = 0;
    void decompressBelt() { ++decompress; }
    void comply() { ++complyCalls; }
    void recomputePID() { ++pid; }
    void stop() { ++stops; }
    void reset() { ++resets; }
    double getPosition() const { return position; }
    double getTarget() const { return target; }
    void setTarget(double v) { target = v; }
};
struct Machine {
    Axis axis[ARM_COUNT];
    double tx = 0, ty = 0;
    int stopMotorCalls = 0;
    void setTargets(double x, double y, double) {
        tx = x; ty = y;
        axis[_TL].target = kin.computeTL(x, y, 0);
        axis[_TR].target = kin.computeTR(x, y, 0);
        axis[_BL].target = kin.computeBL(x, y, 0);
        axis[_BR].target = kin.computeBR(x, y, 0);
    }
    double getTargetX() const { return tx; }
    double getTargetY() const { return ty; }
    void stopMotors() { ++stopMotorCalls; }
} Maslow;
class Calibration {
public:
    int orientation = HORIZONTAL;
    int waypoint = 0;
    int recomputePoints[10] = { 5, 10 };
    bool moveDecompress = true;
    unsigned long moveStabilizeTimer = 0;
    bool move_with_slack(double fromX, double fromY, double toX, double toY);
    int get_direction(double x, double y, double targetX, double targetY);
};
METHODS
int main() {
    Calibration c;
    // 起始实测带长与运动学理论值明显不一致（前六点拟合前的典型情况）。
    Maslow.axis[_TL].position = 610;
    Maslow.axis[_TR].position = 180;
    Maslow.axis[_BL].position = 380;
    Maslow.axis[_BR].position = 290;
    clockMs = 1000;
    assert(!c.move_with_slack(0, 0, 100, 0));  // 进入解带阶段
    // 官方起点使用理论带长，即使当前实测带长与其不同。
    assert(std::fabs(Maslow.axis[_TL].getTarget() - 500) < 1e-6);
    assert(std::fabs(Maslow.axis[_TR].getTarget() - 300) < 1e-6);
    assert(std::fabs(Maslow.axis[_BL].getTarget() - 400) < 1e-6);
    assert(std::fabs(Maslow.axis[_BR].getTarget() - 350) < 1e-6);
    // 规划方向 0→100：TL/BL 需变长、TR/BR 需变短。
    assert(Maslow.axis[_TL].decompress == 1 && Maslow.axis[_BL].decompress == 1);
    assert(Maslow.axis[_TR].decompress == 0 && Maslow.axis[_BR].decompress == 0);

    // 解带期间目标保持不动。
    clockMs = 1500;
    assert(!c.move_with_slack(0, 0, 100, 0));
    assert(std::fabs(Maslow.axis[_TL].getTarget() - 500) < 1e-6);
    assert(std::fabs(Maslow.axis[_TR].getTarget() - 300) < 1e-6);

    // 解带结束后，按官方0.09 mm步长推进理论目标。
    clockMs = 1800;
    assert(!c.move_with_slack(0, 0, 100, 0));
    assert(Maslow.axis[_TL].getTarget() > 500 && Maslow.axis[_TL].getTarget() < 500.2);
    assert(Maslow.axis[_TR].getTarget() < 300 && Maslow.axis[_TR].getTarget() > 299.8);
    assert(Maslow.axis[_BL].getTarget() > 400 && Maslow.axis[_BL].getTarget() < 400.1);
    assert(Maslow.axis[_BR].getTarget() < 350 && Maslow.axis[_BR].getTarget() > 349.9);
    // 变长轴 comply，变短轴 recomputePID（TR 不应被当成放带轴驱动）。
    assert(Maslow.axis[_TL].complyCalls == 1 && Maslow.axis[_TR].pid == 1);
    assert(Maslow.axis[_TR].complyCalls == 0);

    // 连续步进到终点：目标仍保持连续，不出现反向跳变。
    double prevTL = Maslow.axis[_TL].getTarget();
    double prevTR = Maslow.axis[_TR].getTarget();
    bool finished = false;
    for (int i = 0; i < 1400 && !finished; ++i) {
        // 模拟带长跟随目标运动。
        for (int arm = 0; arm < ARM_COUNT; ++arm) Maslow.axis[arm].position = Maslow.axis[arm].getTarget();
        clockMs += 2;
        finished = c.move_with_slack(0, 0, 100, 0);
        if (!finished && Maslow.axis[_TL].getTarget() > 0 && Maslow.axis[_TR].getTarget() > 0) {
            assert(Maslow.axis[_TL].getTarget() >= prevTL - 1e-9);
            assert(Maslow.axis[_TR].getTarget() <= prevTR + 1e-9);
            prevTL = Maslow.axis[_TL].getTarget();
            prevTR = Maslow.axis[_TR].getTarget();
        }
    }
    // 到达后经过 30ms 稳定返回 true，并把目标设为当前位置。
    assert(finished);
    for (int arm = 0; arm < ARM_COUNT; ++arm) {
        assert(std::fabs(Maslow.axis[arm].getTarget() - Maslow.axis[arm].position) < 1e-6);
    }

    // 下一次移动仍以理论起点为准，实测偏移不参与目标计算。
    Maslow.axis[_TL].position = 55;
    Maslow.axis[_TR].position = 44;
    Maslow.axis[_BL].position = 33;
    Maslow.axis[_BR].position = 22;
    for (int arm = 0; arm < ARM_COUNT; ++arm) {
        Maslow.axis[arm].decompress = Maslow.axis[arm].complyCalls = Maslow.axis[arm].pid = 0;
    }
    clockMs = 5000;
    assert(!c.move_with_slack(100, 0, 0, 0));
    assert(std::fabs(Maslow.axis[_TL].getTarget() - 600) < 1e-6);
    assert(std::fabs(Maslow.axis[_TR].getTarget() - 200) < 1e-6);
    assert(std::fabs(Maslow.axis[_BL].getTarget() - 450) < 1e-6);
    assert(std::fabs(Maslow.axis[_BR].getTarget() - 300) < 1e-6);
    // 反向移动 100→0：TL/BL 变短、TR/BR 变长，解带轴应反过来。
    assert(Maslow.axis[_TL].decompress == 0 && Maslow.axis[_BL].decompress == 0);
    assert(Maslow.axis[_TR].decompress == 1 && Maslow.axis[_BR].decompress == 1);
}
'''.replace('METHODS', methods)
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(harness, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++11', str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
