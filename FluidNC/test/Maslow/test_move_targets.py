"""验证水平转点相对目标、连续驱动、终点收尾及垂直原流程。"""
from test_spider_v2_feedback import production_methods
from pathlib import Path
from host_compiler import compiler_command, executable
import subprocess
import tempfile
import unittest


class MoveTargetsTest(unittest.TestCase):
    def test_horizontal_relative_move_and_vertical_official(self):
        methods = production_methods('Calibration.cpp', (
            'bool Calibration::move_with_slack(', 'int Calibration::get_direction(',
        ))
        harness = r'''
#include <cassert>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include "BeltMotionControl.h"
#include "CalibrationSamplingHold.h"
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
#define log_error(...) ((void)0)
#define diagnosticStage(x) ((void)0)
#define log_warn(x) ((void)0)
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
    double drive = 0, speed = 0;
    bool fresh = true;
    bool encoderFeedbackFresh(uint32_t) const { return fresh; }
    double getBeltSpeed() const { return speed; }
    int getDrivePWM() const { return int(drive); }
    void decompressBelt() { ++decompress; }
    void driveLinear(double pwm) { drive = pwm; }
    void comply() { ++complyCalls; }
    void recomputePID() { ++pid; }
    void stop() { ++stops; }
    void reset() { ++resets; }
    double getPosition() const { return position; }
    double getTarget() const { return target; }
    void setTarget(double v) { target = v; }
    double getMotorCurrent() const { return 50; }
    uint32_t getEncoderFeedbackAge(uint32_t) const {return 0;}
};
struct Machine {
    Axis axis[ARM_COUNT];
    Spider::Travel travel[ARM_COUNT];
    double tx = 0, ty = 0;
    int stopMotorCalls = 0;
    bool setTargets(double x, double y, double, bool = false) {
        tx = x; ty = y;
        axis[_TL].target = kin.computeTL(x, y, 0);
        axis[_TR].target = kin.computeTR(x, y, 0);
        axis[_BL].target = kin.computeBL(x, y, 0);
        axis[_BR].target = kin.computeBR(x, y, 0);
        return true;
    }
    double getTargetX() const { return tx; }
    double getTargetY() const { return ty; }
    void stopMotors() { ++stopMotorCalls; }
} Maslow;
class Calibration {
public:
    bool aborted = false;
    bool abortBeltOperation(const char*) { aborted = true; Maslow.stopMotors(); return true; }
    int orientation = HORIZONTAL;
    int waypoint = 1;
    int recomputePoints[10] = { 5, 10 };
    bool moveDecompress = true;
    double movePayoutOffset[ARM_COUNT] = {};
    BeltMotion::MoveAxis moveAxis[ARM_COUNT];
    MaslowCalibrationSamplingHold::Controller moveArrivalHold[ARM_COUNT];
    BeltMotion::Traverse traverse;
    uint32_t moveArrivalStart = 0;
    unsigned long moveStabilizeTimer = 0;
    int arrivals = 0;
    void diagnosticBeltChange(const char*) { ++arrivals; }
    bool move_with_slack(double fromX, double fromY, double toX, double toY);
    int get_direction(double x, double y, double targetX, double targetY);
};
METHODS
int main() {
    Calibration c;
    // 起始实测带长与理论值相差约百毫米：水平目标以实测起点建立相对偏移。
    Maslow.axis[_TL].position = 610;
    Maslow.axis[_TR].position = 180;
    Maslow.axis[_BL].position = 380;
    Maslow.axis[_BR].position = 290;
    clockMs = 1000;
    assert(!c.move_with_slack(0, 0, 100, 0));
    // 水平不再保留 750/50 ms 空等，也不在移动前主动放带。
    assert(Maslow.stopMotorCalls == 0);
    for (auto& axis : Maslow.axis) assert(axis.decompress == 0 && axis.complyCalls == 0 && axis.pid == 0);
    // 时间驱动，首帧没有虚构的位移。第二帧在实测起点上连续推进。
    assert(Maslow.tx == 0 && Maslow.axis[_TL].target == 610 && Maslow.axis[_TR].target == 180);
    clockMs += 10;
    assert(!c.move_with_slack(0, 0, 100, 0));
    assert(std::abs(Maslow.tx-.0045)<1e-6);
    assert(std::abs(Maslow.axis[_TL].target - (610+Maslow.tx))<1e-6);
    assert(std::abs(Maslow.axis[_BR].target - (290-.5*Maslow.tx))<1e-6);
    // 过零滞回抑制首个微小输出，连续推进后实际建立收带力。
    assert(Maslow.axis[_TL].drive == 0);
    for (int j=0; j<10; ++j) {
        clockMs+=10;
        for(auto& a: Maslow.axis) a.position=a.target;
        assert(!c.move_with_slack(0,0,100,0));
    }
    assert(Maslow.axis[_TR].drive<0);

    // 某轴明显滞后时目标仍连续推进，依靠控制器建立输出，不冻结在预载平衡点。
    double heldX = Maslow.tx;
    Maslow.axis[_TR].position = Maslow.axis[_TR].target + 2.0;
    clockMs += 2;
    assert(!c.move_with_slack(0, 0, 100, 0));
    assert(Maslow.tx > heldX && Maslow.tx < heldX + 0.1);
    Maslow.axis[_TR].position = Maslow.axis[_TR].target;

    // 目标持续推进到精确终点，过程单调，实际带速稳定后结束。
    double prevTL = Maslow.axis[_TL].getTarget();
    double prevTR = Maslow.axis[_TR].getTarget();
    bool finished = false;
    for (int i = 0; i < 4000 && !finished; ++i) {
        for (int arm = 0; arm < ARM_COUNT; ++arm) Maslow.axis[arm].position = Maslow.axis[arm].getTarget();
        clockMs += 2;
        finished = c.move_with_slack(0, 0, 100, 0);
        if (!finished) {
            assert(Maslow.axis[_TL].getTarget() >= prevTL - 1e-9);
            assert(Maslow.axis[_TR].getTarget() <= prevTR + 1e-9);
            prevTL = Maslow.axis[_TL].getTarget();
            prevTR = Maslow.axis[_TR].getTarget();
        }
    }
    assert(finished && c.arrivals == 1 && c.moveDecompress);
    assert(std::abs(Maslow.tx - 100) < 1e-9);
    for (int arm = 0; arm < ARM_COUNT; ++arm) {
        assert(std::fabs(Maslow.axis[arm].getTarget() - Maslow.axis[arm].position) < 1e-6);
        assert(Maslow.axis[arm].decompress == 0 && Maslow.axis[arm].pid == 0);
    }

    // 后续水平点（wp>5）同样从实测位置连续启动，不再等待 750+50 ms。
    Maslow.axis[_TL].position = 55;
    Maslow.axis[_TR].position = 44;
    Maslow.axis[_BL].position = 33;
    Maslow.axis[_BR].position = 22;
    c.waypoint = 6;
    clockMs = 5000;
    assert(!c.move_with_slack(100, 0, 0, 0));
    assert(Maslow.tx==100);
    clockMs += 10;
    assert(!c.move_with_slack(100,0,0,0));
    assert(Maslow.tx < 100 && Maslow.tx > 99.9);
    assert(std::abs(Maslow.axis[_TL].getTarget() - 54.9955) < 1e-3);
    assert(std::abs(Maslow.axis[_TR].getTarget() - 44.0045) < 1e-3);
    assert(Maslow.stopMotorCalls == 0);
    for (auto& axis : Maslow.axis) assert(axis.decompress == 0 && axis.pid == 0);

    // wp10 到点时四轴仍有误差。只捕获一次，接续原输出，等待时不追理论终点。
    Maslow = Machine{};
    Calibration capture;
    clockMs = 8000;
    for (auto& a : Maslow.axis) a.position = 500;
    assert(!capture.move_with_slack(0,0,1,0));
    for (int i=0; i<ARM_COUNT; ++i) {
        Maslow.axis[i].position = 504-i*2;
        Maslow.axis[i].drive = i==_TL ? -800 : 110;
    }
    Maslow.axis[_BR].speed = -8.671;
    for (int n=0; !capture.moveArrivalStart && n<100; ++n) {
        clockMs += 10;
        for (int i=0; i<ARM_COUNT; ++i) Maslow.axis[i].drive = i==_TL ? -800 : 110;
        assert(!capture.move_with_slack(0,0,1,0));
    }
    assert(capture.moveArrivalStart && !capture.moveStabilizeTimer);
    for (int i=0; i<ARM_COUNT; ++i) {
        assert(Maslow.axis[i].target == 504-i*2);
        assert(Maslow.axis[i].drive == (i==_TL ? -800 : 110));
    }
    Maslow.tx -= 1e-6;  // 模拟 setTargets 浮点舍入，不能覆盖保长目标。
    Maslow.axis[_BR].position += 1;
    clockMs += 10;
    assert(!capture.move_with_slack(0,0,1,0));
    assert(Maslow.axis[_BR].target == 498 && Maslow.axis[_BR].drive == 85);
    assert(Maslow.axis[_TL].drive == -775);
    Maslow.axis[_BR].speed = 0;
    for (int i=0; i<16; ++i) {
        clockMs += 10;
        assert(capture.move_with_slack(0,0,1,0) == (i==15));
    }
    assert(!capture.aborted && capture.arrivals==1 && Maslow.axis[_BR].target==498);

    // 155902、163349 日志的右上轴及放带限幅：静止满 150 ms 即可移交。
    for (int pwm : {-691, -800, 600}) {
        Maslow = Machine{};
        Calibration arrival;
        for (auto& a : Maslow.axis) a.position = 100;
        clockMs = 9000;
        assert(!arrival.move_with_slack(0,0,0,0));
        auto& tr = Maslow.axis[_TR];
        tr.position = tr.target + (pwm == -691 ? 3.272 : (pwm == -800 ? 4.183 : -4.183));
        tr.drive = pwm;
        clockMs += 75;
        assert(!arrival.move_with_slack(0,0,0,0));
        clockMs += 74;
        assert(!arrival.move_with_slack(0,0,0,0));
        tr.drive = pwm;
        clockMs += 1;
        assert(arrival.move_with_slack(0,0,0,0) && !arrival.aborted);
    }

    for (bool fresh : {true, false}) {
        Maslow = Machine{};
        Calibration blocked;
        for (auto& a : Maslow.axis) a.position = 100;
        clockMs = 10000;
        assert(!blocked.move_with_slack(0,0,0,0));
        auto& a = Maslow.axis[_BR];
        a.fresh = fresh;
        if (fresh) a.speed = 3;
        clockMs += 20;
        assert(!blocked.move_with_slack(0,0,0,0));
        assert(blocked.aborted == !fresh);
        if (!fresh) continue;
        assert(!blocked.moveStabilizeTimer && a.target==100);
        for (int i=0; i<99; ++i) {
            clockMs += 50;
            assert(!blocked.move_with_slack(0,0,0,0) && !blocked.aborted);
        }
        clockMs += 30;
        assert(!blocked.move_with_slack(0,0,0,0) && blocked.aborted);
    }

    // 垂直校准仍使用原来的 750 ms 主动放带、50 ms 停机和理论目标。
    Maslow = Machine{};
    Calibration vertical;
    vertical.orientation = VERTICAL;
    clockMs = 9000;
    assert(!vertical.move_with_slack(0, 0, 100, 0));
    clockMs += 749;
    assert(!vertical.move_with_slack(0, 0, 100, 0));
    assert(Maslow.axis[_BL].decompress == 2 && Maslow.axis[_BR].decompress == 2);
    assert(Maslow.axis[_TL].pid == 2 && Maslow.axis[_TR].pid == 2);
    ++clockMs;
    assert(!vertical.move_with_slack(0, 0, 100, 0));
    assert(Maslow.stopMotorCalls == 1 && Maslow.tx == 0);
    clockMs += 50;
    assert(!vertical.move_with_slack(0, 0, 100, 0));
    assert(Maslow.tx > 0 && Maslow.axis[_BL].complyCalls == 1);
    // 垂直转点仍按运动学理论目标推进，不叠加水平相对偏移。
    assert(std::abs(Maslow.axis[_TL].getTarget() - 500.09) < 1e-3);
    assert(std::abs(Maslow.axis[_TR].getTarget() - 299.91) < 1e-3);
    assert(std::abs(Maslow.axis[_BL].getTarget() - 400.045) < 1e-3);

    Calibration invalid;
    Maslow.axis[_TL].position = 2488.99;
    assert(!invalid.move_with_slack(0, 0, 100, 0));
    clockMs += 20;
    assert(!invalid.move_with_slack(0, 0, 100, 0));
    assert(invalid.aborted);
    Calibration invalidStart;
    Maslow.axis[_TL].position = 2489;
    assert(!invalidStart.move_with_slack(0, 0, 100, 0));
    assert(invalidStart.aborted);
}
'''.replace('METHODS', methods)
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(harness, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++11', '-I', str(Path(__file__).resolve().parents[2] / 'src' / 'Maslow'), str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
