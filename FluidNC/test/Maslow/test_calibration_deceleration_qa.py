"""QA 独立回归：bootstrap17 粗校准减速门槛解耦 + 越界诊断日志。

针对本轮 BugFix（分支 codex/isolate-bootstrap17-travel）验证：
  1. pace 减速曲线：粗校准 decelerationStartMm=3.0（低于 4.0mm 换边门槛），
     maxError=4/5mm 处 pace 已 <1.0（旧版复用 endpointTolerance=5.0 时是全速），
     12mm 处 pace=0；pause=12、分母=9，无除零。
  2. 解耦正确性：调低减速起点不改变到点判定，endpointToleranceMm 仍 5.0/2.0。
  3. 精校准(withSlack=false) 等价：decelerationStart=2.0、pause=4.0、endpoint=2.0。
  4. 急停保护全保留：4mm 越界换边(2 次翻转)、2s stalled、绝对超时、150ms 到点稳定。
  5. CALTRACK 日志：reversalLogMs 随 travelStarted 初始化清零，250ms 每带节流，
     且不参与任何急停判据。

直接从生产 Calibration.cpp / Calibration.h 提取被测函数与 MeasurementState，
不修改任何生产源码。CXX 可指定 zig（本机无 g++）。
"""
import os
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

from test_calibration_bootstrap import compiler_command, extract_function

ROOT = Path(__file__).resolve().parents[3]
CPP = ROOT / "FluidNC/src/Maslow/Calibration.cpp"
HDR = ROOT / "FluidNC/src/Maslow/Calibration.h"

FUNC_SIG = "bool Calibration::moveCalibratedHorizontal("


def extract_measurement_state(header):
    """摘出 MeasurementState 定义（含 reversalLogMs 字段）及其 measurementState 实例。"""
    start = header.index("struct MeasurementState {")
    end = header.index("} measurementState;", start) + len("} measurementState;")
    return header[start:end]


HARNESS = r'''
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using std::max;
using std::min;

constexpr int ARM_COUNT = 4;
enum { _TL = 0, _TR = 1, _BL = 2, _BR = 3 };
enum { UP = 0, DOWN = 1, LEFT = 2, RIGHT = 3 };

unsigned long testClock = 100;
unsigned long millis() { return testClock; }

std::vector<std::string> logs;
std::vector<std::string> estops;
int finishCalls = 0;
#define QA_LOG(x) do { std::ostringstream _qa; _qa << x; logs.push_back(_qa.str()); } while (false)
#define log_info(x) QA_LOG(x)
#define log_warn(x) QA_LOG(x)
#define log_error(x) QA_LOG(x)
#define log_debug(x) QA_LOG(x)

// 生产常量基线（Calibration.cpp:27），不得放宽
constexpr double calibrationMovePauseTrackingErrorMm = 4.0;

namespace MaslowCalibrationHold { struct Profile {}; constexpr Profile bootstrapTravelProfile{}; }

struct Axis {
    double position = 1000.0;
    double target = 1000.0;
    int stopCount = 0;
    bool holdOk = true;
    double getPosition() const { return position; }
    double getTarget() const { return target; }
    void setTarget(double v) { target = v; }
    double getPositionError() const { return position - target; }
    double getMotorPower() const { return 250.0; }
    double getMotorCurrent() const { return 1200.0; }
    uint32_t getEncoderReadFailures() const { return 0; }
    void stop() { ++stopCount; }
    void reset() {}
    void resetPID() {}
    void comply() {}
    bool recomputeCalibrationHold(const MaslowCalibrationHold::Profile&) { return holdOk; }
};

struct FakeMachine {
    Axis axis[ARM_COUNT];
    void setTargets(double, double, double) {}
    void stopMotors() {}
    void eStop(const std::string& m) { estops.push_back(m); }
} Maslow;

struct FakeKinematics {};
FakeKinematics fakeKinematics;
FakeKinematics* getKinematics() { return &fakeKinematics; }

class Calibration {
public:
__MEASUREMENT_STATE__
    // 上一段已含 "} measurementState;" 实例声明
    int waypoint = 2;                       // 第 3 个采集点（现场故障点）
    bool calibrationInProgress = true;
    uint32_t diagnosticEncoderBaseline[ARM_COUNT] = {};
    bool moveCalibratedHorizontal(double, double, double, double, bool);
    int get_direction(double, double, double, double);
    void finishCalibrationMove(int);
};

__PRODUCTION__

int Calibration::get_direction(double, double, double, double) { return RIGHT; }
void Calibration::finishCalibrationMove(int) { ++finishCalls; }

Calibration cal;

void resetCase() {
    testClock = 100;
    logs.clear(); estops.clear(); finishCalls = 0;
    cal = Calibration{};
    for (auto& a : Maslow.axis) { a.position = 1000.0; a.target = 1000.0; a.stopCount = 0; a.holdOk = true; }
}

// 通过 position = target + err 注入各带 signedError
void setErrors(double e0, double e1 = 0.0, double e2 = 0.0, double e3 = 0.0) {
    const double e[4] = {e0, e1, e2, e3};
    for (int a = 0; a < 4; ++a) Maslow.axis[a].position = Maslow.axis[a].target + e[a];
}

void tick(double fx, double fy, double tx, double ty, bool slack, unsigned long dt = 20) {
    testClock += dt;
    cal.moveCalibratedHorizontal(fx, fy, tx, ty, slack);
}

int caltrackCount() {
    int n = 0;
    for (const auto& l : logs) if (l.find("CALTRACK") != std::string::npos) ++n;
    return n;
}

bool logHas(const char* needle) {
    for (const auto& l : logs) if (l.find(needle) != std::string::npos) return true;
    return false;
}

int main(int argc, char** argv) {
    if (argc != 2) { std::cerr << "need scenario\n"; return 9; }
    const std::string s = argv[1];

    // ---------- 1. pace 减速曲线 ----------
    if (s.rfind("pace_", 0) == 0) {
        const bool slack = s.find("coarse") != std::string::npos;
        const double err = std::stod(s.substr(s.rfind('_') + 1));
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 100, 0, slack);                       // 初始化帧：travelStarted=true, deltaMs=0
        if (!cal.measurementState.travelStarted) { std::cerr << "not started\n"; return 8; }
        const double before = cal.measurementState.moveElapsedMs;
        setErrors(err, 0, 0, 0);
        tick(0, 0, 100, 0, slack, 20);                   // 测量帧
        const double after = cal.measurementState.moveElapsedMs;
        const double pace = (after - before) / 20.0;
        const double pause = slack ? 12.0 : 4.0;
        const double decel = slack ? 3.0 : 2.0;
        const double expected = std::max(0.0, std::min(1.0, (pause - err) / (pause - decel)));
        std::cout << std::fixed << std::setprecision(6)
                  << "PACE err=" << err << " actual=" << pace << " expected=" << expected
                  << " finite=" << std::isfinite(pace) << " estop=" << estops.size() << "\n";
        return 0;
    }

    // ---------- 2. 到点容差解耦（endpointTolerance 仍 5.0 / 2.0） ----------
    // settle_coarse_4 ：粗校准 4mm 误差应可到点（证明用的是 endpoint=5，而非 decel=3）
    // settle_precision_1_5 / _2_5 ：精校准门槛在 2.0（1.5 到点 / 2.5 不到点）
    if (s.rfind("settle_", 0) == 0 && s.find("150ms") == std::string::npos) {
        const bool slack = s.find("coarse") != std::string::npos;
        const double err = (s.find("coarse") != std::string::npos) ? 4.0
                         : (s.find("1_5") != std::string::npos) ? 1.5 : 2.5;
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 0, 0, slack);
        int frames = 0;
        for (; frames < 120 && finishCalls == 0 && estops.empty(); ++frames) {
            setErrors(err, 0, 0, 0);
            tick(0, 0, 0, 0, slack, 20);
        }
        std::cout << "SETTLE err=" << err << " slack=" << slack
                  << " finish=" << finishCalls << " frames=" << frames
                  << " estop=" << estops.size() << "\n";
        return 0;
    }

    // ---------- 3. 急停：4mm 越界换边（2 次符号翻转） ----------
    if (s == "estop_osc") {
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 100, 0, true);
        setErrors(5, 0, 0, 0);  tick(0, 0, 100, 0, true, 20);   // side=+1（首次越界，不翻转）
        setErrors(-5, 0, 0, 0); tick(0, 0, 100, 0, true, 100);  // 翻转1：reversed=true, CALTRACK#1
        setErrors(5, 0, 0, 0);  tick(0, 0, 100, 0, true, 100);  // 翻转2（<2s）→ oscillatingArm
        std::cout << "OSC estop=" << estops.size()
                  << " reason_osc=" << logHas("带长反复越过目标")
                  << " msg=" << (estops.empty() ? "" : estops[0]) << "\n";
        return 0;
    }

    // ---------- 4. 急停：2 秒 stalled（误差恒定不改善、符号不变） ----------
    if (s == "estop_stalled") {
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 100, 0, false);                              // 精校准 progressCheck=4.0
        for (int i = 0; i < 130 && estops.empty(); ++i) {
            setErrors(8, 0, 0, 0);                              // 恒定 +8，符号不变 → 只 stalled 不 osc
            tick(0, 0, 100, 0, false, 20);
        }
        std::cout << "STALLED estop=" << estops.size() << " t=" << testClock
                  << " reason_stalled=" << logHas("暂停后跟踪无进展")
                  << " msg=" << (estops.empty() ? "" : estops[0]) << "\n";
        return 0;
    }

    // ---------- 5. 急停：绝对超时 3*durationMs+3000 ----------
    if (s == "estop_timeout") {
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 0, 0, false);                                // durationMs=500 → 阈值 4500ms
        for (int i = 0; i < 6 && estops.empty(); ++i) {
            setErrors(1, 0, 0, 0);                              // <4 不越界、<4 不 stalled
            tick(0, 0, 0, 0, false, 1600);
        }
        std::cout << "TIMEOUT estop=" << estops.size() << " t=" << testClock
                  << " reason_timeout=" << logHas("移动跟踪超时")
                  << " msg=" << (estops.empty() ? "" : estops[0]) << "\n";
        return 0;
    }

    // ---------- 6. 到点稳定 150ms ----------
    if (s == "settle_150ms") {
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 0, 0, true);
        unsigned long tStableStart = 0, tFinish = 0;
        for (int i = 0; i < 120 && finishCalls == 0; ++i) {
            setErrors(0, 0, 0, 0);
            tick(0, 0, 0, 0, true, 20);
            if (tStableStart == 0 && cal.measurementState.stabilizeTimer != 0)
                tStableStart = cal.measurementState.stabilizeTimer;
        }
        tFinish = testClock;
        std::cout << "SETTLE150 finish=" << finishCalls
                  << " tStableStart=" << tStableStart << " tFinish=" << tFinish
                  << " diff=" << (tFinish - tStableStart) << "\n";
        return 0;
    }

    // ---------- 7. reversalLogMs 随 travelStarted 初始化清零 ----------
    if (s == "reversal_init_clear") {
        resetCase();
        cal.measurementState.travelStarted = false;
        cal.measurementState.excursion[_TL].reversalLogMs = 12345;   // 预置脏值
        cal.measurementState.excursion[_TL].side = 1;
        cal.measurementState.excursion[_TL].reversed = true;
        setErrors(0, 0, 0, 0);
        tick(0, 0, 100, 0, true);                               // 初始化帧应整体清零
        std::cout << "REVINIT started=" << cal.measurementState.travelStarted
                  << " logMs=" << cal.measurementState.excursion[_TL].reversalLogMs
                  << " side=" << cal.measurementState.excursion[_TL].side
                  << " reversed=" << cal.measurementState.excursion[_TL].reversed << "\n";
        return 0;
    }

    // ---------- 8. CALTRACK 每带 250ms 节流 ----------
    // throttle_100：第二次翻转间隔 100ms(<250) → 仅 1 条 CALTRACK
    // throttle_300：间隔 300ms(>=250) → 2 条 CALTRACK
    if (s.rfind("throttle_", 0) == 0) {
        const unsigned long gap = (s.find("100") != std::string::npos) ? 100UL : 300UL;
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 100, 0, true);                                // 初始化 t≈120
        // 先把时钟推过 250ms，避免首次翻转因 reversalLogMs 初值 0 而被节流
        setErrors(5, 0, 0, 0);  tick(0, 0, 100, 0, true, 300);   // 首次越界 side=+1（不记日志）
        setErrors(-5, 0, 0, 0); tick(0, 0, 100, 0, true, 100);   // 翻转1 → CALTRACK#1
        setErrors(5, 0, 0, 0);  tick(0, 0, 100, 0, true, gap);   // 翻转2 → 视 gap 是否记 #2
        std::cout << "THROTTLE gap=" << gap << " caltrack=" << caltrackCount()
                  << " estop=" << estops.size() << "\n";
        return 0;
    }

    std::cerr << "unknown scenario " << s << "\n";
    return 3;
}
'''


class CalibrationDecelerationQATest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        source = CPP.read_text(encoding="utf-8-sig")
        header = HDR.read_text(encoding="utf-8-sig")
        production = extract_function(source, FUNC_SIG)
        measurement_state = extract_measurement_state(header)
        cls.function_text = production
        cls.source_text = source
        cls.header_text = header
        program = (HARNESS.replace("__MEASUREMENT_STATE__", measurement_state)
                          .replace("__PRODUCTION__", production))
        cls.temp = tempfile.TemporaryDirectory(prefix="maslow-decel-qa-")
        cls.addClassCleanup(cls.temp.cleanup)
        folder = Path(cls.temp.name)
        cpp = folder / "decel.cpp"
        exe = folder / ("decel.exe" if os.name == "nt" else "decel")
        cpp.write_text(program, encoding="utf-8")
        result = subprocess.run(
            compiler_command(ROOT) + ["-std=c++17", "-O0", "-g", str(cpp), "-o", str(exe)],
            text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        if result.returncode:
            raise AssertionError("生产减速函数 harness 编译失败:\n" + result.stdout)
        cls.exe = exe

    def run_scenario(self, name):
        result = subprocess.run([str(self.exe), name], capture_output=True, text=True)
        detail = (result.stdout + "\n" + result.stderr).strip()
        self.assertEqual(result.returncode, 0, "场景 {} (rc={}):\n{}".format(name, result.returncode, detail))
        return detail

    def parse_pace(self, name):
        out = self.run_scenario(name)
        m = re.search(r"actual=([0-9.]+).*expected=([0-9.]+).*finite=([01]).*estop=(\d+)", out)
        self.assertIsNotNone(m, out)
        return float(m.group(1)), float(m.group(2)), int(m.group(3)), int(m.group(4))

    # ---- 减速曲线 ----
    def test_coarse_pace_curve_early_deceleration(self):
        # 粗校准：pause=12, decel=3, 分母=9；4/5mm 已减速（旧版复用 5mm 到点容差时是全速）
        expected = {3.0: 1.0, 4.0: 8.0 / 9.0, 5.0: 7.0 / 9.0, 8.0: 4.0 / 9.0, 12.0: 0.0}
        for err, want in expected.items():
            with self.subTest(maxError=err):
                actual, formula, finite, estop = self.parse_pace("pace_coarse_" + str(int(err)))
                self.assertEqual(finite, 1, "pace 出现除零/NaN")
                self.assertEqual(estop, 0, "测 pace 不应触发急停")
                self.assertAlmostEqual(actual, want, places=3)
                self.assertAlmostEqual(actual, formula, places=5)
        # 关键回归断言：4mm 处必须已经 <1.0（比旧版提前减速），12mm 处归零
        p4, _, _, _ = self.parse_pace("pace_coarse_4")
        p5, _, _, _ = self.parse_pace("pace_coarse_5")
        p12, _, _, _ = self.parse_pace("pace_coarse_12")
        self.assertLess(p4, 0.95, "4mm 处未提前减速")
        self.assertLess(p5, 0.85, "5mm 处未明显减速")
        self.assertEqual(p12, 0.0, "12mm 处 pace 应归零")

    def test_precision_pace_equivalent(self):
        # 精校准：decel=2, pause=4, 分母=2；与旧版（分母用 endpoint=2）行为等价
        expected = {0.0: 1.0, 1.0: 1.0, 2.0: 1.0, 3.0: 0.5, 4.0: 0.0}
        for err, want in expected.items():
            with self.subTest(maxError=err):
                tag = "pace_precision_" + str(int(err))
                actual, formula, finite, estop = self.parse_pace(tag)
                self.assertEqual(finite, 1)
                self.assertEqual(estop, 0)
                self.assertAlmostEqual(actual, want, places=3)
                self.assertAlmostEqual(actual, formula, places=5)
        # 分母=2 的特征：3mm 处 pace=0.5（若误用 3mm 分母会是 1.0）
        p3, _, _, _ = self.parse_pace("pace_precision_3")
        self.assertAlmostEqual(p3, 0.5, places=3)

    # ---- 解耦：到点容差不受减速起点影响 ----
    def test_endpoint_tolerance_still_5_and_2(self):
        # 源码层：两个变量彼此独立声明，分母用 decel、到点用 endpoint
        self.assertIn("const double endpointToleranceMm = withSlack ? 5.0 : 2.0;", self.function_text)
        self.assertIn("const double decelerationStartMm = withSlack ? 3.0 : 2.0;", self.function_text)
        self.assertIn("(pauseToleranceMm - decelerationStartMm)", self.function_text)
        self.assertIn("maxError > endpointToleranceMm", self.function_text)
        self.assertNotIn("/ (pauseToleranceMm - endpointToleranceMm)", self.function_text)
        # 行为层：粗校准 4mm（>decel=3 但 <endpoint=5）仍可到点
        out4 = self.run_scenario("settle_coarse")
        self.assertIn("finish=1", out4)
        # 精校准门槛起在 2.0：1.5 到点，2.5 不到点
        out15 = self.run_scenario("settle_precision_1_5")
        self.assertIn("finish=1", out15)
        out25 = self.run_scenario("settle_precision_2_5")
        self.assertIn("finish=0", out25)

    # ---- 急停保护 ----
    def test_estop_reversal_at_4mm_two_flips(self):
        out = self.run_scenario("estop_osc")
        self.assertIn("estop=1", out)
        # eStop 给的是固定英文消息；具体中文原因走 log_error，故查日志标志
        self.assertIn("reason_osc=1", out)
        # 换边门槛未被放宽，仍用 4.0 常量
        self.assertIn("if (error >= calibrationMovePauseTrackingErrorMm)", self.function_text)
        self.assertIn("constexpr double calibrationMovePauseTrackingErrorMm = 4.0;", self.source_text)

    def test_estop_stalled_after_2s(self):
        out = self.run_scenario("estop_stalled")
        self.assertIn("estop=1", out)
        self.assertIn("reason_stalled=1", out)
        self.assertIn("now - move.progressCheckedAt >= 2000", self.function_text)

    def test_estop_absolute_timeout(self):
        out = self.run_scenario("estop_timeout")
        self.assertIn("estop=1", out)
        self.assertIn("reason_timeout=1", out)
        self.assertIn("3.0 * durationMs + 3000.0", self.function_text)

    def test_settle_requires_150ms(self):
        out = self.run_scenario("settle_150ms")
        self.assertIn("finish=1", out)
        m = re.search(r"diff=(\d+)", out)
        self.assertIsNotNone(m, out)
        diff = int(m.group(1))
        self.assertGreaterEqual(diff, 150, "到点稳定不足 150ms")
        self.assertLess(diff, 175, "到点稳定远超时长")
        self.assertIn("constexpr unsigned long settledMs = 150;", self.function_text)

    # ---- 诊断日志 ----
    def test_reversal_log_ms_initialized_clean(self):
        out = self.run_scenario("reversal_init_clear")
        self.assertIn("started=1", out)
        self.assertIn("logMs=0", out)
        self.assertIn("side=0", out)
        self.assertIn("reversed=0", out)
        self.assertIn("for (auto& excursion : move.excursion) excursion = {};", self.function_text)

    def test_caltrack_throttled_250ms_and_not_in_estop(self):
        out100 = self.run_scenario("throttle_100")
        out300 = self.run_scenario("throttle_300")
        self.assertIn("caltrack=1", out100, "100ms 内重复换边应被节流为 1 条")
        self.assertIn("caltrack=2", out300, "间隔 300ms 应能记录第 2 条")
        self.assertIn("estop=1", out100)  # 节流不得削弱急停
        # reversalLogMs 只出现在初始化结构体字段 + 节流判断/赋值，绝不进入 eStop 判据
        estop_line = [l for l in self.function_text.splitlines()
                      if "oscillatingArm >= 0 || stalled" in l]
        self.assertTrue(estop_line, "未找到 eStop 判据行")
        self.assertNotIn("reversalLogMs", estop_line[0])
        self.assertIn("if (now - excursion.reversalLogMs >= 250UL)", self.function_text)
        self.assertIn("unsigned long reversalLogMs = 0;", self.header_text)


if __name__ == "__main__":
    unittest.main()
