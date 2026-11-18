"""QA 独立回归：Ready 保持环"近饱和但误差不衰减"检测（2026-11-17 新增/修订）。

提取生产 Calibration.cpp 的 updateApplyTensionHold() 及依赖函数，
通过 mock 轴注入 duty/assist/error，验证：
  H1 正常保持（PWM~640 但误差持续下降）不得触发 HOLD_STALL / 停机；
  H2 preload/sampling（savedAnchorHoldActive=false）不得触发;
  H3 饱和 1200ms -> 直接 HOLD_STALL 停机；保持环不得再做 axis.stop() 卸力
     （现场证实卸力会造成 sled +/-5..8 mm 摆动），所有轴必须断使能。

2026-11-17 16:32 语义修订：上一版 H3 断言"卸力一次后误差恢复不得 fail"，
本轮已移除保持环卸力（运动卡滞重试仍保留在 Maslow.cpp），故 H3 改为断言
真卡死必须尽早停机；这是保护断言的强化，不是削弱。

2026-11-17 本轮语义修订：H4~H7 覆盖"有界固有残差容忍"。
  H4 误差 1.4mm / PWM -800 / assist 380 / ADC 950 持续 4s 必须保持不停机，且日志节流；
  H5 同样残差但 ADC 1450（堵转级）必须 HOLD_STALL；
  H6 同样残差但 ADC 34（功率级无出力）必须 MOTION_STALL；
  H7 电流正常但误差在 2mm 内持续发散必须 HOLD_STALL。
H3 保持原样（低电流 250ADC + 2.25mm 误差）继续验证真卡死停机，保护断言未削弱。
"""
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

from test_calibration_bootstrap import compiler_command
from test_saved_anchor_recovery import HARNESS as BASE_HARNESS
from test_settle_hold_regression_qa import build_production, SENTINEL

ROOT = Path(__file__).resolve().parents[3]


SCENARIOS = r'''
    } else if (scenario=="sat_normal") {
        // H1: sustained duty near limit but error genuinely shrinking.
        prepare();
        auto& c = Maslow.calibration;
        for (auto& a : Maslow.axis) { a.position=0; a.target=0; a.assist=0; a.pwm=0; a.holds=0; a.holdHealthy=true; }
        c.savedAnchorHoldActive = true; c.currentState = READY_TO_CUT;
        c.resetMotionStallTracking();
        auto& tl = Maslow.axis[_TL];
        tl.target = 2.25; tl.position = 0; tl.assist = 380;   // duty=675, error=2.25
        bool alive = true;
        uint32_t t0 = clockMs;
        for (int i=0;i<25 && alive;++i) {
            clockMs += 100;
            tl.position += 0.10;                              // error shrinks 0.1/100ms
            alive = c.updateApplyTensionHold(clockMs);
        }
        assert(alive);
        assert(clockMs - t0 >= 1200);
        for (const auto& l : logs) {
            assert(l.find("HOLD_RELIEF")==std::string::npos);  // 保持环无卸力动作
            assert(l.find("HOLD_STALL")==std::string::npos);
        }

    } else if (scenario=="sat_preload") {
        // H2: identical saturation but hold not armed (preload/sampling).
        prepare();
        auto& c = Maslow.calibration;
        for (auto& a : Maslow.axis) { a.position=0; a.target=0; a.assist=0; a.pwm=0; a.holds=0; a.holdHealthy=true; }
        c.savedAnchorHoldActive = false; c.currentState = TAKING_SLACK;
        c.resetMotionStallTracking();
        auto& tl = Maslow.axis[_TL];
        tl.target = 2.25; tl.position = 0; tl.assist = 380;
        bool alive = true;
        for (int i=0;i<30 && alive;++i) { clockMs += 100; alive = c.updateApplyTensionHold(clockMs); }
        assert(alive);
        for (const auto& l : logs) {
            assert(l.find("HOLD_RELIEF")==std::string::npos);
            assert(l.find("HOLD_STALL")==std::string::npos);
        }

    } else if (scenario=="sat_fail_fast") {
        // H3 (revised): sustained saturation with no progress must stop the
        // machine directly -- no axis.stop() unload, hence no sled swing.
        prepare();
        auto& c = Maslow.calibration;
        for (auto& a : Maslow.axis) { a.position=0; a.target=0; a.assist=0; a.pwm=0; a.holds=0; a.holdHealthy=true; }
        c.savedAnchorHoldActive = true; c.currentState = READY_TO_CUT;
        c.resetMotionStallTracking();
        auto& tl = Maslow.axis[_TL];
        tl.target = 2.25; tl.position = 0; tl.assist = 380;   // duty=675, error=2.25 -> saturated
        bool alive = true;
        uint32_t t0 = clockMs;
        for (int i=0;i<20 && alive;++i) {
            clockMs += 100;
            alive = c.updateApplyTensionHold(clockMs);
            if (alive) assert(tl.getMotorPower()!=0);         // 保持环不得把带子卸力停转
        }
        assert(!alive);                                       // 真卡死必须停机
        assert(clockMs - t0 > MaslowCalibrationHold::holdSaturationWindowMs);
        bool stalled=false;
        for (const auto& l : logs) {
            assert(l.find("HOLD_RELIEF")==std::string::npos);  // 卸力日志/动作均已移除
            if (l.find("HOLD_STALL axis=TL")!=std::string::npos) stalled=true;
        }
        assert(stalled);
        // 机械卡滞：不作废参考、不进 ALARM、不计入精度失配，且所有轴断使能。
        assert(c.currentState==EXTENDEDOUT && !c.savedAnchorHoldActive);
        assert(c.settleFailureStreak==0);
        assert(sys.value==State::Idle && c.all_axis_homed());
        for (const auto& a : Maslow.axis) assert(a.getMotorPower()==0);

    } else if (scenario=="sat_bounded_residual") {
        // H4: 2026-11-17 现场固有几何残差。误差 1.4mm < 2mm、ADC 950 在
        // 700~1250 带载窗口内、位置恒定：assist 380 + PWM -800 都不得停机。
        prepare();
        auto& c = Maslow.calibration;
        for (auto& a : Maslow.axis) { a.position=0; a.target=0; a.assist=0; a.pwm=0; a.holds=0; a.holdHealthy=true; }
        c.savedAnchorHoldActive = true; c.currentState = READY_TO_CUT;
        c.resetMotionStallTracking();
        auto& tl = Maslow.axis[_TL];
        tl.position=1.4; tl.target=0; tl.assist=380; tl.pwm=-800;
        tl.usePwmOverride=true; tl.adc=950;
        bool alive = true;
        uint32_t t0 = clockMs;
        for (int i=0;i<40 && alive;++i) {
            clockMs += 100;
            alive = c.updateApplyTensionHold(clockMs);
            if (alive) assert(tl.getMotorPower()!=0);
        }
        assert(alive && clockMs-t0>=4000);
        int toleratedLogs = 0;
        for (const auto& l : logs) {
            assert(l.find("HOLD_STALL")==std::string::npos);
            assert(l.find("MOTION_STALL")==std::string::npos);
            if (l.find("HOLD_RESIDUAL_TOLERATED axis=TL")!=std::string::npos) ++toleratedLogs;
        }
        assert(toleratedLogs>=1 && toleratedLogs<=2);   // 4s / 5s 节流，不得刷屏
        assert(c.savedAnchorHoldActive && c.currentState==READY_TO_CUT);

    } else if (scenario=="sat_bounded_residual_stall_current") {
        // H5: 同样的 1.4mm 残差，但 1450 ADC 是现场堵转级电流 -> 必须停机。
        // PWM 取 -760（>=640 饱和阈值但 <800）确保走 HOLD_STALL 分支而非满占空比分支。
        prepare();
        auto& c = Maslow.calibration;
        for (auto& a : Maslow.axis) { a.position=0; a.target=0; a.assist=0; a.pwm=0; a.holds=0; a.holdHealthy=true; }
        c.savedAnchorHoldActive = true; c.currentState = READY_TO_CUT;
        c.resetMotionStallTracking();
        auto& tl = Maslow.axis[_TL];
        tl.position=1.4; tl.target=0; tl.assist=380; tl.pwm=-760;
        tl.usePwmOverride=true; tl.adc=1450;
        bool alive = true;
        uint32_t t0 = clockMs;
        for (int i=0;i<20 && alive;++i) { clockMs+=100; alive = c.updateApplyTensionHold(clockMs); }
        assert(!alive);
        assert(clockMs-t0 > MaslowCalibrationHold::holdSaturationWindowMs);
        bool named=false, fields=false;
        for (const auto& l : logs) {
            if (l.find("HOLD_STALL axis=TL")!=std::string::npos) {
                named=true;
                fields = l.find(" adc=1450")!=std::string::npos
                      && l.find(" err_mm=")!=std::string::npos
                      && l.find(" assist=")!=std::string::npos
                      && l.find(" pos=")!=std::string::npos
                      && l.find(" target=")!=std::string::npos;
            }
        }
        assert(named && fields);
        assert(c.currentState==EXTENDEDOUT && !c.savedAnchorHoldActive && c.settleFailureStreak==0);
        for (const auto& a : Maslow.axis) assert(a.getMotorPower()==0);

    } else if (scenario=="sat_bounded_residual_power_fault") {
        // H6: 同样的 1.4mm 残差，但 34 ADC 满输出无电流是功率级故障 -> 必须停机。
        prepare();
        auto& c = Maslow.calibration;
        for (auto& a : Maslow.axis) { a.position=0; a.target=0; a.assist=0; a.pwm=0; a.holds=0; a.holdHealthy=true; }
        c.savedAnchorHoldActive = true; c.currentState = READY_TO_CUT;
        c.resetMotionStallTracking();
        auto& tl = Maslow.axis[_TL];
        tl.position=1.4; tl.target=0; tl.assist=380; tl.pwm=-800;
        tl.usePwmOverride=true; tl.adc=34;
        bool alive = true;
        uint32_t t0 = clockMs;
        for (int i=0;i<12 && alive;++i) { clockMs+=100; alive = c.updateApplyTensionHold(clockMs); }
        assert(!alive);
        assert(clockMs-t0 >= MaslowCalibrationStability::stallWindowMs);
        bool named=false, fields=false;
        for (const auto& l : logs) {
            if (l.find("MOTION_STALL axis=TL")!=std::string::npos) {
                named=true;
                fields = l.find(" adc=34")!=std::string::npos
                      && l.find(" moved_mm=")!=std::string::npos
                      && l.find(" pwm=")!=std::string::npos
                      && l.find(" pos=")!=std::string::npos
                      && l.find(" target=")!=std::string::npos;
            }
        }
        assert(named && fields);
        assert(c.currentState==EXTENDEDOUT && !c.savedAnchorHoldActive);
        for (const auto& a : Maslow.axis) assert(a.getMotorPower()==0);

    } else if (scenario=="sat_bounded_residual_diverging") {
        // H7: 电流正常、误差仍在 2mm 以内，但每 100ms 增长 0.05mm。
        // 观察窗内增长超过 0.30mm 即撤销容忍，原饱和保护照旧停机。
        prepare();
        auto& c = Maslow.calibration;
        for (auto& a : Maslow.axis) { a.position=0; a.target=0; a.assist=0; a.pwm=0; a.holds=0; a.holdHealthy=true; }
        c.savedAnchorHoldActive = true; c.currentState = READY_TO_CUT;
        c.resetMotionStallTracking();
        auto& tl = Maslow.axis[_TL];
        tl.position=1.0; tl.target=0; tl.assist=380; tl.pwm=-760;
        tl.usePwmOverride=true; tl.adc=950;
        bool alive = true;
        uint32_t t0 = clockMs;
        for (int i=0;i<30 && alive;++i) {
            clockMs += 100;
            tl.position += 0.05;
            alive = c.updateApplyTensionHold(clockMs);
        }
        assert(!alive);
        assert(clockMs-t0 <= 2000);                    // 早于误差跑到 2mm 外才停机
        assert(std::fabs(tl.getPositionError()) < 2.0);
        bool stalled=false;
        for (const auto& l : logs) {
            if (l.find("HOLD_STALL axis=TL")!=std::string::npos) stalled=true;
        }
        assert(stalled);
        assert(c.currentState==EXTENDEDOUT && !c.savedAnchorHoldActive);
'''


class HoldSaturationQATest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        assert SENTINEL in BASE_HARNESS and BASE_HARNESS.count(SENTINEL) == 1
        injected = BASE_HARNESS.replace(SENTINEL, SCENARIOS + SENTINEL)
        injected = injected.replace('PRODUCTION_CODE', build_production())
        cls.temp = tempfile.TemporaryDirectory(prefix='maslow-holdsat-qa-')
        cls.addClassCleanup(cls.temp.cleanup)
        folder = Path(cls.temp.name)
        (folder / 'Arduino.h').write_text(
            '#pragma once\n#include <cstdint>\nunsigned long millis();\n', encoding='utf-8')
        cpp = folder / 'holdsat.cpp'
        cls.binary = folder / ('holdsat.exe' if os.name == 'nt' else 'holdsat')
        cpp.write_text(injected, encoding='utf-8')
        subprocess.run(compiler_command(ROOT) + ['-std=c++17', '-O0',
            '-I', str(folder), '-I', str(ROOT / 'FluidNC/src/Maslow'),
            str(cpp), '-o', str(cls.binary)], check=True)

    def check(self, scenario):
        result = subprocess.run([str(self.binary), scenario], capture_output=True, text=True)
        detail = (result.stdout + '\n' + result.stderr).strip()
        if result.returncode != 0:
            self.fail('场景 {} 失败(rc={}):\n{}'.format(scenario, result.returncode, detail))

    def test_H1_normal_hold_no_relief(self):
        self.check('sat_normal')

    def test_H2_preload_not_armed_no_relief(self):
        self.check('sat_preload')

    def test_H3_saturation_stops_without_unload(self):
        self.check('sat_fail_fast')

    def test_H4_bounded_residual_is_tolerated_with_throttled_log(self):
        self.check('sat_bounded_residual')

    def test_H5_stall_level_current_still_stops(self):
        self.check('sat_bounded_residual_stall_current')

    def test_H6_power_fault_current_still_stops(self):
        self.check('sat_bounded_residual_power_fault')

    def test_H7_diverging_residual_within_2mm_still_stops(self):
        self.check('sat_bounded_residual_diverging')


if __name__ == '__main__':
    unittest.main()
