"""QA 独立探测（2026-11-17）：针对本轮"有界残差容忍"的两个最高风险点。

不信任实现摘要，直接从生产源码提取函数编译验证：

S1 慢增长漏洞：H7 只覆盖"单窗增长 0.60mm > 0.30"的发散。本探测构造
   "每窗增长 0.288mm < 0.30、基准逐窗刷新、drift 永不触发，但误差累计
   从 1.0mm 爬升穿越 2.0mm"的场景。若实现把 |err|<=2.0 只在窗口起点算
   一次，或被逐窗刷新的基准掩盖，则会出现"越过 2mm 仍被静默容忍"的
   致命漏洞。断言：误差越 2.0 的当帧容忍必须撤销并触发 HOLD_STALL。

S2 作用范围（静态）：容忍 lambda 必须只在 savedAnchorHoldActive 保持环内
   定义/调用；settle 落定调用点与 detectMotionStall() 本身不得带任何
   tolerated 过滤；容忍窗口在 $X 复位路径必须清零。

本文件为 QA 新增测试代码，不修改任何生产源码，不改动既有断言。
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

# 注入到 BASE_HARNESS 的场景分派链（分派哨兵来自 settle_qa 模块）
PROBE_SCENARIOS = r'''
    } else if (scenario=="probe_slow_drift_crosses_2mm") {
        // S1: 每 100ms +0.024mm => 每 1200ms 窗增长 0.288mm < 0.30（drift 阈值），
        // 基准逐窗刷新，drift 分支永不触发；误差从 1.0 累计爬升穿越 2.0mm。
        // 电流 950 ADC（容忍带内）、PWM -760（走 saturated 分支，非满占空比）、
        // assist 380 封顶。若 2mm 是每帧实时硬边界，误差越 2.0 当帧容忍撤销，
        // saturated&=~tolerated 恢复原停机保护 -> HOLD_STALL。
        prepare();
        auto& c = Maslow.calibration;
        for (auto& a : Maslow.axis) { a.position=0; a.target=0; a.assist=0; a.pwm=0; a.holds=0; a.holdHealthy=true; }
        c.savedAnchorHoldActive = true; c.currentState = READY_TO_CUT;
        c.resetMotionStallTracking();
        auto& tl = Maslow.axis[_TL];
        tl.position=1.0; tl.target=0; tl.assist=380; tl.pwm=-760;
        tl.usePwmOverride=true; tl.adc=950;
        bool alive = true;
        const uint32_t t0 = clockMs;
        int toleratedLogSeen = 0;
        double errAtStop = 0.0;
        for (int i=0; i<80 && alive; ++i) {
            clockMs += 100;
            tl.position += 0.024;                 // 每窗 0.288mm < 0.30
            alive = c.updateApplyTensionHold(clockMs);
            if (!alive) errAtStop = std::fabs(tl.getPositionError());
        }
        // 必须停机，且恰在误差越过 2.0mm 附近（不得 1200ms 早停，也不得长期放行）
        assert(!alive);
        assert(errAtStop > 2.0 && errAtStop < 2.20);
        assert(clockMs - t0 >= 4000 && clockMs - t0 <= 5000);
        bool stalled=false, toleratedEarly=false;
        for (const auto& l : logs) {
            if (l.find("HOLD_STALL axis=TL")!=std::string::npos) stalled=true;
            if (l.find("HOLD_RESIDUAL_TOLERATED axis=TL")!=std::string::npos) toleratedEarly=true;
        }
        assert(stalled);                          // 容忍撤销后原保护恢复
        assert(toleratedEarly);                   // 越界前确实容忍过（不是从未容忍）
        assert(c.currentState==EXTENDEDOUT && !c.savedAnchorHoldActive);
'''


class SlowDriftProbeTest(unittest.TestCase):
    """S1：慢增长累计穿越 2mm 的硬边界行为。"""

    @classmethod
    def setUpClass(cls):
        assert SENTINEL in BASE_HARNESS and BASE_HARNESS.count(SENTINEL) == 1
        injected = BASE_HARNESS.replace(SENTINEL, PROBE_SCENARIOS + SENTINEL)
        injected = injected.replace('PRODUCTION_CODE', build_production())
        cls.temp = tempfile.TemporaryDirectory(prefix='maslow-tolerance-probe-')
        cls.addClassCleanup(cls.temp.cleanup)
        folder = Path(cls.temp.name)
        (folder / 'Arduino.h').write_text(
            '#pragma once\n#include <cstdint>\nunsigned long millis();\n', encoding='utf-8')
        cpp = folder / 'probe.cpp'
        cls.binary = folder / ('probe.exe' if os.name == 'nt' else 'probe')
        cpp.write_text(injected, encoding='utf-8')
        subprocess.run(compiler_command(ROOT) + ['-std=c++17', '-O0',
            '-I', str(folder), '-I', str(ROOT / 'FluidNC/src/Maslow'),
            str(cpp), '-o', str(cls.binary)], check=True)

    def test_slow_drift_crossing_2mm_must_stop(self):
        result = subprocess.run([str(self.binary), 'probe_slow_drift_crosses_2mm'],
                                capture_output=True, text=True)
        detail = (result.stdout + '\n' + result.stderr).strip()
        if result.returncode != 0:
            self.fail('慢增长穿越 2mm 探测失败(rc={}):\n{}'.format(result.returncode, detail))


class ScopeStaticProofTest(unittest.TestCase):
    """S2：作用范围静态证明——容忍不得污染 settle / detectMotionStall / 复位。"""

    @classmethod
    def setUpClass(cls):
        cls.calib = (ROOT / 'FluidNC/src/Maslow/Calibration.cpp').read_text(encoding='utf-8-sig')

    def _fn(self, signature):
        from test_calibration_bootstrap import extract_function
        return extract_function(self.calib, signature)

    def test_tolerable_lambda_only_inside_ready_hold(self):
        hold = self._fn('bool Calibration::updateApplyTensionHold(')
        # lambda 定义与 tolerated 过滤都必须在 savedAnchorHoldActive 块内
        guard_start = hold.index('if (savedAnchorHoldActive) {')
        self.assertIn('tolerableResidual', hold[guard_start:])
        self.assertIn('& ~tolerated', hold[guard_start:])
        self.assertNotIn('tolerableResidual', hold[:guard_start])

    def test_settle_call_site_has_no_tolerance_filter(self):
        maintain = self._fn('bool Calibration::maintainSavedAnchorHold(')
        # settle 落定调用点：直接 detectMotionStall(settleProfile)，无 & ~tolerated
        self.assertIn('detectMotionStall(now, MaslowCalibrationHold::settleProfile.driveLimitPwm)',
                      maintain)
        self.assertNotIn('tolerated', maintain)

    def test_detect_motion_stall_itself_untouched(self):
        detect = self._fn('unsigned Calibration::detectMotionStall(')
        self.assertNotIn('tolerat', detect)

    def test_reset_path_clears_tolerance_window(self):
        reset = self._fn('void Calibration::resetMotionStallTracking(')
        for field in ('holdResidualSince', 'holdResidualError', 'holdResidualLogAt'):
            self.assertIn(field + '[arm] =', reset)


if __name__ == '__main__':
    unittest.main()
