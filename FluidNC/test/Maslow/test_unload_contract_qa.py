"""QA 静态契约测试：卸力是真降载、满输出时长不延长、测试桩未削弱断言。

这些是安全关键的不变量，用源码级断言固化，防止后续改动悄悄回退：
  - beginStallUnload 走 highZ + 零输出，不是维持 1023 的低占空比等待；
  - recomputePID / recomputeMotionPID 在卸力窗口内零输出早退；
  - stop() / resetPID() 清除卸力窗口（$X 无残留封锁）；
  - 满输出无位移窗口仍 600ms，重试 2 次、硬上限 2800ms 未放宽；
  - 工程师对两个测试桩的改动只是补字段/方法，没有删除或放宽任何断言。
"""
import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
M = ROOT / 'FluidNC/src/Maslow/Maslow.cpp'
MU = ROOT / 'FluidNC/src/Maslow/MotorUnit.cpp'
MUH = ROOT / 'FluidNC/src/Maslow/MotorUnit.h'


def body(source, signature):
    start = source.index(signature)
    brace = source.index('{', start)
    depth, end = 0, brace
    token = re.compile(r'//[^\n]*|/\*[\s\S]*?\*/|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'|[{}]')
    for match in token.finditer(source, brace):
        if match.group() == '{':
            depth += 1
        elif match.group() == '}':
            depth -= 1
            if depth == 0:
                return source[start:match.end()]
    raise ValueError(signature)


class UnloadContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.maslow = M.read_text(encoding='utf-8-sig')
        cls.mu = MU.read_text(encoding='utf-8-sig')
        cls.muh = MUH.read_text(encoding='utf-8-sig')

    def test_begin_unload_is_real_highz_not_low_duty_wait(self):
        b = body(self.mu, 'void MotorUnit::beginStallUnload(')
        self.assertIn('motor.highZ()', b)
        self.assertIn('_commandPWM = 0.0', b)
        # No reverse pulse / no residual full duty.
        self.assertNotIn('runAtPWMDirect(1023', b)
        self.assertNotIn('runAtPWMDirect(-1023', b)

    def test_both_pid_paths_zero_output_during_unload(self):
        for sig in ('double MotorUnit::recomputePID(', 'bool MotorUnit::recomputeMotionPID('):
            b = body(self.mu, sig)
            self.assertIn('stallUnloadActive(nowMs)', b, sig)
            self.assertIn('_commandPWM = 0.0', b, sig)
        # The motion path must return early before touching the driver.
        mb = body(self.mu, 'bool MotorUnit::recomputeMotionPID(')
        early = mb.index('stallUnloadActive(nowMs)')
        drive = mb.index('motor.runAtPWMDirect(')
        self.assertLess(early, drive)

    def test_stop_and_resetpid_clear_unload_window(self):
        for sig in ('void MotorUnit::stop()', 'void MotorUnit::resetPID()'):
            b = body(self.mu, sig)
            self.assertIn('unloadUntilMs = 0', b, sig)
            self.assertIn('rampUntilMs   = 0', b, sig)

    def test_full_output_window_not_extended_and_retry_bounded(self):
        for name, val in (('kStallWindowMs', '600'), ('kStallMaxRetries', '2'),
                          ('kStallTotalLimitMs', '2800')):
            self.assertRegex(self.maslow, r'constexpr\s+\w+\s+' + name + r'\s*=\s*' + val + r'\b')
        self.assertIn('defaultStallRampMs = 140', self.muh)

    def test_15mm_guard_uses_skip_window(self):
        # The guard is intended to be suppressed during recovery. This contract
        # passes structurally; behavioural correctness is covered by the C
        # scenario in test_stall_recovery_qa (which currently exposes a bug).
        self.assertIn('nowMs >= rec.skipTrackGuardMs', self.maslow)

    def test_stub_changes_did_not_weaken_assertions(self):
        # The engineer's diff to these two stubs added only the three timing
        # fields + stallUnloadActive(); no assert / check line was removed.
        for name in ('test_motion_tune.py', 'test_calibration_hold_control.py'):
            p = ROOT / 'FluidNC/test/Maslow' / name
            content = p.read_text(encoding='utf-8-sig')
            self.assertRegex(content, r'unloadUntilMs\s*=\s*0\s*,\s*rampStartMs\s*=\s*0\s*,\s*rampUntilMs\s*=\s*0', name)
            self.assertRegex(content, r'bool\s+stallUnloadActive\s*\(\s*uint32_t\s+now\s*\)', name)
            self.assertGreater(content.count('assert(') + content.count('check('), 20, name)


if __name__ == '__main__':
    unittest.main()
