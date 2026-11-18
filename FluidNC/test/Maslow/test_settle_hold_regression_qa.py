"""Independent QA regression for the 2026-11-17 stop/abort settle fix.

This file does NOT re-design anything: it re-uses the production-function harness
from ``test_saved_anchor_recovery`` and adds the three high-risk scenarios the
fix must be able to prove, plus the reverse-regression invariants that keep the
jog / motion / comply paths unchanged.

V1  The new Ready-hold jam guard must stay silent during tension preload/sampling
    (where holding against friction is normal) yet fire in the Ready hold.
V2  Re-basing the encoder baselines in failApplyTension() must not swallow a real
    dropout (count jump / >100 ms staleness / failure burst), and must not make
    the next tension's retraction limit use a stale origin.
V3  A kept Ready hold after a settle miss must let the next jog actually drive,
    count misses 1 -> 2 -> 3, void on the third, and reset the streak on success.
V4  (optional) The 0.4 mm / 600 ms stall boundary must not mistake slow but real
    travel for a jam, and the stall / unsettled logs must carry the field fields.
"""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

from test_calibration_bootstrap import compiler_command, extract_function
from test_saved_anchor_recovery import HARNESS as BASE_HARNESS

ROOT = Path(__file__).resolve().parents[3]

SENTINEL = '    } else assert(false);'

# Same production extraction as test_saved_anchor_recovery.setUpClass; kept in
# one place here so the QA harness compiles against the real functions.
PRODUCTION_SIGNATURES = (
    'bool Calibration::beginApplyTension(',
    'bool Calibration::failApplyTension(',
    'bool Calibration::applyTensionFeedbackHealthy(',
    'bool Calibration::updateApplyTensionHold(',
    'bool Calibration::savedAnchorHoldSettled(',
    'bool Calibration::keepSettledSavedAnchorHold(',
    'void Calibration::logSavedAnchorSettling(',
    'void Calibration::logSavedAnchorSampling(',
    'unsigned Calibration::detectMotionStall(',
    'void Calibration::logStalledAxes(',
    'void Calibration::logUnsettledAxes(',
    'void Calibration::resetMotionStallTracking(',
    'bool Calibration::beginSavedAnchorMotionSettling(',
    'bool Calibration::maintainSavedAnchorHold(',
    'bool Calibration::takeSlackFunc(',
    'bool Calibration::all_axis_homed(',
    'bool Calibration::allAxisExtended(',
)


def build_production():
    calibration = (ROOT / 'FluidNC/src/Maslow/Calibration.cpp').read_text(encoding='utf-8-sig')
    machine = (ROOT / 'FluidNC/src/Maslow/Maslow.cpp').read_text(encoding='utf-8-sig')
    production = '\n'.join(
        extract_function(calibration, sig) for sig in PRODUCTION_SIGNATURES
    ) + '\n' + extract_function(machine, 'void Maslow_::stopMotors(')
    geometry = (ROOT / 'FluidNC/src/Kinematics/MaslowKinematics.cpp').read_text(encoding='utf-8-sig')
    production += '\n' + extract_function(
        geometry, 'double MaslowKinematics::compute(').replace('MaslowKinematics::', 'FieldGeometry::')
    return production

SCENARIOS = r'''
    } else if (scenario=="v1_preload_guard") {
        prepare(); begin(); finish();
        auto& c = Maslow.calibration;
        assert(c.savedAnchorHoldActive && c.currentState==READY_TO_CUT);
        auto& bl = Maslow.axis[_BL];
        const double jamPos = bl.getPosition();
        // 3 mm short saturates the hold at maxDrivePWM (800) while staying under
        // the pre-existing 5 mm / 1.5 s conflict rule.
        bl.target = jamPos + 3.0;
        c.resetMotionStallTracking();

        // Phase A: preload/sampling semantics - savedAnchorHoldActive is false.
        c.savedAnchorHoldActive = false;
        c.currentState = TAKING_SLACK;
        bool aliveA = true;
        const uint32_t phaseAStart = clockMs;
        for (int i=0;i<40 && aliveA;++i) { clockMs+=25; aliveA = c.updateApplyTensionHold(clockMs); }
        assert(aliveA);                                            // guard stays silent
        assert(clockMs - phaseAStart >= 600);                      // long enough to be a "jam"
        assert(std::fabs(bl.getMotorPower()) >= MaslowCalibrationHold::maxDrivePWM - 1.0);
        assert(std::fabs(bl.getPosition() - jamPos) < 0.4);        // physically pinned
        for (const auto& line : logs) {
            assert(line.find("MOTION_STALL")==std::string::npos);
            assert(line.find("position hold stalled")==std::string::npos);
        }

        // Phase B: the very same jam, but the Ready hold is armed -> must fire.
        c.savedAnchorHoldActive = true;
        c.currentState = READY_TO_CUT;
        c.resetMotionStallTracking();
        bool tripped = false;
        for (int i=0;i<80 && !tripped;++i) { clockMs+=25; if (!c.updateApplyTensionHold(clockMs)) tripped=true; }
        assert(tripped);
        bool stallNamed=false, stallFields=false;
        for (const auto& line : logs) {
            if (line.find("MOTION_STALL axis=BL")!=std::string::npos) {
                stallNamed=true;
                stallFields = line.find(" pwm=")!=std::string::npos
                           && line.find(" adc=")!=std::string::npos
                           && line.find(" moved_mm=")!=std::string::npos
                           && line.find(" pos=")!=std::string::npos
                           && line.find(" target=")!=std::string::npos;
            }
        }
        assert(stallNamed && stallFields);
        assert(c.currentState==EXTENDEDOUT && !c.savedAnchorHoldActive);
        assert(c.settleFailureStreak==0);        // a jam is not a precision miss
        for (const auto& a : Maslow.axis) assert(a.getMotorPower()==0);
    } else if (scenario=="v2_rebaseline") {
        auto& c = Maslow.calibration;
        // Part 1: keepReady re-bases the encoder baselines, but an immediate
        // discontinuous count jump is still a lost reference, not a transient.
        prepare(); begin(); finish();
        const uint32_t rf0 = Maslow.axis[_BL].getEncoderReadFailures();
        assert(c.currentState==READY_TO_CUT && c.savedAnchorHoldActive);
        assert(c.failApplyTension("motion endpoint did not settle", false));
        assert(c.settleFailureStreak==1 && c.savedAnchorHoldActive && c.currentState==READY_TO_CUT);
        assert(Maslow.staleMarks==0);
        assert(c.applyTensionRecovery.readFailures[_BL]==rf0);
        assert(c.applyTensionRecovery.largeSteps[_BL]==Maslow.axis[_BL].getEncoderLargeSteps());
        assert(std::fabs(c.applyTensionRecovery.startLength[_BL]-Maslow.axis[_BL].getPosition())<1e-2);
        assert(c.applyTensionFeedbackHealthy(clockMs));           // baseline is fresh -> healthy
        ++Maslow.axis[_TR].steps;                                 // a real count jump
        assert(!c.applyTensionFeedbackHealthy(clockMs));
        c.maintainSavedAnchorHold();
        assert(sys.value==State::Alarm && c.currentState==UNKNOWN && !c.all_axis_homed());
        assert(c.settleFailureStreak==0);
        assert(Maslow.staleMarks==1);

        // Part 2: staleness (>100 ms without a sample) must also alarm after a rebase.
        prepare(); begin(); finish();
        assert(c.failApplyTension("motion endpoint did not settle", false));
        assert(c.savedAnchorHoldActive && c.settleFailureStreak==1);
        Maslow.axis[_TL].fresh = false;
        assert(!c.applyTensionFeedbackHealthy(clockMs));
        c.maintainSavedAnchorHold();
        assert(sys.value==State::Alarm && c.currentState==UNKNOWN);

        // Part 3: a burst of I2C read failures beyond the transient budget alarms.
        prepare(); begin(); finish();
        assert(c.failApplyTension("motion endpoint did not settle", false));
        Maslow.axis[_BR].failures += MaslowCalibrationStability::maxTransientEncoderReadFailures + 1;
        assert(!c.applyTensionFeedbackHealthy(clockMs));
        c.maintainSavedAnchorHold();
        assert(sys.value==State::Alarm && c.currentState==UNKNOWN);

        // Part 4: the retraction-limit origin is re-taken at beginApplyTension, so
        // the keepReady startLength never governs the next tension's travel window.
        prepare(); begin(); finish();
        assert(c.failApplyTension("motion endpoint did not settle", false));
        const double before = Maslow.axis[_BL].getPosition();
        Maslow.axis[_BL].position = before - 100;                 // belt moved inward a long way
        assert(c.beginApplyTension());
        // startLength is a float baseline; 1e-2 mm proves it was re-taken here,
        // not carried from the failed keepReady (which would be 100 mm off).
        assert(std::fabs(c.applyTensionRecovery.startLength[_BL]-Maslow.axis[_BL].getPosition())<1e-2);
    } else if (scenario=="v3_jog_streak") {
        auto& c = Maslow.calibration;
        prepare(); begin(); finish();
        assert(c.currentState==READY_TO_CUT && c.savedAnchorHoldActive && c.settleFailureStreak==0);
        // Slow but real travel: ~0.88 mm/s (>= 0.4 mm per 600 ms) so the stall
        // guard must stay quiet, but never inside the 2.5 mm gate so it times out.
        auto runSettleSlow = [&]() {
            const double tgt = Maslow.axis[_BL].getTarget();
            Maslow.axis[_BL].position = tgt + 8.0;
            const uint32_t start = c.applyTensionRecovery.motionSettlingStarted;
            bool alive = true;
            while (alive && c.applyTensionRecovery.motionSettling && clockMs - start < 5000) {
                clockMs += 25;
                Maslow.axis[_BL].position -= 0.022;
                alive = c.maintainSavedAnchorHold();
            }
            assert(!c.applyTensionRecovery.motionSettling);
        };
        // ---- jog #1: a timed-out settle keeps Ready, so the next jog drives ----
        assert(c.beginSavedAnchorMotionSettling());
        runSettleSlow();
        assert(c.currentState==READY_TO_CUT);      // <-- the jog branch drives only here
        assert(c.savedAnchorHoldActive && c.settleFailureStreak==1);
        assert(Maslow.staleMarks==0);
        assert(Maslow.axis[_BL].getMotorPower()==0);
        for (const auto& line : logs) assert(line.find("MOTION_STALL")==std::string::npos);
        bool unsettledFields=false;
        for (const auto& line : logs) {
            if (line.find("MOTION_UNSETTLED axis=BL")!=std::string::npos) {
                unsettledFields = line.find(" pwm=")!=std::string::npos
                               && line.find(" adc=")!=std::string::npos
                               && line.find(" moved_mm=")!=std::string::npos
                               && line.find(" pos=")!=std::string::npos
                               && line.find(" target=")!=std::string::npos;
            }
        }
        assert(unsettledFields);

        // ---- jog #2 ----
        assert(c.beginSavedAnchorMotionSettling());                // still Ready -> real re-jog
        runSettleSlow();
        assert(c.currentState==READY_TO_CUT && c.savedAnchorHoldActive && c.settleFailureStreak==2);
        assert(Maslow.staleMarks==0);

        // ---- jog #3: the third consecutive miss voids the reference ----
        assert(c.beginSavedAnchorMotionSettling());
        runSettleSlow();
        assert(Maslow.staleMarks==1 && c.settleFailureStreak==0);
        assert(c.currentState==EXTENDEDOUT && !c.savedAnchorHoldActive);
        bool voided=false;
        for (const auto& line : logs)
            if (line.find("belt reference voided, run Retract/Extend before moving")!=std::string::npos) voided=true;
        assert(voided);

        // ---- success resets a non-zero streak back to zero ----
        prepare(); begin(); finish();
        assert(c.failApplyTension("motion endpoint did not settle", false));
        assert(c.settleFailureStreak==1);
        assert(c.beginSavedAnchorMotionSettling());
        clockMs += 50; assert(c.maintainSavedAnchorHold());         // starts the 100 ms gate
        clockMs += 120; assert(c.maintainSavedAnchorHold());       // 120 ms inside the gate
        assert(c.settleFailureStreak==0);
        assert(!c.applyTensionRecovery.motionSettling);
    } else if (scenario=="v4_stall_boundary") {
        auto& c = Maslow.calibration;
        auto& bl = Maslow.axis[_BL];
        // Pinned at the 800 hold cap, but travelling at a controlled rate.
        auto run = [&](double mmPer600ms, double* movedOut) {
            bl.position = 1000.0;
            bl.pwm = -MaslowCalibrationHold::maxDrivePWM;   // full duty: the jam premise
            c.resetMotionStallTracking();
            c.detectMotionStall(clockMs, MaslowCalibrationHold::maxDrivePWM);  // arm the window
            const double startPos = bl.position;
            const uint32_t startMs = clockMs;
            unsigned mask = 0;
            const double perTick = mmPer600ms * 25.0 / 600.0;
            while (clockMs - startMs < 625) {               // > 600 ms after arming
                clockMs += 25;
                bl.position += perTick;      // "moving" (sign is irrelevant to |delta|)
                bl.pwm = -MaslowCalibrationHold::maxDrivePWM;
                mask |= c.detectMotionStall(clockMs, MaslowCalibrationHold::maxDrivePWM);
            }
            *movedOut = bl.position - startPos;
            return mask;
        };
        double moved = 0;
        // 0.5 mm over 600 ms: slow but effective -> must NOT be judged a jam.
        unsigned fast = run(0.5, &moved);
        assert(moved >= 0.4 && fast == 0);
        // <0.4 mm over 600 ms is below the stall threshold; pin the documented
        // boundary so a later constant change cannot silently move it.
        unsigned slow = run(0.3, &moved);
        assert(moved < 0.4 && slow != 0);
        // The 2026-11-17 field case (0.032 mm in 600 ms) is unambiguously a jam.
        unsigned field = run(0.032, &moved);
        assert(field != 0);
    '''


class SettleHoldRegressionQATest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        harness = BASE_HARNESS
        assert SENTINEL in harness, 'harness dispatch sentinel moved'
        assert harness.count(SENTINEL) == 1, 'harness dispatch sentinel not unique'
        injected = harness.replace(SENTINEL, SCENARIOS + '    } else assert(false);')
        injected = injected.replace('PRODUCTION_CODE', build_production())
        cls.temp = tempfile.TemporaryDirectory(prefix='maslow-settle-qa-')
        cls.addClassCleanup(cls.temp.cleanup)
        folder = Path(cls.temp.name)
        (folder / 'Arduino.h').write_text(
            '#pragma once\n#include <cstdint>\nunsigned long millis();\n', encoding='utf-8')
        cpp = folder / 'qa.cpp'
        cls.binary = folder / ('qa.exe' if os.name == 'nt' else 'qa')
        cpp.write_text(injected, encoding='utf-8')
        subprocess.run(compiler_command(ROOT) + ['-std=c++17', '-O0',
            '-I', str(folder), '-I', str(ROOT / 'FluidNC/src/Maslow'),
            str(cpp), '-o', str(cls.binary)], check=True)

    def check(self, scenario):
        subprocess.run([str(self.binary), scenario], check=True)

    def test_v1_jam_guard_is_ready_hold_only(self):
        """Preload/sampling pinning must not trip; the Ready hold must name it."""
        self.check('v1_preload_guard')

    def test_v2_rebaseline_does_not_swallow_real_dropout(self):
        self.check('v2_rebaseline')

    def test_v3_repeated_jogs_do_not_accumulate_and_streak_counts(self):
        self.check('v3_jog_streak')

    def test_v4_stall_threshold_boundary_and_log_fields(self):
        self.check('v4_stall_boundary')


class ReverseRegressionInvariantsTest(unittest.TestCase):
    """Static proof that the fix left the jog / motion / comply paths alone."""

    @classmethod
    def setUpClass(cls):
        cls.motor = (ROOT / 'FluidNC/src/Maslow/MotorUnit.cpp').read_text(encoding='utf-8-sig')
        cls.calib = (ROOT / 'FluidNC/src/Maslow/Calibration.cpp').read_text(encoding='utf-8-sig')
        cls.machine = (ROOT / 'FluidNC/src/Maslow/Maslow.cpp').read_text(encoding='utf-8-sig')
        cls.stability = (ROOT / 'FluidNC/src/Maslow/CalibrationStabilityWindow.h').read_text(encoding='utf-8-sig')

    def fn(self, source, signature):
        return extract_function(source, signature)

    def test_thresholds_are_unchanged(self):
        self.assertRegex(self.stability, r'maxSettleErrorMm\s*=\s*2\.5f')
        self.assertRegex(self.stability, r'motionSettleTimeoutMs\s*=\s*4000')
        self.assertRegex(self.stability, r'stallWindowMs\s*=\s*600')
        self.assertRegex(self.stability, r'stallMinMotionMm\s*=\s*0\.4')

    def test_motion_and_jog_loop_is_still_pure_proportional(self):
        motion = self.fn(self.motor, 'bool MotorUnit::recomputeMotionPID(')
        self.assertIn('driveForEffort(effort, 1023.0)', motion)   # unchanged motion authority
        self.assertNotIn('assist', motion)                        # no breakaway in jog/motion
        jog = self.fn(self.motor, 'double MotorUnit::recomputePID(')
        self.assertIn('positionPID.getOutput', jog)
        self.assertIn('motor.runAtPWM(_commandPWM)', jog)
        self.assertNotIn('assist', jog)

    def test_comply_keeps_old_release_behaviour(self):
        comply = self.fn(self.motor, 'bool MotorUnit::comply(')
        self.assertNotIn('250', comply)                 # no reintroduced 250 PWM floor
        self.assertNotIn('no progress', comply)         # no reintroduced 3 s abort
        self.assertNotIn('3 second', comply)

    def test_settle_hold_state_is_cleared_on_every_reuse_path(self):
        for signature in (
                'double MotorUnit::recomputePID(',
                'bool MotorUnit::recomputeMotionPID(',
                'void MotorUnit::stop(',
                'void MotorUnit::resetPID('):
            body = self.fn(self.motor, signature)
            self.assertTrue('settleHold.reset()' in body or 'resetSettleHold' in body,
                            f'{signature} does not clear the settle controller')
        self.assertIn('settleHold.reset()', self.fn(self.motor, 'void MotorUnit::resetSettleHold('))
        # A fresh settle attempt resets the per-arm controller before it drives.
        settle = self.fn(self.calib, 'bool Calibration::beginSavedAnchorMotionSettling(')
        self.assertIn('resetSettleHold()', settle)

    def test_settle_profile_does_not_leak_into_the_hold_profile(self):
        hold = (ROOT / 'FluidNC/src/Maslow/CalibrationHoldController.h').read_text(encoding='utf-8-sig')
        self.assertRegex(hold, r'constexpr\s+Profile\s+settleProfile\{[^}]*1023\.0')
        # The three-argument update() is the hold profile (old behaviour).
        self.assertRegex(hold, r'return update\(now, position, target, holdProfile\);')

    def test_jog_drives_only_in_ready_to_cut(self):
        # This is the structural reason a kept Ready hold lets the next jog drive:
        # Maslow.cpp calls recomputePID() only inside the READY_TO_CUT branch.
        self.assertRegex(self.machine, r'if \(calibration\.currentState == READY_TO_CUT\)\s*\{\s*Maslow\.recomputePID\(\);')

    def test_retraction_limit_origin_is_re_taken_on_each_tension(self):
        # takeSlackFunc compares against recovery.startLength; beginApplyTension
        # overwrites it from the live position every time a tension starts, so a
        # keepReady re-base (which stores startLength too) never becomes the
        # origin of the next tension's belt-retraction limit.
        take = self.fn(self.calib, 'bool Calibration::takeSlackFunc(')
        self.assertIn('recovery.startLength[arm] - raw[arm] > applyTensionBeltRetractionLimitMm', take)
        begin = self.fn(self.calib, 'bool Calibration::beginApplyTension(')
        self.assertRegex(begin, r'next\.startLength\[arm\] = length')

    def test_preload_never_reaches_the_jam_guard(self):
        # takeSlackFunc reaches updateApplyTensionHold only in the sampling phase,
        # i.e. after the preload branch has already returned.  The jam guard also
        # requires savedAnchorHoldActive, which beginApplyTension clears.
        take = self.fn(self.calib, 'bool Calibration::takeSlackFunc(')
        preload = take.index('if (!recovery.sampling) {')
        sampling_hold = take.index('if (!updateApplyTensionHold(now)) return true;')
        self.assertLess(preload, sampling_hold)
        begin = self.fn(self.calib, 'bool Calibration::beginApplyTension(')
        self.assertRegex(begin, r'savedAnchorHoldActive\s*=\s*false')
        guard = self.fn(self.calib, 'bool Calibration::updateApplyTensionHold(')
        self.assertRegex(guard, r'if \(savedAnchorHoldActive\) \{[\s\S]*detectMotionStall\(')


if __name__ == '__main__':
    unittest.main()
