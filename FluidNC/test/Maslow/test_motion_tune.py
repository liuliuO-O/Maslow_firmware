"""Pin the motion loop's default behaviour and the $MTUNE plumbing.

2026-11-17 13:35 (real machine, build 114fc7a): whole-machine vibration, X drift
during a Y-only 100 mm jog, worse on diagonals.  The response is to make the jog
loop measurable and tunable at runtime instead of guessing new gains.

The hard requirement for that work is that a flashed build with no commands sent
must behave EXACTLY like the previous build.  This test proves it numerically:
with MotionTune at its defaults, MotorUnit::recomputeMotionPID() reproduces the
pre-change expression bit for bit, and the extra $MTUNE terms are provably inert.
"""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

from test_calibration_bootstrap import compiler_command, extract_function

ROOT = Path(__file__).resolve().parents[3]


class MotionTuneTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        header = (ROOT / 'FluidNC/src/Maslow/MotorUnit.h').read_text(encoding='utf-8-sig')
        machine_header = (ROOT / 'FluidNC/src/Maslow/Maslow.h').read_text(encoding='utf-8-sig')
        source = (ROOT / 'FluidNC/src/Maslow/MotorUnit.cpp').read_text(encoding='utf-8-sig')
        settings = (ROOT / 'FluidNC/src/ProcessSettings.cpp').read_text(encoding='utf-8-sig')
        machine = (ROOT / 'FluidNC/src/Maslow/Maslow.cpp').read_text(encoding='utf-8-sig')

        # The struct, the parse-result enum and the parser are compiled from the
        # real header, so the defaults and the accepted ranges it pins are the
        # shipped ones and not a copy that can drift.
        decls = '\n'.join((
            extract_function(header, 'enum class MotionTuneParse') + ';',
            extract_function(header, 'struct MotionTune {') + ';',
            extract_function(header, 'inline MotionTuneParse parseMotionTune('),
        ))
        motion = extract_function(source, 'bool MotorUnit::recomputeMotionPID(')
        # The $MTRACE window accumulators are new logic (a sign-flip counter that
        # has to survive 250 Hz sampling and frame boundaries), so they are
        # compiled and driven here instead of only being grepped as text.
        window = '\n'.join((
            extract_function(machine, 'void Maslow_::resetMotionTraceWindow('),
            extract_function(machine, 'void Maslow_::accumulateMotionTraceWindow('),
        ))
        window_decls = WINDOW_MOCK + '\n' + window + '\nMaslow_ windowProbe;\n'

        cls.temp = tempfile.TemporaryDirectory(prefix='maslow-motion-tune-')
        cls.addClassCleanup(cls.temp.cleanup)
        folder = Path(cls.temp.name)
        cpp = folder / 'tune.cpp'
        cls.binary = folder / ('tune.exe' if os.name == 'nt' else 'tune')
        cpp.write_text(
            HARNESS.replace('TUNE_DECLS', decls).replace('MOTION_BODY', motion)
                   .replace('WINDOW_DECLS', window_decls),
            encoding='utf-8')
        subprocess.run(compiler_command(ROOT) + ['-std=c++17', '-O0',
            '-I', str(ROOT / 'FluidNC/src/Maslow'), str(cpp), '-o', str(cls.binary)], check=True)

        cls.settings = settings
        cls.machine = machine
        cls.HEADER = machine_header

    def test_default_loop_is_bit_identical_to_the_previous_build(self):
        # The C++ harness asserts this itself; running the binary is the check.
        subprocess.run([str(self.binary)], check=True)

    def test_commands_are_registered_and_the_banner_stops_lying(self):
        for needed in ('maslow_mtune', 'maslow_mjog', 'maslow_mtrace',
                       '"MTUNE"', '"MJOG"', '"MTRACE"'):
            self.assertIn(needed, self.settings)
        # $MTUNE must echo, and must refuse while not idle.
        self.assertIn('motionCommandNeedsIdle("MTUNE")', self.settings)
        self.assertIn('motionCommandNeedsIdle("MJOG")', self.settings)
        # Ranges documented in the handler (reject, never half-apply).
        for bound in ('kp 范围 20~1000', 'kd 范围 0~200', 'deadband 范围 0~2',
                      'slew 范围 0~20000', '$MJOG 范围 100~4000'):
            self.assertIn(bound, self.settings)
        # kp=0 must be refused with a reason, not silently accepted.
        self.assertIn('会完全不出力', self.settings)
        # The old banner promised "motion-trace-r1" with no implementation behind
        # it.  It must now name the real command.
        self.assertNotIn('motion-trace-r1', self.machine)
        self.assertIn('$MTRACE=1', self.machine)
        self.assertIn('serviceMotionTrace', self.machine)
        self.assertIn('MOTION_STATS', self.machine)
        self.assertIn('MOTION_TRACE ms=', self.machine)
        # 2026-11-17: a 10 Hz frame rate aliases the 250 Hz loop, so each frame now
        # carries windows statistics accumulated at loop rate, and the frame rate
        # is configurable.
        for windowed in ('rev=', 'errmin=', 'errmax=', 'pwmmax=', 'win_ms='):
            self.assertIn(windowed, self.machine)
        self.assertIn('accumulateMotionTraceWindow', self.machine)
        self.assertIn('resetMotionTraceWindow', self.machine)
        # $MTRACE=<hz>: 5..250, plus "max"; the echo names rate and frame cap.
        for name, value in (('TRACE_MIN_RATE_HZ', 5), ('TRACE_MAX_RATE_HZ', 250),
                            ('TRACE_FRAMES_DENSE', 400), ('TRACE_FRAMES_LEGACY', 200)):
            self.assertRegex(self.HEADER, name + r'\s*=\s*' + str(value) + r'\b')
        self.assertIn('rate=', self.settings)
        self.assertIn('frames=', self.settings)
        self.assertIn('$MTRACE 采样率范围 5~250', self.settings)
        self.assertIn('"max"', self.settings)


WINDOW_MOCK = r'''
// Minimal stand-in for Maslow_ so the real window-accumulator bodies can be
// compiled: only the members those two functions touch are declared, with the
// same names and types as Maslow.h.
enum { _TL = 0, _TR = 1, _BL = 2, _BR = 3, ARM_COUNT = 4 };

struct Axis {
    double err = 0.0, pwm = 0.0;
    double getPositionError() const { return err; }
    double getMotorPower() const { return pwm; }
};

struct Maslow_ {
    Axis     axis[ARM_COUNT];
    int8_t   tracePwmSign[ARM_COUNT]  = {};
    uint16_t traceRev[ARM_COUNT]      = {};
    double   traceErrMin[ARM_COUNT]   = {};
    double   traceErrMax[ARM_COUNT]   = {};
    double   tracePwmPeak[ARM_COUNT]  = {};
    bool     traceWindowFresh         = true;
    void     accumulateMotionTraceWindow();
    void     resetMotionTraceWindow();
};
'''


HARNESS = r'''
#include "CalibrationHoldController.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

uint32_t clockMs = 0;
unsigned long millis() { return clockMs; }

TUNE_DECLS

MotionTune motionTune;

struct Driver {
    long pwm = 0;
    void runAtPWMDirect(long p) { pwm = p; }
    void stop() { pwm = 0; }
};
// MiniPID with P=300, I=0, D=0, F=0, output limits +/-1023 (MotorUnit::begin).
struct PID {
    double getOutput(double actual, double setpoint) {
        return std::clamp(300.0 * (setpoint - actual), -1023.0, 1023.0);
    }
    void reset() {}
};

class MotorUnit {
public:
    Driver motor;
    PID    positionPID;
    MaslowCalibrationHold::Controller calibrationHold;
    MaslowCalibrationHold::Controller settleHold;
    uint32_t encoderSampleSequence = 1, encoderSampleMillis = 0;
    uint32_t calibrationHoldSequence = 0, settleHoldSequence = 0, motionPIDSequence = 0;
    bool     motionSampleValid = false;
    uint32_t motionSampleMillis = 0;
    double   motionSamplePosition = 0, motionSampleSetpoint = 0;
    double   motionVelocity = 0, motionSetpointVelocity = 0;
    double   actual = 0, setpoint = 0, _commandPWM = 0;
    // Mirror the production stall-recovery fields referenced by recomputeMotionPID().
    uint32_t unloadUntilMs = 0, rampStartMs = 0, rampUntilMs = 0;
    bool stallUnloadActive(uint32_t now) const { return static_cast<int32_t>(unloadUntilMs - now) > 0; }

    double getPosition() { return actual; }
    bool hasFreshEncoderFeedback(uint32_t now) const { return now - encoderSampleMillis <= 100; }
    void stop() { _commandPWM = 0; motor.stop(); }
    bool recomputeMotionPID();
};

MOTION_BODY

WINDOW_DECLS

// The pre-change computation, copied verbatim from the build that shipped as
// 114fc7a (MiniPID P-only output -> driveForEffort with the +75 term).
static long legacyOutput(double error, bool boost) {
    const double effort = std::clamp(300.0 * error, -1023.0, 1023.0);
    const double add    = boost ? 75.0 * std::clamp(effort / 150.0, -1.0, 1.0) : 0.0;
    return std::lround(std::clamp(effort * (948.0 / 1023.0) + add, -1023.0, 1023.0));
}

static void sample(MotorUnit& u, int& counter) {
    ++counter;
    clockMs += 4;
    u.encoderSampleMillis = clockMs;
    ++u.encoderSampleSequence;
}

int main() {
    // (1) Shipped defaults are the historical ones.
    {
        MotionTune d;
        assert(d.kp == 300.0 && d.kd == 0.0 && d.deadbandMm == 0.0 && d.slewPwmPerSecond == 0.0);
        assert(d.kff == 0.0 && d.boost == true && d.isDefault());
    }

    // (2) Default behaviour is bit-identical to the previous build, including the
    //     +75 boost discontinuity around zero error and the +-1023 clamps.
    {
        motionTune = MotionTune{};
        MotorUnit u;
        assert(motionTune.isDefault());
        int n = 0;
        for (double error = -5.0; error <= 5.0; error += 0.0037) {
            u.actual   = 12.5 - error;
            u.setpoint = 12.5;
            sample(u, n);
            assert(u.recomputeMotionPID());
            assert(u.motor.pwm == legacyOutput(error, true));
            assert(u._commandPWM == u.motor.pwm);
        }
        // Exact zero and the +-150 PWM knee of the boost term.
        for (double error : {0.0, 1e-9, -1e-9, 0.5, -0.5, 3.41, -3.41, 3.5, -3.5}) {
            u.actual   = -7.0 - error;
            u.setpoint = -7.0;
            sample(u, n);
            assert(u.recomputeMotionPID());
            assert(u.motor.pwm == legacyOutput(error, true));
        }
        // The per-sample history is recorded but never used while default: a
        // moving belt with kd=0 must still produce the pure P output.
        u.actual = 0.0; u.setpoint = 1.0;
        sample(u, n);
        assert(u.recomputeMotionPID());
        u.actual = 0.4;
        sample(u, n);
        assert(u.recomputeMotionPID());
        assert(u.motionVelocity > 0.0);
        assert(u.motor.pwm == legacyOutput(0.6, true));
    }

    // (3) The tuned path with kd=deadband=slew=0 differs from the default path
    //     only by the boost switch, i.e. it is the same P law.  The sweep stops at
    //     3.4 mm because MiniPID clamps its own output to +-1023 (so it reaches
    //     driveForEffort as 1023, i.e. 948 PWM) while the tuned path hands over the
    //     raw kp*error and lets driveForEffort clamp once (1023 PWM).  That is
    //     deliberate extra authority at large errors, not a regression: the
    //     default path is untouched and is covered bit-exactly by case (2).
    {
        motionTune          = MotionTune{};
        motionTune.boost    = false;
        assert(!motionTune.isDefault());
        MotorUnit u;
        int n = 0;
        for (double error = -3.4; error <= 3.4; error += 0.0031) {
            u.actual   = 100.0 - error;
            u.setpoint = 100.0;
            sample(u, n);
            assert(u.recomputeMotionPID());
            assert(u.motor.pwm == legacyOutput(error, false));
        }
        // Boost really is worth up to 75 PWM near zero error.
        motionTune.boost = true;
        u.actual = 0.5; u.setpoint = 0.0;
        sample(u, n);
        assert(u.recomputeMotionPID());
        const long withBoost = u.motor.pwm;
        motionTune.boost = false;
        sample(u, n);
        assert(u.recomputeMotionPID());
        assert(std::abs(withBoost - u.motor.pwm) == 75);
    }

    // (4) kp is honoured as PWM per mm.
    {
        motionTune           = MotionTune{};
        motionTune.kp        = 400.0;
        MotorUnit u;
        int n = 0;
        u.actual = 1.0; u.setpoint = 0.0;
        sample(u, n);
        assert(u.recomputeMotionPID());
        assert(u.motor.pwm == -std::lround(400.0 * (948.0 / 1023.0) + 75.0));
    }

    // (5) kd damps on the measured belt speed, not on the error.
    {
        motionTune    = MotionTune{};
        motionTune.kd = 50.0;
        MotorUnit u;
        int n = 0;
        u.actual = 0.0; u.setpoint = 0.0;
        sample(u, n);
        assert(u.recomputeMotionPID());          // first sample: no velocity yet
        u.actual = 0.02;                          // 0.02 mm in 4 ms = 5 mm/s
        sample(u, n);
        assert(u.recomputeMotionPID());
        const double expected = std::lround(std::clamp(
            (300.0 * (0.0 - 0.02) - 50.0 * 5.0) * (948.0 / 1023.0) - 75.0, -1023.0, 1023.0));
        assert(u.motor.pwm == expected);
        assert(u.motor.pwm < 0);                 // damping pulls against the motion
        assert(u.motionVelocity > 4.0 && u.motionVelocity < 6.0);
    }

    // (6) deadband holds the present duty and stops re-writing the output.
    {
        motionTune              = MotionTune{};
        motionTune.deadbandMm   = 0.5;
        MotorUnit u;
        int n = 0;
        u.actual = 10.3; u.setpoint = 10.0;      // 0.3 mm inside the band
        sample(u, n);
        u._commandPWM = 777;
        u.motor.pwm   = 777;
        assert(u.recomputeMotionPID());
        assert(u._commandPWM == 777 && u.motor.pwm == 777);
        u.actual = 9.0;                          // 1 mm outside: normal output again
        sample(u, n);
        assert(u.recomputeMotionPID());
        assert(u._commandPWM == legacyOutput(1.0, true));
    }

    // (7) slew limits the per-sample change of the duty.
    {
        motionTune                   = MotionTune{};
        motionTune.slewPwmPerSecond  = 1000.0;   // 4 PWM per 4 ms sample
        MotorUnit u;
        int n = 0;
        u.actual = 5.0; u.setpoint = 0.0;
        sample(u, n);
        assert(u.recomputeMotionPID());
        assert(u.motor.pwm == -4);
        sample(u, n);
        assert(u.recomputeMotionPID());
        assert(u.motor.pwm == -8);
        for (int i = 0; i < 40; ++i) { sample(u, n); assert(u.recomputeMotionPID()); }
        assert(u.motor.pwm < -160 && u.motor.pwm >= -1023);
    }

    // (8) $MTUNE=default returns to the historical loop.
    {
        motionTune        = MotionTune{};
        motionTune.kp     = 111.0;
        motionTune.kd     = 7.0;
        motionTune.boost  = false;
        assert(!motionTune.isDefault());
        motionTune = MotionTune{};
        assert(motionTune.isDefault());
        MotorUnit u;
        int n = 0;
        u.actual = 2.0; u.setpoint = 0.0;
        sample(u, n);
        assert(u.recomputeMotionPID());
        assert(u.motor.pwm == legacyOutput(-2.0, true));
    }

    // (9) $MTUNE parsing: reject without half-applying, accept the documented
    //     forms, and keep "default" == the shipped loop.
    {
        MotionTune t;
        t.kp = 250.0;  // pre-existing non-default state that must survive a reject
        // Wrong arity and non-numeric values.
        assert(parseMotionTune("", t) == MotionTuneParse::BadFormat);
        assert(parseMotionTune("300,0,0", t) == MotionTuneParse::BadFormat);
        assert(parseMotionTune("300,0,0,0,0,0", t) == MotionTuneParse::BadFormat);
        assert(parseMotionTune("abc,0,0,0", t) == MotionTuneParse::BadFormat);
        assert(parseMotionTune("300,,0,0", t) == MotionTuneParse::BadFormat);
        assert(parseMotionTune("300,0,0,0x", t) == MotionTuneParse::BadFormat);
        assert(t.kp == 250.0 && t.kd == 0.0);  // nothing applied
        // Out of range, one field at a time.
        assert(parseMotionTune("1001,0,0,0", t) == MotionTuneParse::KpRange);
        assert(parseMotionTune("-1,0,0,0", t) == MotionTuneParse::KpRange);
        // kp=0 (and anything under 20) is refused: no force, no message, and the
        // operator sees a jog that silently does nothing.  2026-11-17 review.
        assert(parseMotionTune("0,0,0,0", t) == MotionTuneParse::KpRange);
        assert(parseMotionTune("19.9,0,0,0", t) == MotionTuneParse::KpRange);
        assert(parseMotionTune("300,201,0,0", t) == MotionTuneParse::KdRange);
        assert(parseMotionTune("300,0,2.1,0", t) == MotionTuneParse::DeadbandRange);
        assert(parseMotionTune("300,0,0,20001", t) == MotionTuneParse::SlewRange);
        assert(parseMotionTune("300,0,0,0,2001", t) == MotionTuneParse::KffRange);
        assert(t.kp == 250.0 && t.kd == 0.0 && t.deadbandMm == 0.0);  // still untouched
        // Valid forms.
        assert(parseMotionTune("400,20,0.15,5000", t) == MotionTuneParse::Ok);
        assert(t.kp == 400.0 && t.kd == 20.0 && t.deadbandMm == 0.15 && t.slewPwmPerSecond == 5000.0);
        assert(t.kff == 0.0 && t.boost == true);
        assert(parseMotionTune("400,20,0.15,5000,7.5", t) == MotionTuneParse::Ok);
        assert(t.kff == 7.5);
        assert(parseMotionTune("boost,0", t) == MotionTuneParse::Ok && t.boost == false);
        assert(parseMotionTune("boost,1", t) == MotionTuneParse::Ok && t.boost == true);
        assert(parseMotionTune("boost,2", t) == MotionTuneParse::BadFormat);
        assert(parseMotionTune("default", t) == MotionTuneParse::Ok);
        assert(t.isDefault());
        // Boundaries are inclusive.  kp=20 is the lowest accepted gain; kd/slew
        // may still be 0, since those only remove damping/ramping, not force.
        assert(parseMotionTune("20,0,0,0", t) == MotionTuneParse::Ok && t.kp == 20.0);
        assert(parseMotionTune("1000,200,2,20000", t) == MotionTuneParse::Ok);
        assert(parseMotionTune("300,0,0,0,2000", t) == MotionTuneParse::Ok);
        // The 4-field form sets exactly those four: the reserved kff keeps its
        // value, and only "default" clears it.
        assert(parseMotionTune("300,0,0,0", t) == MotionTuneParse::Ok && t.kff == 2000.0);
        assert(parseMotionTune("default", t) == MotionTuneParse::Ok && t.isDefault());
    }

    // (10) MOTION_TRACE window statistics: rev counts PWM sign changes across
    //      zero (the aliasing-proof dither measure), errmin/errmax keep the
    //      extremes reached inside the frame, pwmmax the peak output.
    {
        windowProbe.resetMotionTraceWindow();
        assert(windowProbe.traceWindowFresh);
        for (int arm = 0; arm < 4; ++arm) assert(windowProbe.traceRev[arm] == 0);

        // PWM 0 -> 0: no invented flip, and the first pass seeds the extremes.
        windowProbe.axis[0].pwm = 0;
        windowProbe.axis[0].err = 1.5;
        windowProbe.accumulateMotionTraceWindow();
        assert(!windowProbe.traceWindowFresh);
        assert(windowProbe.traceRev[0] == 0);
        assert(windowProbe.traceErrMin[0] == 1.5 && windowProbe.traceErrMax[0] == 1.5);

        // First non-zero output after the reset must not count as a flip.
        windowProbe.axis[0].pwm = 800;
        windowProbe.axis[0].err = 2.5;
        windowProbe.accumulateMotionTraceWindow();
        assert(windowProbe.traceRev[0] == 0);
        assert(windowProbe.traceErrMax[0] == 2.5 && windowProbe.traceErrMin[0] == 1.5);
        assert(windowProbe.tracePwmPeak[0] == 800.0);

        // +800 -> -800 is one flip; a zero sample in between must not add another.
        windowProbe.axis[0].pwm = -800;
        windowProbe.axis[0].err = -0.75;
        windowProbe.accumulateMotionTraceWindow();
        assert(windowProbe.traceRev[0] == 1);
        assert(windowProbe.traceErrMin[0] == -0.75);
        assert(windowProbe.tracePwmPeak[0] == 800.0);
        windowProbe.axis[0].pwm = 0;
        windowProbe.accumulateMotionTraceWindow();
        assert(windowProbe.traceRev[0] == 1);
        windowProbe.axis[0].pwm = 600;
        windowProbe.accumulateMotionTraceWindow();
        assert(windowProbe.traceRev[0] == 2);

        // Axes are independent: only axis 0 was driven above.
        for (int arm = 1; arm < 4; ++arm) assert(windowProbe.traceRev[arm] == 0);

        // resetMotionTraceWindow() seeds the sign from the live output, so a
        // frame boundary in the middle of a dither cannot fabricate a flip.
        windowProbe.resetMotionTraceWindow();
        assert(windowProbe.tracePwmSign[0] == 1);
        assert(windowProbe.traceWindowFresh);
        windowProbe.axis[0].pwm = 700;
        windowProbe.accumulateMotionTraceWindow();
        assert(windowProbe.traceRev[0] == 0);
    }

    std::printf("PASS motion loop defaults, kp/kd/deadband/slew/boost and $MTUNE=default\n");
    std::printf("PASS MOTION_TRACE window statistics (rev/errmin/errmax/pwmmax)\n");
    return 0;
}
'''

if __name__ == '__main__':
    unittest.main()
