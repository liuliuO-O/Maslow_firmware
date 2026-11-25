"""Contract checks for the READY_TO_CUT-only motion loop.

These are source-level invariants: the ready loop must restore the proven
11/18 breakaway/stall-recovery behaviour as *added* code, without ever
touching the calibration assets or the shared pure-P loop.
"""
from pathlib import Path
import unittest


class ReadyMotionContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = Path(__file__).resolve().parents[3]
        cls.src = cls.root / "FluidNC/src/Maslow"

        def read(name):
            return (cls.src / name).read_text(encoding="utf-8-sig")

        cls.motor_h = read("MotorUnit.h")
        cls.motor_cpp = read("MotorUnit.cpp")
        cls.dc_h = read("DCMotor.h")
        cls.dc_cpp = read("DCMotor.cpp")
        cls.maslow = read("Maslow.cpp")
        cls.calibration = read("Calibration.cpp") + read("Calibration.h")
        cls.hold = read("CalibrationHoldController.h")

    def test_ready_loop_is_an_addition_not_a_replacement(self):
        self.assertIn("bool     recomputeReadyPID();", self.motor_h)
        self.assertIn("bool MotorUnit::recomputeReadyPID()", self.motor_cpp)
        self.assertIn("void MotorUnit::beginReadyUnload", self.motor_cpp)
        self.assertIn("void MotorUnit::finishReadyUnload", self.motor_cpp)
        self.assertIn("bool MotorUnit::readyUnloadActive", self.motor_cpp)
        # The shared loop must remain a pure P loop on positionPID.
        self.assertIn("#define P 300", self.motor_cpp)
        self.assertIn("_commandPWM = positionPID.getOutput(getPosition(), setpoint);", self.motor_cpp)
        self.assertIn("motor.runAtPWM(_commandPWM);", self.motor_cpp)
        # Unloading must only reset the ready PID, never the shared one.
        unload = self.motor_cpp.split("void MotorUnit::beginReadyUnload", 1)[1].split("void MotorUnit::finishReadyUnload", 1)[0]
        self.assertIn("readyPositionPID.reset();", unload)
        self.assertNotIn("positionPID.reset();", unload)

    def test_dispatch_only_in_ready_state(self):
        dispatch = self.maslow.split("void Maslow_::recomputePID()", 1)[1].split("digitalWrite(coolingFanPin", 1)[0]
        self.assertIn("if (calibration.currentState == READY_TO_CUT)", dispatch)
        self.assertIn("axis[_BL].recomputeReadyPID();", dispatch)
        self.assertIn("} else {", dispatch)
        self.assertIn("axis[_BL].recomputePID();", dispatch)

    def test_firing_guards_removed_but_diagnostics_kept(self):
        self.assertNotIn("Ready encoder feedback expired on", self.maslow)
        self.assertNotIn("const bool readyJog =", self.maslow)
        self.assertIn("READY_TRACK state=", self.maslow)
        cycle_only = '(abs(axis[i].getPositionError()) > 15) && (sys.state() == State::Cycle)'
        self.assertIn(cycle_only, self.maslow)

    def test_recovery_parameters(self):
        self.assertIn("stallPwm            = 950.0", self.motor_h)
        self.assertIn("stallWindowMs       = 600.0", self.motor_h)
        self.assertIn("stallMotionMm       = 0.40", self.motor_h)
        self.assertIn("maxRecoveryAttempts = 2", self.motor_h)
        self.assertIn("recoveryWindowMs = 2800", self.motor_h)
        self.assertIn("readyTune.deadbandMm", self.motor_cpp)
        self.assertIn("readyTune.slewPwmPerSecond", self.motor_cpp)
        self.assertIn("encoderDiagnosticLastTime", self.motor_cpp)

    def test_drive_path_and_calibration_isolation(self):
        self.assertIn("void   runAtPWMDirect(long signed_speed);", self.dc_h)
        self.assertIn("void DCMotor::runAtPWMDirect(long signed_speed)", self.dc_cpp)
        self.assertIn("motor.runAtPWMDirect(static_cast<long>(_commandPWM));", self.motor_cpp)
        # runAtPWM()'s zero-speed branch must be preserved verbatim.
        self.assertIn("if (signed_speed == 0) {\n        ledcWrite(_channel1, 0);\n        ledcWrite(_channel2, 0);\n        return;\n    }", self.dc_cpp)
        # No ready-specific symbol may leak into any calibration asset.
        for token in ("recomputeReadyPID", "readyTune", "runAtPWMDirect", "readyUnload"):
            self.assertNotIn(token, self.calibration)
            self.assertNotIn(token, self.hold)


if __name__ == "__main__":
    unittest.main()
