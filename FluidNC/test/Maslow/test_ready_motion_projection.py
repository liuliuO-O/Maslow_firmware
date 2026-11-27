"""Host checks for four-belt READY Cartesian projection and common PWM scaling."""

from pathlib import Path
import os
import subprocess
import tempfile
import unittest


class ReadyMotionProjectionTest(unittest.TestCase):
    def test_production_header_math_and_dispatch_contract(self):
        root = Path(os.environ.get("MASLOW_SOURCE_ROOT", Path(__file__).resolve().parents[3]))
        compiler = Path(os.environ.get("CXX", root / ".pio/host-tools/ziglang/zig.exe"))
        command = [str(compiler)] + (["c++"] if compiler.stem.lower() == "zig" else [])

        harness = r'''
#include <cmath>
#include <cstdlib>
#include <iostream>
#include "ReadyMotionCoordinator.h"

void check(bool ok, const char* message) {
    if (!ok) { std::cerr << "FAIL " << message << "\n"; std::exit(2); }
}

int main() {
    // X/Y reachable motion plus an impossible equal-length residual. The four
    // independent P loops would chase all four raw errors; projection must not.
    const double jacobian[4][3] = {
        {-1,  1, 0}, { 1,  1, 0}, {-1, -1, 0}, { 1, -1, 0}
    };
    const double actual[4] = {0, 0, 0, 0};
    const double target[4] = {0, 4, 6, 10}; // 5*ones + 2*x - 3*y
    auto result = ReadyMotionCoordinator::compute(actual, target, jacobian, 100, 1023, 0);
    check(result.valid && result.rank == 2, "fixed-Z projection rank");
    const double expected[4] = {-5, -1, 1, 5};
    for (int i = 0; i < 4; ++i) {
        check(std::fabs(result.rawError[i] - target[i]) < 1e-9, "raw error diagnostic changed");
        check(std::fabs(result.projectedError[i] - expected[i]) < 1e-9, "unreachable residual not removed");
        check(std::fabs(result.residual[i] - 5) < 1e-9, "residual diagnostic changed");
    }
    check(std::fabs(result.rawRms - std::sqrt(38.0)) < 1e-9, "raw RMS diagnostic changed");
    check(std::fabs(result.projectedRms - std::sqrt(13.0)) < 1e-9, "projected RMS diagnostic changed");
    check(std::fabs(result.residualRms - 5.0) < 1e-9, "residual RMS diagnostic changed");
    check(std::fabs(result.retainedRatio - std::sqrt(13.0 / 38.0)) < 1e-9, "retained ratio diagnostic changed");

    // A large request must scale every channel by one factor. Independent
    // clipping would turn 4:2:1 into 1:1:1 and break the Cartesian direction.
    const double largeTarget[4] = {-40, -20, 20, 40};
    result = ReadyMotionCoordinator::compute(actual, largeTarget, jacobian, 300, 1023, 0);
    check(result.valid && result.commonScale < 1, "common limiter did not engage");
    check(std::fabs(result.duty[0] + 1023) < 1e-9, "largest channel not limited");
    check(std::fabs(result.duty[1] + 511.5) < 1e-9, "negative duty ratio changed");
    check(std::fabs(result.duty[2] - 511.5) < 1e-9, "positive duty ratio changed");
    check(std::fabs(result.duty[3] - 1023) < 1e-9, "largest positive channel not limited");

    // A non-degenerate Z derivative adds the third reachable dimension.
    const double xyzJacobian[4][3] = {
        {-1,  1, .1}, { 1,  1, .2}, {-1, -1, .3}, { 1, -1, .4}
    };
    const double xyzTarget[4] = {.1, .2, .3, .4};
    result = ReadyMotionCoordinator::compute(actual, xyzTarget, xyzJacobian, 100, 1023, 0);
    check(result.valid && result.rank == 3, "XYZ projection rank");
    for (int i = 0; i < 4; ++i) check(std::fabs(result.projectedError[i] - xyzTarget[i]) < 1e-9, "reachable Z removed");

    std::cout << "PASS coordinated READY projection, residual rejection, and common PWM scaling\n";
}
'''
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / "ready_projection.cpp"
            exe = Path(directory) / "ready_projection.exe"
            cpp.write_text(harness, encoding="utf-8")
            subprocess.run(
                command + ["-std=c++17", "-O0", "-I", str(root / "FluidNC/src/Maslow"), str(cpp), "-o", str(exe)],
                check=True,
            )
            subprocess.run([str(exe)], check=True)

        maslow = (root / "FluidNC/src/Maslow/Maslow.cpp").read_text(encoding="utf-8-sig")
        motor = (root / "FluidNC/src/Maslow/MotorUnit.cpp").read_text(encoding="utf-8-sig")
        self.assertIn("recomputeCoordinatedPID(beltLength, zPosition)", maslow)
        self.assertIn("ReadyMotionCoordinator::compute(actual, target, jacobian)", maslow)
        self.assertIn("axis[arm].driveCoordinatedPWM(coordinated.duty[arm])", maslow)
        self.assertIn("readyProjectedError[i]", maslow)
        self.assertIn('log_info("READY_GATE 门控 时间ms="', maslow)
        self.assertIn('log_info("READY_COORD 协调总览 时间ms="', maslow)
        self.assertIn('log_info("READY_AXIS 分轴数据 列=', maslow)
        self.assertIn("目标反解RMS=", maslow)
        self.assertIn("目标推进掩码=", maslow)
        self.assertIn("readyEffectiveBridgeDuty", maslow)
        self.assertIn("double MotorUnit::driveCoordinatedPWM", motor)


if __name__ == "__main__":
    unittest.main()
