"""用串口 48、54 的 CLBM 记录回放生产 LM 求解器。"""

from pathlib import Path
import subprocess
import tempfile
import unittest

from host_compiler import compiler_command, executable
from test_spider_v2_feedback import FIRMWARE, production_methods


class CalibrationFitTest(unittest.TestCase):
    def test_six_point_fit_acceptance_and_diagnostics(self):
        source = (FIRMWARE / 'Calibration.cpp').read_text(encoding='utf-8-sig')
        helpers = source[source.index('namespace {'):source.index('}  // namespace') + len('}  // namespace')]
        method = production_methods('Calibration.cpp', ('bool Calibration::recomputeAnchorsWithLevenbergMarquardt(',))
        harness = r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <new>
#include <sstream>
#include <string>
#include <vector>
std::ostringstream logStream;
#define log_info(message) (logStream << message << '\n')
#define log_error(message) log_info(message)
#define log_debug(message) log_info(message)
struct { void resetUpdateWatchdog() {} } Maslow;
void esp_task_wdt_reset() {}
void delay(int) {}
struct Kinematics {
    double frameSize = 1000.0;
    int writes = 0;
    double getTlX() const { return 0.0; }
    double getTlY() const { return frameSize; }
    double getTrX() const { return frameSize; }
    double getTrY() const { return frameSize; }
    double getBrX() const { return frameSize; }
    bool setCalibrationAnchors(double, double, double, double, double) { ++writes; return true; }
} kin;
Kinematics* getKinematics() { return &kin; }
struct Calibration {
    float* calibration_data[6] = {};
    double previousFitnessRms = -1.0;
    bool lastRecomputePassed = false;
    bool recomputeAnchorsWithLevenbergMarquardt(int);
};
PRODUCTION_HELPERS
PRODUCTION_METHOD
int main() {
    // 串口48第2056行，TL、TR、BL、BR，初始方形边长来自第503行。
    float accepted[6][4] = {
        {951.64f, 965.755f, 542.13f, 537.538f},
        {1092.91f, 798.677f, 848.69f, 304.28f},
        {735.497f, 749.263f, 665.798f, 659.325f},
        {753.719f, 781.779f, 627.78f, 656.214f},
        {670.589f, 1056.57f, 398.556f, 918.171f},
        {865.475f, 1034.69f, 389.393f, 705.397f},
    };
    Calibration pass;
    kin.frameSize = 1008.156;
    for (int i = 0; i < 6; ++i) pass.calibration_data[i] = accepted[i];
    assert(pass.recomputeAnchorsWithLevenbergMarquardt(6));
    assert(pass.lastRecomputePassed && kin.writes == 1);
    assert(std::abs(pass.previousFitnessRms - 3.041) < 0.02);
    assert(logStream.str().find("CALDIAG fit_start points=6") != std::string::npos);
    assert(logStream.str().find("CALDIAG fit_rejected") == std::string::npos);
    std::cout << "Serial 48:\n" << logStream.str();
    logStream.str("");
    // 串口54第2122行；原始起始锚点未记录，回放采用1000 mm方形作为初始估计。
    float rejected[6][4] = {
        {790.008f, 742.816f, 671.362f, 615.547f},
        {1026.8f, 713.733f, 858.642f, 389.119f},
        {723.06f, 433.858f, 972.094f, 801.801f},
        {373.907f, 840.08f, 745.852f, 1028.94f},
        {338.066f, 920.026f, 733.662f, 1087.49f},
        {769.452f, 1007.4f, 412.016f, 764.911f},
    };
    Calibration fail;
    kin.frameSize = 1000.0;
    for (int i = 0; i < 6; ++i) fail.calibration_data[i] = rejected[i];
    assert(!fail.recomputeAnchorsWithLevenbergMarquardt(6));
    assert(!fail.lastRecomputePassed && kin.writes == 1);
    const std::string diagnostics = logStream.str();
    std::cout << "Serial 54 (1000 mm initial square):\n" << diagnostics;
    assert(diagnostics.find("CALDIAG fit_rejected points=6") != std::string::npos);
    assert(diagnostics.find("Find Anchors fit failed: rms=") != std::string::npos);
    for (int i = 0; i < 6; ++i) {
        assert(diagnostics.find("CALDIAG fit_residual wp=" + std::to_string(i)) != std::string::npos);
    }
}
'''.replace('PRODUCTION_HELPERS', helpers).replace('PRODUCTION_METHOD', method)
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(harness, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++17', str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
