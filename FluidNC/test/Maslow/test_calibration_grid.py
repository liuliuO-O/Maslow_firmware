"""检查首次拟合后自动网格重建保留已测点，并遵守工作区。"""

from pathlib import Path
import subprocess
import tempfile
import unittest

from host_compiler import compiler_command, executable
from test_spider_v2_feedback import production_methods


class CalibrationGridTest(unittest.TestCase):
    def test_rebuild_grid_preserves_first_six_and_work_area(self):
        method = production_methods('Calibration.cpp', (
            'bool Calibration::generate_calibration_grid(',
            'void Calibration::calibration_loop(',
        ))
        harness = r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#define log_info(message) ((void)0)
#define log_error(message) ((void)0)
using std::max;
struct Kinematics {
    float tlX = 0, tlY = 1000, trX = 1000, trY = 1000, brX = 1000;
    float getTlX() const { return tlX; }
    float getTlY() const { return tlY; }
    float getTrX() const { return trX; }
    float getTrY() const { return trY; }
    float getBlX() const { return 0; }
    float getBlY() const { return 0; }
    float getBrX() const { return brX; }
    float getBrY() const { return 0; }
} kin;
struct MotionDiagnostics { enum class Mode { Move }; };
struct {
    float workAreaX = 500, workAreaY = 300, workAreaCenterOffsetX = 0, workAreaCenterOffsetY = 0;
    float x = 0, y = 0;
    void finishMotion() {}
    void recordMotion(MotionDiagnostics::Mode, int, unsigned) {}
} Maslow;
constexpr int READY_TO_CUT = 7, EXTENDEDOUT = 4;
enum { HORIZONTAL = 0, VERTICAL = 1 };
enum class Error { Ok, Failed, ConfigurationInvalid };
bool saveOK=true;
namespace WebUI { enum class AuthenticationLevel { LEVEL_ADMIN }; }
int allChannels = 0;
Error execute_line(char*, int, WebUI::AuthenticationLevel) { return saveOK ? Error::Ok : Error::Failed; }
void serviceCalibrationWatchdogs(bool) {}
struct Calibration {
    float calibrationGrid[102][2] = {};
    float calibration_data[102][4] = {};
    float calibration_grid_width_mm_X = 0, calibration_grid_height_mm_Y = 0;
    float calibrationMaxSpacingMm = 260;
    int calibrationGridSize = 9, pointCount = 0, recomputePoints[10] = {}, recomputeCount = 0;
    int waypoint = 0, recomputeCountIndex = 0, calibrationDirection = 0;
    int gridCalls = 0, resetCalls = 0, state = 0, orientation = VERTICAL;
    unsigned long moveStabilizeTimer = 0;
    bool lastRecomputePassed = false, measurementInProgress = true, fitPass = true;
    void allocateCalibrationMemory() { ++gridCalls; }
    Kinematics* getKinematics() { return &kin; }
    bool generate_calibration_grid();
    void calibration_loop();
    void diagnosticUpdate() {}
    bool updateExtendDistanceFromAnchors() { return true; }
    void resetCalibrationState() { ++resetCalls; }
    bool requestStateChange(int value) { state = value; return true; }
    bool detectOrientation() { return true; }
    bool take_measurement_avg_with_check(int, int) { return true; }
    void logClbmMeasurements(int) {}
    bool recomputeAnchorsWithLevenbergMarquardt(int) { return fitPass; }
    bool move_with_slack(float, float, float, float) { return false; }
    int get_direction(float, float, float, float) { return 0; }
    void hold(int) {}
};
PRODUCTION_METHOD
int main() {
    Calibration finalPoint;
    finalPoint.waypoint = 1;
    finalPoint.lastRecomputePassed = true;
    saveOK = false;
    finalPoint.calibration_loop();
    assert(finalPoint.state == EXTENDEDOUT);
    saveOK = true;
    finalPoint.calibration_loop();
    assert(finalPoint.state == READY_TO_CUT);
    Calibration cal;
    assert(cal.generate_calibration_grid());
    assert(cal.calibrationGridSize == 3 && cal.recomputePoints[0] == 5);
    assert(cal.pointCount == 16);
    for (int i = 0; i < 6; ++i) {
        cal.calibrationGrid[i][0] = 10.0f + i;
        cal.calibrationGrid[i][1] = 20.0f + i;
        for (int j = 0; j < 4; ++j) cal.calibration_data[i][j] = i * 100.0f + j;
    }
    // 实际校准循环在第一轮拟合通过后重建；新网格仍受500×300 mm的边界限制。
    kin.brX = 500; kin.trY = 400;
    Maslow.workAreaCenterOffsetX = 30;
    cal.waypoint = 5;
    cal.calibration_loop();
    assert(cal.waypoint == 6 && cal.recomputeCountIndex == 1 && cal.gridCalls == 2);
    assert(cal.recomputePoints[0] == 5 && cal.pointCount == 16);
    for (int i = 0; i < 6; ++i) {
        assert(cal.calibrationGrid[i][0] == 10.0f + i && cal.calibrationGrid[i][1] == 20.0f + i);
        for (int j = 0; j < 4; ++j) assert(cal.calibration_data[i][j] == i * 100.0f + j);
    }
    float maxX = 0, maxY = 0;
    for (int i = 6; i <= cal.pointCount; ++i) {
        maxX = std::max(maxX, std::abs(cal.calibrationGrid[i][0]));
        maxY = std::max(maxY, std::abs(cal.calibrationGrid[i][1]));
    }
    assert(std::abs(maxX - 120.0f) < 0.001f && std::abs(maxY - 40.0f) < 0.001f);
    // 工作区为0时自动尺寸依赖几何；非法工作区拒绝生成反向网格。
    Maslow.workAreaX = 0; Maslow.workAreaY = 0;
    assert(cal.generate_calibration_grid());
    Maslow.workAreaX = 100;
    assert(!cal.generate_calibration_grid());
    Maslow.workAreaX = 500; Maslow.workAreaY = 300; Maslow.workAreaCenterOffsetX = 0;
    cal.calibration_grid_width_mm_X = 180; cal.calibration_grid_height_mm_Y = 120;
    cal.calibrationGridSize = 3;
    assert(cal.generate_calibration_grid());
    assert(cal.calibrationGrid[7][1] == -60.0f);
    const int fixedGridCalls = cal.gridCalls;
    cal.waypoint = 5; cal.recomputeCountIndex = 0; cal.measurementInProgress = true;
    cal.calibration_loop();
    assert(cal.waypoint == 6 && cal.gridCalls == fixedGridCalls);
    Calibration failedFit;
    assert(failedFit.generate_calibration_grid());
    failedFit.waypoint = 5; failedFit.fitPass = false;
    failedFit.calibration_loop();
    assert(failedFit.resetCalls == 1 && failedFit.state == EXTENDEDOUT && failedFit.gridCalls == 1);
    Calibration failedGrid;
    assert(failedGrid.generate_calibration_grid());
    failedGrid.waypoint = 5;
    Maslow.workAreaY = 100;
    failedGrid.calibration_loop();
    assert(failedGrid.resetCalls == 1 && failedGrid.state == EXTENDEDOUT && failedGrid.gridCalls == 2);
}
'''.replace('PRODUCTION_METHOD', method)
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(harness, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++17', str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
