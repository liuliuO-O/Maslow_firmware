"""验证校准投影与实际运动学使用相同的垫板及材料高度。"""

from pathlib import Path
import subprocess
import tempfile
import unittest

from host_compiler import compiler_command, executable
from test_spider_v2_feedback import production_methods


class CalibrationGeometryTest(unittest.TestCase):
    def test_stack_height_counted_once(self):
        methods = production_methods('Calibration.cpp', (
            'float Calibration::measurementToXYPlane(',
            'float Calibration::measurementFromXYPlane(',
        ))
        harness = r'''
#include <cassert>
#include <cmath>
#include "BeltGeometry.h"
#include <initializer_list>
#define log_error(message) ((void)0)
using std::sqrt;
struct Kinematics {
    float spoilboard = 0, work = 0;
    float getSpoilboardThickness() const { return spoilboard; }
    float getWorkThickness() const { return work; }
    float getBeltEndExtension() const { return 30.0f; }
    float getArmLength() const { return Spider::outletRadius; }
} kin;
struct Calibration {
    Kinematics* getKinematics() { return &kin; }
    float measurementToXYPlane(float, float);
    float measurementFromXYPlane(float, float);
};
PRODUCTION_METHODS
int main() {
    Calibration cal;
    const float offsets = kin.getBeltEndExtension() + kin.getArmLength();
    for (float thickness : {0.0f, 6.0f, 25.0f}) {
        kin.spoilboard = thickness * 0.6f;
        kin.work = thickness * 0.4f;
        const float z = 34.0f + 2.0f + thickness;
        const float horizontal = 300.0f;
        const float raw = std::hypot(horizontal, z);
        assert(std::abs(cal.measurementToXYPlane(raw, z) - (horizontal + offsets)) < 0.001f);
        assert(std::abs(cal.measurementFromXYPlane(horizontal + offsets, z) - raw) < 0.001f);
    }
    assert(cal.measurementToXYPlane(10.0f, 20.0f) == 0.0f);
    assert(cal.measurementToXYPlane(2489.f, 0) == 0);
    assert(cal.measurementFromXYPlane(2489.f + offsets, 0) == 0);
    assert(cal.measurementToXYPlane(NAN, 0) == 0);
    assert(cal.measurementFromXYPlane(-500, 0) == 0);
    assert(cal.measurementFromXYPlane(100.0f, 20.0f) == 0.0f);
}
'''.replace('PRODUCTION_METHODS', methods)
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'test.cpp'
            binary = executable(directory)
            source.write_text(harness, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++17', '-I', str(Path(__file__).resolve().parents[2] / 'src/Maslow'), str(source), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
