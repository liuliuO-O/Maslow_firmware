"""Run both production tension policies across the calibration/Ready boundary."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from test_calibration_bootstrap import compiler_command, extract_function
from test_tension_stall_guard import HARNESS


class CalibrationReadyIsolationTest(unittest.TestCase):
    def test_loaded_bootstrap_and_legacy_modes_keep_ready_stall_guard(self):
        root = Path(__file__).resolve().parents[3]
        source = (root / 'FluidNC/src/Maslow/MotorUnit.cpp').read_text(encoding='utf-8-sig')
        production = '\n'.join(extract_function(source, sig) for sig in (
            'bool MotorUnit::pull_tight(', 'bool MotorUnit::pullTightForCalibration('))
        prefix = HARNESS.split('int main() {')[0]
        prefix = prefix.replace('struct Labels {',
            'enum { HORIZONTAL=0, CALIBRATION_IN_PROGRESS=6, READY_TO_CUT=7, TAKING_SLACK=5, RETRACTING=1 };\nstruct Labels {')
        prefix = prefix.replace('int retractCurrentThreshold=1300;',
            'int retractCurrentThreshold=1300; int currentState=CALIBRATION_IN_PROGRESS; bool calibrationBootstrap17=true; int orientation=HORIZONTAL;')
        prefix = prefix.replace('bool   pull_tight(int currentThreshold);',
            'bool   pull_tight(int currentThreshold);\n    bool pullTightForCalibration(int currentThreshold, bool retainLoad=false);')
        program = prefix.replace('BLOCK', production) + r'''
int main() {
    MotorUnit unit;
    unit.motor.current=900;
    auto step = [&](int threshold=850, bool retainLoad=true) {
        clockMs+=4;
        return unit.pullTightForCalibration(threshold,retainLoad);
    };
    // Horizontal bootstrap remains loaded while peers finish and samples repeat.
    bool accepted=false;
    for(int i=0;i<80 && !accepted;++i) accepted=step();
    assert(accepted && unit.motor.pwm<0);
    const int loaded=unit.motor.pwm;
    for(int i=0;i<80;++i) assert(step() && unit.motor.pwm==loaded);
    // The default first-six policy never retains load, even in horizontal bootstrap.
    unit.reset();int defaultSuccesses=0;
    for(int i=0;i<80;++i) if(step(850,false)) {
        ++defaultSuccesses;
        assert(unit.motor.pwm==0 && unit.retract_speed==0);
        assert(unit.tightOutcome_==MotorUnit::TIGHT_PULLING);
    }
    assert(defaultSuccesses>=4);
    // Original precision and vertical policies still report then stop/reset.
    for(bool vertical : {false,true}) {
        unit.reset();
        Maslow.calibration.calibrationBootstrap17=vertical;
        Maslow.calibration.orientation=vertical?1:HORIZONTAL;
        int successes=0;
        for(int i=0;i<80;++i) if(step()) {
            ++successes;
            assert(unit.motor.pwm==0 && unit.retract_speed==0);
            assert(unit.tightOutcome_==MotorUnit::TIGHT_PULLING);
        }
        assert(successes>=4);
    }
    // Every non-calibration state takes the original path, even if a caller
    // accidentally uses the calibration entry point after the handoff.
    for(int state : {READY_TO_CUT, TAKING_SLACK, RETRACTING}) {
        unit.reset();
        Maslow.calibration.currentState=state;
        bool accepted=false;
        for(int i=0;i<80 && !accepted;++i) accepted=step();
        assert(accepted && unit.tightOutcome_==MotorUnit::TIGHT_OK);
        const int held=unit.tightHoldPwm;
        for(int i=0;i<40;++i) {
            assert(!step());
            assert(unit.motor.pwm==-held && unit.tightHoldPwm==held);
        }
    }
    // The Ready/retract no-drive guard still cuts output through this wrapper.
    unit.reset();unit.motor.current=0;
    for(int i=0;i<3000 && !unit.tightFault();++i) step(1300);
    assert(unit.tightOutcome_==MotorUnit::TIGHT_NO_DRIVE);
    assert(unit.motor.pwm==0);
}
'''
        with tempfile.TemporaryDirectory(prefix='maslow-calibration-ready-') as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = Path(directory) / ('test.exe' if os.name == 'nt' else 'test')
            cpp.write_text(program, encoding='utf-8')
            subprocess.run(compiler_command(root) + ['-std=c++17', str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
