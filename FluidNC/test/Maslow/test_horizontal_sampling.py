"""Exercise fixed-reference bootstrap sampling with production C++ and simulated I/O."""
import os
import re
from pathlib import Path
import subprocess
import tempfile
import unittest
from test_calibration_bootstrap import compiler_command, extract_function

class HorizontalSamplingTest(unittest.TestCase):
    def compile_and_run(self, program):
        root=Path(__file__).resolve().parents[3]
        with tempfile.TemporaryDirectory(prefix="maslow-horizontal-sampling-") as directory:
            folder=Path(directory)
            (folder/"Arduino.h").write_text("#pragma once\n#include <cstdint>\nunsigned long millis();\n",encoding="utf-8")
            cpp=folder/"test.cpp"
            binary=folder/("test.exe" if os.name=="nt" else "test")
            cpp.write_text(program,encoding="utf-8")
            subprocess.run(compiler_command(root)+["-std=c++17","-O0","-I",str(folder),
                "-I",str(root/"FluidNC/src/Maslow"),str(cpp),"-o",str(binary)],check=True)
            subprocess.run([str(binary)],check=True)

    def test_rollback_bootstrap_sampling(self):
        root = Path(__file__).resolve().parents[3]
        source = (root / "FluidNC/src/Maslow/Calibration.cpp").read_text(encoding="utf-8-sig")
        production = "\n".join(extract_function(source, signature) for signature in (
            "bool Calibration::take_measurement(", "void Calibration::resetMeasurementState("))
        self.compile_and_run(r"""
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <string>
#include <vector>
#define private public
#include "Calibration.h"
#undef private
unsigned long clockMs=100;
unsigned long millis(){return clockMs;}
using std::abs;
using std::min;
using std::max;
std::vector<std::string> logs;
#define log_info(x) do {std::ostringstream s;s<<x;logs.push_back(s.str());}while(false)
#define log_error(x) log_info(x)
void serviceCalibrationWatchdogs(bool=false){}
struct Axis {
    double position=1000,target=1000,pwm=0;
    int pulls=0,pids=0,sets=0,stops=0,finishAfter=1,lastThreshold=-1;
    bool fresh=true,loaded=false;
    bool hasFreshEncoderFeedback(unsigned long) const { return fresh; }
    uint32_t failures=0,steps=0;
    double getPosition(){return position;}
    double getTarget(){return target;}
    double getMotorPower(){return pwm;}
    uint32_t getEncoderReadFailures(){return failures;}
    uint32_t getEncoderLargeSteps(){return steps;}
    void setTarget(double p){target=p;++sets;}
    void stop(){pwm=0;++stops;}
    void reset(){loaded=false;}
    void resetPID(){}
    double recomputePID(){++pids;pwm=std::max(-1023.0,std::min(1023.0,(target-position)*300));return pwm;}
    bool pullTightForCalibration(int adc,bool retainLoad=false){lastThreshold=adc;pwm=-500;if(retainLoad&&loaded)return true;++pulls;if(pulls>=finishAfter){if(retainLoad)loaded=true;else stop();return true;}return false;}
};
using MotorUnit = Axis;
struct Machine {
    Axis axis[4];float x=0,y=0;int stops=0;
    void stopMotors(){++stops;for(auto& a:axis)a.stop();}
} Maslow;
struct Kinematics {
    float getTlZ(){return 0;}float getTrZ(){return 0;}
    float getBlZ(){return 0;}float getBrZ(){return 0;}
    float getSpoilboardThickness(){return 0;}float getWorkThickness(){return 0;}
} kin;
bool haveKinematics=true;
Kinematics* getKinematics(){return haveKinematics?&kin:nullptr;}
float mpos[5]={};
float* get_mpos(){return mpos;}
Calibration::Calibration(){}
void Calibration::diagnosticStage(const char* stage){diagnosticPhase=stage;}
float Calibration::measurementToXYPlane(float length,float){return length;}
PRODUCTION
int main() {
    float sample[4] = {};
    Calibration c;
    c.currentState = CALIBRATION_IN_PROGRESS;
    auto tick = [&](int point, int run = 0, int adc = 950) {
        clockMs += 25;
        return c.take_measurement(sample, UP, run, adc, point);
    };

    // Preload once, capture BR, then keep BR on target while BL finishes.
    assert(!tick(0));
    assert(Maslow.axis[_TL].lastThreshold == 850);
    Maslow.axis[_BL].finishAfter = 5;
    for (int i = 0; i < 5; ++i) assert(!tick(0));
    assert(Maslow.axis[_BR].pids >= 3);
    int pulls[4], sets[4];
    for (int arm = 0; arm < 4; ++arm) {
        pulls[arm] = Maslow.axis[arm].pulls;
        sets[arm] = Maslow.axis[arm].sets;
    }
    // Warm-ups, retained samples and a rolling replacement share all four references.
    for (int run : {0, 1, 2, 3, 4, 5, 5}) {
        int ticks = 0;
        do { ++ticks; assert(ticks <= 32); } while (!tick(0, run));
        assert(ticks >= 30);
        for (int arm = 0; arm < 4; ++arm) {
            assert(sample[arm] == 1000 && Maslow.axis[arm].pulls == pulls[arm]);
            assert(Maslow.axis[arm].sets == sets[arm]);
        }
    }
    Maslow.axis[_TL].fresh = false;
    for (int i = 0; i < 40; ++i) assert(!tick(0, 5));
    Maslow.axis[_TL].fresh = true;
    for (int i = 0; i < 30; ++i) assert(!tick(0, 5));
    assert(tick(0, 5));
    assert(!tick(1, 0, 700));
    assert(Maslow.axis[_TL].pulls == pulls[_TL] + 1 && Maslow.axis[_TL].lastThreshold == 700);
    c.resetMeasurementState();
    assert(c.measurementState.fixedReferencePoint == -1);
    assert(!tick(1) && Maslow.axis[_TL].pulls == pulls[_TL] + 2);
    // Later points preserve direction selection and hold completed pull belts.
    // Repeated samples, including same-run rolling replacements, each settle anew.
    for(int direction : {UP,DOWN,LEFT,RIGHT}) {
        c.resetMeasurementState();Maslow=Machine{};
        int pullA = direction==UP ? _BR : direction==DOWN ? _TR : direction==LEFT ? _TR : _TL;
        int pullB = direction==UP ? _BL : direction==DOWN ? _TL : direction==LEFT ? _BR : _BL;
        Maslow.axis[pullB].finishAfter=6;
        for(int i=0;i<6;++i) {
            clockMs+=25;
            assert(!c.take_measurement(sample,direction,0,950,8));
        }
        assert(Maslow.axis[pullA].pulls==1);
        assert(Maslow.axis[pullB].pulls==6);
        assert(Maslow.axis[pullA].pids==0 && Maslow.axis[pullA].pwm==-500);
        // A moving hold axis invalidates the window, even when pulls are done.
        const int hold = direction==UP ? _TL : direction==DOWN ? _BL : direction==LEFT ? _TL : _TR;
        double rest=Maslow.axis[hold].position;
        for(int i=0;i<40;++i){Maslow.axis[hold].position=rest+(i%2?2:0);clockMs+=25;assert(!c.take_measurement(sample,direction,0,950,8));}
        Maslow.axis[hold].position=rest;
        for(int i=0;i<30;++i){clockMs+=25;assert(!c.take_measurement(sample,direction,0,950,8));}
        clockMs+=25;assert(c.take_measurement(sample,direction,0,950,8));
        for(int trial : {1,1,2}) {
            int before=Maslow.axis[pullA].pulls;
            clockMs+=25;assert(!c.take_measurement(sample,direction,trial,950,8));
            assert(Maslow.axis[pullA].pulls==before); // loaded snapshots never re-ramp
            for(int i=0;i<29;++i){clockMs+=25;assert(!c.take_measurement(sample,direction,trial,950,8));}
            clockMs+=25;assert(c.take_measurement(sample,direction,trial,950,8));
        }
    }


    c.resetMeasurementState();
    c.currentState = TAKING_SLACK;
    assert(!tick(0) && Maslow.axis[_TL].lastThreshold == 950);
    c.currentState = CALIBRATION_IN_PROGRESS;
    c.calibrationBootstrap17 = false;
    c.resetMeasurementState();
    assert(!tick(0) && Maslow.axis[_TL].lastThreshold == 950);
    c.orientation = VERTICAL;
    c.calibrationBootstrap17 = true;
    assert(!tick(0) && Maslow.axis[_BR].lastThreshold == 950);
}
""".replace("PRODUCTION", production))


    def test_stability_rejects_drift_gaps_invalid_feedback_and_handles_clock_wrap(self):
        self.compile_and_run(r"""
#include "CalibrationStabilityWindow.h"
#include <cassert>
#include <limits>
using namespace MaslowCalibrationStability;
int main() {
    Window window;
    float p[4]={100,200,300,400};
    for(uint32_t t=0;t<750;t+=25) assert(!window.update(t,p,true));
    assert(window.update(750,p,true));
    window.reset();
    // Small adjacent changes still accumulate into disallowed drift.
    for(uint32_t t=0;t<=2000;t+=25) {
        p[0]=100+0.001f*t;
        assert(!window.update(t,p,true));
    }
    p[0]=100;window.reset();
    assert(!window.update(0,p,true));
    assert(!window.update(750,p,true)); // Two isolated observations are insufficient.
    assert(!window.update(775,p,false));
    p[1]=std::numeric_limits<float>::quiet_NaN();
    assert(!window.update(800,p,true));
    p[1]=200;
    for(uint32_t t=825;t<1575;t+=25) assert(!window.update(t,p,true));
    assert(window.update(1575,p,true));
    // Firmware millis() wrap must not shorten or stall the window.
    window.reset();
    const uint32_t begin=0xfffffff0U;
    for(uint32_t dt=0;dt<750;dt+=25) assert(!window.update(begin+dt,p,true));
    assert(window.update(begin+750,p,true));
}
""")


if __name__=="__main__":
    unittest.main()
