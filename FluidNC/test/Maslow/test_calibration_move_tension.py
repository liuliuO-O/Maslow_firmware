"""Exercise the production pre-transfer tension gate through move_with_slack."""
from pathlib import Path
import os
import subprocess
import tempfile
import unittest

from test_calibration_bootstrap import compiler_command, extract_function

ROOT = Path(__file__).resolve().parents[3]

class CalibrationMoveTensionTest(unittest.TestCase):
    def test_transfer_requires_confirmed_tension_and_stops_on_faults(self):
        source = (ROOT/'FluidNC/src/Maslow/Calibration.cpp').read_text(encoding='utf-8-sig')
        production = '\n'.join(extract_function(source, signature) for signature in (
            'bool Calibration::prepareCalibrationMove(', 'bool Calibration::move_with_slack('))
        program = r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <string>
#define private public
#include "Calibration.h"
#undef private
using std::abs;
unsigned long clockMs=100;
unsigned long millis() { return clockMs; }
void serviceCalibrationWatchdogs(bool) {}
std::string messages;
#define log_info(x) do { std::ostringstream out; out << x; messages+=out.str()+"\n"; } while(false)
#define log_error(x) log_info(x)
struct Geometry {
    double computeTL(double x,double y,int) { return 1000+x+y; }
    double computeTR(double x,double y,int) { return 1000-x+y; }
    double computeBL(double x,double y,int) { return 1000+x-y; }
    double computeBR(double x,double y,int) { return 1000-x-y; }
} geometry;
Geometry* getKinematics() { return &geometry; }
struct Axis {
    double position=1000, target=1000, pwm=0;
    bool loaded=true, fault=false, fresh=true, confirmed=false;
    unsigned polls=0, held=0, steps=0;
    double currentAdc=960;
    int appliedThreshold=0;
    bool hasFreshEncoderFeedback(unsigned long) { return fresh; }
    double getPosition() { return position; }
    double getTarget() { return target; }
    double getMotorPower() { return pwm; }
    double getMotorCurrent() { return loaded ? currentAdc : 10; }
    unsigned getEncoderLargeSteps() { return steps; }
    bool tightFault() { return fault; }
    bool pull_tight(int threshold, bool hold=true, uint16_t ramp=0, bool strict=false) {
        appliedThreshold=threshold;
        assert(hold && ramp==20000 && strict);
        ++polls;
        pwm=-700;
        if(confirmed) { ++held; return false; }
        if(polls>=3 && loaded && currentAdc>threshold) { confirmed=true; return true; }
        return false;
    }
    void stop() { pwm=0; }
    void reset() { polls=held=0; confirmed=false; }
    void resetPID() {}
    void setTarget(double value) { target=value; }
    void recomputePID() {}
    void decompressBelt() {}
    void comply() {}
};
struct Machine {
    Axis axis[4];
    double x=0,y=0;
    bool stopped=false;
    int transfers=0;
    void serviceMotionDrive() {}
    void stopMotors() { for(auto& a:axis) a.stop(); }
    template<class T> void eStop(T) { stopped=true; stopMotors(); }
    double getTargetX() { return x; }
    double getTargetY() { return y; }
    void setTargets(double px,double py,int) { x=px; y=py; }
} Maslow;
Calibration::Calibration() {}
void Calibration::diagnosticStage(const char*) {}
void Calibration::diagnosticMoveTracking(bool) {}
int Calibration::get_direction(double,double,double,double) { return LEFT; }
void Calibration::finishCalibrationMove(int) {}
bool Calibration::moveCalibratedHorizontal(double,double,double,double,bool) {
    ++Maslow.transfers;
    return true;
}
PRODUCTION
void setup(Calibration& c) {
    c=Calibration{};
    c.calibrationBootstrap17=true;
    c.orientation=HORIZONTAL;
    c.waypoint=8;
    c.recomputePoints[0]=5;
    Maslow=Machine{};
    clockMs=100;
    messages.clear();
}
bool tick(Calibration& c,unsigned long dt=4) {
    clockMs+=dt;
    return c.move_with_slack(0,0,-150,0);
}
int main() {
    Calibration c;
    setup(c);
    assert(!tick(c) && Maslow.transfers==0);
    assert(!tick(c) && Maslow.transfers==0);
    assert(tick(c) && Maslow.transfers==1 && !Maslow.stopped);
    assert(messages.find("四带张力确认完成")!=std::string::npos);
    const auto polls=Maslow.axis[0].polls;
    assert(tick(c) && Maslow.axis[0].polls==polls);
    ++c.waypoint;
    assert(!tick(c) && Maslow.transfers==2);
    // Replay point 6: transfer preload is capped below the configured 950 ADC
    // sampling threshold so it does not spend the thermal budget before travel.
    setup(c);
    c.waypoint=5;
    c.retractCurrentThreshold=950;
    Maslow.axis[_BR].currentAdc=873.4;
    assert(!tick(c) && !tick(c));
    assert(tick(c) && Maslow.transfers==1 && !Maslow.stopped);
    for(auto& a:Maslow.axis) assert(a.appliedThreshold==750);
    assert(messages.find("阈值 750 ADC（配置 950 ADC）")!=std::string::npos);
    // A lower user setting remains effective.
    setup(c);
    c.retractCurrentThreshold=700;
    for(auto& a:Maslow.axis) a.currentAdc=750;
    assert(!tick(c) && !tick(c) && tick(c));
    for(auto& a:Maslow.axis) assert(a.appliedThreshold==700);
    // Sub-threshold load cannot start a transfer.
    setup(c);
    c.retractCurrentThreshold=950;
    Maslow.axis[_BR].currentAdc=700;
    for(int i=0;i<20;++i) assert(!tick(c,100));
    assert(!tick(c,30000) && Maslow.stopped && Maslow.transfers==0);
    // One unconfirmed TR prevents travel even when the other three are tight.
    setup(c);
    Maslow.axis[_TR].loaded=false;
    for(int i=0;i<20;++i) assert(!tick(c,100));
    assert(Maslow.transfers==0 && Maslow.axis[_TL].held>0 && !Maslow.stopped);
    Maslow.axis[_TR].loaded=true;
    assert(tick(c) && Maslow.transfers==1 && !Maslow.stopped);
    setup(c);
    Maslow.axis[_TR].loaded=false;
    for(int i=0;i<20;++i) assert(!tick(c,100));
    assert(!tick(c,30000) && Maslow.stopped && Maslow.transfers==0);
    assert(messages.find("右上(TR)")!=std::string::npos && messages.find("30 秒")!=std::string::npos);
    for(auto& a:Maslow.axis) assert(a.pwm==0);
    // A drag, discontinuity, stale sample or latched drive fault cannot pass.
    for(int fault=0;fault<5;++fault) {
        setup(c);
        assert(!tick(c));
        auto& a=Maslow.axis[_TR];
        if(fault==0) a.position-=10.01;
        if(fault==1) ++a.steps;
        if(fault==2) a.fresh=false;
        if(fault==3) a.fault=true;
        if(fault==4) a.position=std::nan("");
        assert(!tick(c) && Maslow.stopped && Maslow.transfers==0);
        for(auto& belt:Maslow.axis) assert(belt.pwm==0);
    }
    // A fresh run clears preload completion and requires all four again.
    setup(c);
    assert(!tick(c) && !c.measurementState.moveTension.complete);
}
'''.replace('PRODUCTION', production)
        with tempfile.TemporaryDirectory(prefix='maslow-move-tension-') as directory:
            folder=Path(directory)
            (folder/'Arduino.h').write_text('#pragma once\n#include <cstdint>\nunsigned long millis();\n',encoding='utf-8')
            cpp=folder/'test.cpp'
            binary=folder/('test.exe' if os.name=='nt' else 'test')
            cpp.write_text(program,encoding='utf-8')
            include_dirs=[folder, ROOT/'FluidNC/src/Maslow']
            args=[]
            for include in include_dirs:
                args+=['-I',str(include)]
            subprocess.run(compiler_command(ROOT)+['-std=c++17',*args,str(cpp),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)
