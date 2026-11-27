"""Runs the production safety_control() with simulated I/O, one process per scenario."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from test_calibration_bootstrap import compiler_command, extract_function

ROOT=Path(__file__).resolve().parents[3]
HARNESS=r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <string>
#include <sstream>
#include <vector>
using std::abs;
uint32_t clockMs=1000;
unsigned long millis(){return clockMs;}
enum class State{Idle,Jog,Cycle,Alarm};
struct {State value=State::Jog; State state(){return value;}} sys;
struct String {
    std::string s; String(const char* x=""):s(x){}
    const char* c_str() const{return s.c_str();}
};
std::vector<std::string> logs;
#define log_warn(x) do {std::ostringstream out;out<<x;logs.push_back(out.str());} while(false)
#define log_error(x) log_warn(x)
struct Axis {
    double pwm=0,position=500,target=500,current=250,speed=0;
    double getMotorCurrent(){return current;}
    double getMotorPower(){return pwm;}
    double getBeltSpeed(){return speed;}
    double getPositionError(){return position-target;}
    double getPosition(){return position;}
    double getTarget(){return target;}
    unsigned getEncoderReadFailures(){return 0;}
};
struct Maslow_ {
    Axis axis[4]; int stops=0; std::string reason;
    String axis_id_to_label(int i){return String(i==0?"TL":i==1?"TR":i==2?"BL":"BR");}
    void eStop(const char* message){++stops;reason=message;sys.value=State::Alarm;for(auto& a:axis)a.pwm=0;}
    void panic(){eStop("panic");}
    void safety_control();
} Maslow;
constexpr int ARM_COUNT=4,TLEncoderLine=0,TREncoderLine=1,BLEncoderLine=2,BREncoderLine=3;
PRODUCTION
void tick(unsigned ms=25){clockMs+=ms;Maslow.safety_control();}
int main(int argc,char** argv){
    assert(argc==2);std::string scenario=argv[1];
    auto& a=Maslow.axis[2];
    if(scenario=="payout"){
        a.pwm=1023;a.target=508.735;a.position=500;a.current=238.4;
        Maslow.axis[0].pwm=-600;Maslow.axis[1].pwm=-650;
        for(int i=0;i<60;++i)tick();
        assert(Maslow.stops==0 && sys.value==State::Jog);
        unsigned warnings=0;
        for(const auto& s:logs)if(s.find("MOTION_PAYOUT_WAIT axis=BL")!=std::string::npos)++warnings;
        assert(warnings==1);
        bool context=false;for(const auto& s:logs)if(s.find("pwm=-600/-650/1023/0")!=std::string::npos)context=true;
        assert(context);
    } else if(scenario=="inward"){
        a.pwm=-1023;a.target=492;
        for(int i=0;i<40 && !Maslow.stops;++i)tick();
        assert(Maslow.stops==1 && Maslow.reason.find("600")!=std::string::npos);
    } else if(scenario=="direction"){
        a.pwm=-1023;a.target=492;for(int i=0;i<16;++i)tick();
        a.pwm=1023;a.target=508;for(int i=0;i<16;++i)tick();
        assert(Maslow.stops==0); // Never combine two opposite-direction windows.
    } else if(scenario=="progress"){
        a.pwm=-1023;a.target=492;
        for(int i=0;i<80;++i){if(i%16==0)a.position-=.5;tick();assert(!Maslow.stops);}
        for(int i=0;i<40 && !Maslow.stops;++i)tick();
        assert(Maslow.stops==1); // A later jam must still be detected after early progress.
    } else if(scenario=="tracking"){
        a.pwm=1023;a.target=516;
        for(int i=0;i<10 && !Maslow.stops;++i)tick();
        assert(Maslow.stops==1 && Maslow.reason.find("15 mm")!=std::string::npos);
    } else if(scenario=="reverse"){
        a.pwm=-1023;a.target=492;
        for(int i=0;i<40 && !Maslow.stops;++i){a.position+=.05;tick();}
        assert(Maslow.stops==1); // Motion opposite the requested direction is not progress.
    } else assert(false);
}
'''

class DirectionalMotionGuardTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp=tempfile.TemporaryDirectory(prefix='maslow-directional-guard-')
        cls.addClassCleanup(cls.temp.cleanup)
        directory=Path(cls.temp.name)
        cpp=directory/'guard.cpp'
        cls.binary=directory/('guard.exe' if os.name=='nt' else 'guard')
        code=(ROOT/'FluidNC/src/Maslow/Maslow.cpp').read_text(encoding='utf-8-sig')
        cpp.write_text(HARNESS.replace('PRODUCTION',extract_function(code,'void Maslow_::safety_control()')),encoding='utf-8')
        subprocess.run(compiler_command(ROOT)+['-std=c++17',str(cpp),'-o',str(cls.binary)],check=True)
    def test_payout_is_waiting_and_reports_the_pulling_axes(self):self.check('payout')
    def test_inward_stall_still_stops(self):self.check('inward')
    def test_direction_change_restarts_window(self):self.check('direction')
    def test_progress_restarts_window_and_later_stall_is_detected(self):self.check('progress')
    def test_payout_tracking_error_limit_still_stops(self):self.check('tracking')
    def test_reverse_motion_does_not_count_as_inward_progress(self):self.check('reverse')
    def check(self,scenario):subprocess.run([str(self.binary),scenario],check=True)
