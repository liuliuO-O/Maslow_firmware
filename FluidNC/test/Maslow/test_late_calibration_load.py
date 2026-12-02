"""Reproduce output mechanisms using actual production controller methods."""
from pathlib import Path
import os
import subprocess
import tempfile
import unittest
from test_calibration_bootstrap import compiler_command, extract_function

ROOT=Path(__file__).resolve().parents[3]
SOURCE_ROOT=Path(os.environ.get('MASLOW_ANTICHATTER_SOURCE_ROOT',str(ROOT)))

class AntiChatterTest(unittest.TestCase):
    def run_cpp(self, source):
        with tempfile.TemporaryDirectory(prefix='maslow-antichatter-') as d:
            p=Path(d);cpp=p/'test.cpp';exe=p/('test.exe' if os.name=='nt' else 'test')
            cpp.write_text(source,encoding='utf-8')
            subprocess.run(compiler_command(ROOT)+['-std=c++17','-O0','-I',str(SOURCE_ROOT/'FluidNC/src/Maslow'),str(cpp),'-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)

    def test_successful_pull_stays_loaded_until_explicit_reset(self):
        source=(SOURCE_ROOT/'FluidNC/src/Maslow/MotorUnit.cpp').read_text(encoding='utf-8-sig')
        method=extract_function(source,'bool MotorUnit::pullTightForCalibration(')
        self.run_cpp(r'''
#include <cassert>
#include <algorithm>
#include <string>
using std::min;
#define log_info(x) do {} while(false)
unsigned long clockMs=100;unsigned long millis(){return clockMs;}
long random(int,int){return 1;}
enum {HORIZONTAL=0,CALIBRATION_IN_PROGRESS=7,TIGHT_PULLING,TIGHT_OK};
struct {struct {int currentState=CALIBRATION_IN_PROGRESS;bool calibrationBootstrap17=true;int orientation=HORIZONTAL;} calibration;} Maslow;
struct Motor {int pwm=0,stops=0;void backward(int p){pwm=-p;}int readCurrent(){return 900;}};
struct MotorUnit {
 Motor motor;int tightOutcome_=TIGHT_PULLING,tightHoldPwm=0,retract_speed=0;
 unsigned long lastCallToRetract=0;
 float retract_baseline=700,alpha=.1;int incrementalThreshold=125,incrementalThresholdHits=0;
 double _commandPWM=0;
 bool pull_tight(int){return false;}
 bool pullTightForCalibration(int,bool);
 double getPosition(){return 800;}
 void stop(){++motor.stops;motor.pwm=0;_commandPWM=0;}
};
PRODUCTION
int main(){
 MotorUnit a;bool loaded=false;
 for(int i=0;i<100 && !loaded;++i){clockMs+=4;loaded=a.pullTightForCalibration(850,true);}
 assert(loaded && a.motor.pwm<0 && a.motor.stops==0);
 const int established=a.motor.pwm;
 for(int i=0;i<3000;++i) {
  clockMs+=4;
  assert(a.pullTightForCalibration(850,true));
  assert(a.motor.pwm==established && a._commandPWM==established);
  assert(a.motor.stops==0); // no unload gaps or repeated ramp from zero
 }
 // Existing explicit phase/waypoint reset clears the production latch fields.
 a.tightOutcome_=TIGHT_PULLING;a.retract_speed=0;a.tightHoldPwm=0;
 clockMs+=4;assert(!a.pullTightForCalibration(850,true));assert(a.motor.pwm==-1);
 // Non-calibration caller still goes through the existing retraction method.
 Maslow.calibration.currentState=0;assert(!a.pullTightForCalibration(850,true));
}
'''.replace('PRODUCTION',method))

if __name__=='__main__':unittest.main()
