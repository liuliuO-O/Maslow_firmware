"""Exercise the transferred calibration travel using production code and fake I/O."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from test_calibration_bootstrap import compiler_command, extract_function


class CalibrationTravelTest(unittest.TestCase):
    def test_slack_before_fit_four_belts_after_fit_and_endpoint_handoff(self):
        root = Path(__file__).resolve().parents[3]
        source = (root/'FluidNC/src/Maslow/Calibration.cpp').read_text(encoding='utf-8-sig')
        production = extract_function(source, 'bool Calibration::move_with_slack(')
        program = r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#define private public
#include "Calibration.h"
#undef private
using std::abs;
unsigned long clockMs=1000;
unsigned long millis(){return clockMs;}
void serviceCalibrationWatchdogs(bool){}
struct Geometry {
 double computeTL(double x,double,int){return 1000+x;}
 double computeTR(double x,double,int){return 1000-x;}
 double computeBL(double x,double,int){return 1000+x;}
 double computeBR(double x,double,int){return 1000-x;}
} geometry;
Geometry* getKinematics(){return &geometry;}
struct Axis {
 double position=1000,target=1000;
 int pids=0,complies=0,decompressions=0,stops=0,resets=0;
 double getPosition(){return position;}
 void setTarget(double p){target=p;}
 void stop(){++stops;}
 void reset(){++resets;}
 void recomputePID(){++pids;}
 void comply(){++complies;}
 void decompressBelt(){++decompressions;}
};
struct Machine {
 Axis axis[4];double x=0,y=0;int faults=0;
 void eStop(const char*){++faults;stopMotors();}
 void stopMotors(){for(auto& a:axis)a.stop();}
 double getTargetX(){return x;}
 double getTargetY(){return y;}
 void setTargets(double px,double py,int){
  x=px;y=py;
  axis[_TL].target=axis[_BL].target=1000+x;
  axis[_TR].target=axis[_BR].target=1000-x;
 }
} Maslow;
Calibration::Calibration(){}
void Calibration::diagnosticStage(const char*){}
int Calibration::get_direction(double,double,double,double){return RIGHT;}
PRODUCTION
int main(){
 for(bool afterFit : {false,true}) {
  Calibration c;Maslow=Machine{};clockMs=1000;
  c.currentState=CALIBRATION_IN_PROGRESS;c.calibrationInProgress=true;
  c.waypoint=afterFit?6:1;c.recomputePoints[0]=5;
  assert(!c.move_with_slack(0,0,20,0));
  assert(Maslow.axis[_TL].decompressions==(afterFit?0:1));
  clockMs+=801;
  assert(!c.move_with_slack(0,0,20,0));
  assert(Maslow.axis[_TR].pids==1 && Maslow.axis[_BR].pids==1);
  assert(Maslow.axis[_TL].complies==(afterFit?0:1));
  assert(Maslow.axis[_TL].pids==(afterFit?1:0));
  bool done=false;
  for(int i=0;i<300 && !done;++i){clockMs+=5;done=c.move_with_slack(0,0,20,0);}
  assert(done && !Maslow.faults && c.measurementState.moveNeedsInit);
  // Rightward travel hands the left pair to the next tightening phase.
  assert(Maslow.axis[_TL].resets==1 && Maslow.axis[_BL].resets==1);
  assert(Maslow.axis[_TR].resets==0 && Maslow.axis[_BR].resets==0);
 }
 Calibration invalid;Maslow=Machine{};
 assert(!invalid.move_with_slack(0,0,std::numeric_limits<double>::quiet_NaN(),0));
 assert(Maslow.faults==1);
 Calibration same;Maslow=Machine{};
 assert(same.move_with_slack(0,0,0,0));
 for(auto& a:Maslow.axis) assert(a.stops==1 && a.resets==1 && a.pids==0);
}
'''.replace('PRODUCTION', production)
        with tempfile.TemporaryDirectory(prefix='maslow-calibration-travel-') as directory:
            folder = Path(directory)
            (folder/'Arduino.h').write_text('#pragma once\n#include <cstdint>\nunsigned long millis();\n',encoding='utf-8')
            cpp = folder/'travel.cpp'
            binary = folder/('travel.exe' if os.name=='nt' else 'travel')
            cpp.write_text(program,encoding='utf-8')
            subprocess.run(compiler_command(root)+['-std=c++17','-I',str(folder),'-I',
                str(root/'FluidNC/src/Maslow'),str(cpp),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)
