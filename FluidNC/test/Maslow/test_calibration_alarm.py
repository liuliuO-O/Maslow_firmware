"""验证校准期间定位日志限频和报警退出状态。"""
from pathlib import Path
from host_compiler import compiler_command, executable
from test_spider_v2_feedback import production_methods
import subprocess
import tempfile
import unittest


class CalibrationAlarmTest(unittest.TestCase):
    def compile_and_run(self, source):
        with tempfile.TemporaryDirectory() as directory:
            cpp = Path(directory) / 'test.cpp'
            binary = executable(directory)
            cpp.write_text(source, encoding='utf-8')
            subprocess.run(compiler_command() + ['-std=c++11', '-I', str(Path(__file__).resolve().parents[2] / 'src/Maslow'), str(cpp), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)

    def test_extend_restarts_decompression_on_each_accepted_request(self):
        source = (Path(__file__).resolve().parents[2] / 'src/Maslow/Calibration.cpp').read_text(encoding='utf-8-sig')
        entry = source.index('case EXTENDING:', source.index('bool Calibration::requestStateChange('))
        update = source.index('case EXTENDING:', source.index('void Calibration::home()'))
        self.compile_and_run(r'''
#include <cassert>
#include <cstdint>
#include <initializer_list>
#include "BeltMotionControl.h"
#define log_error(...) ((void)0)
enum { _TL, _TR, _BL, _BR, ARM_COUNT };
enum { RETRACTED, EXTENDING, EXTENDEDOUT };
enum class State { Homing };
uint32_t now = 100;
uint32_t millis() { return now; }
#define log_info(...) ((void)0)
struct { void set_state(State) {} } sys;
struct Axis {
    bool decompressing = false;
    int extensions = 0;
    void decompressBelt() { decompressing = true; }
    bool extend(float) { ++extensions; return true; }
};
struct {
    Axis axis[ARM_COUNT];
    Spider::Travel travel[ARM_COUNT];
    void stop() { for (auto& a : axis) a.decompressing = false; }
} Maslow;
struct Calibration {
    int currentState = RETRACTED;
    bool extended[ARM_COUNT] = {};
    float extendDist = 650;
    uint32_t extendCallTimer = millis();
    void updateCenterXY() {}
    bool requestStateChange(int state) {
        bool success = false;
        switch (state) {
            ENTRY_CASE
            case EXTENDEDOUT: currentState = state; break;
        }
        return success;
    }
    void home() {
        switch (currentState) {
            UPDATE_CASE
        }
    }
};
int main() {
    Calibration c;
    for (float invalid : {0.f, -1.f, 2489.f, 2499.f, 2500.f, 2600.f, float(NAN)}) {
        c.extendDist = invalid;
        assert(!c.requestStateChange(EXTENDING));
        assert(c.currentState == RETRACTED);
    }
    c.extendDist=650;
    for (int attempt = 1; attempt <= 2; ++attempt) {
        now += 10000;
        assert(c.requestStateChange(EXTENDING));
        const uint32_t start = now;
        for (uint32_t elapsed : {1U, 150U, 151U, 250U, 251U, 350U, 351U, 699U}) {
            now = start + elapsed;
            if (elapsed == 250) assert(!c.requestStateChange(EXTENDING));
            c.home();
            assert(Maslow.axis[_BR].decompressing);
            assert(Maslow.axis[_BL].decompressing == (elapsed > 150));
            assert(Maslow.axis[_TR].decompressing == (elapsed > 250));
            assert(Maslow.axis[_TL].decompressing == (elapsed > 350));
            for (auto& a : Maslow.axis) assert(a.extensions == attempt - 1);
        }
        now = start + 700;
        c.home();
        for (auto& a : Maslow.axis) assert(a.extensions == attempt);
        assert(c.currentState == EXTENDEDOUT);
    }
}
'''.replace('ENTRY_CASE', source[entry:source.index('case EXTENDEDOUT:', entry)])
   .replace('UPDATE_CASE', source[update:source.index('case TAKING_SLACK:', update)]))

    def test_invalid_position_during_calibration_does_not_emit_warning(self):
        path = Path(__file__).resolve().parents[2] / 'src/Kinematics/MaslowKinematics.cpp'
        source = path.read_text(encoding='utf-8-sig')
        start = source.index('    bool MaslowKinematics::computeXYfromBeltLengths(')
        end = source.index('    float MaslowKinematics::measurementToXYPlane(', start)
        self.compile_and_run(r'''
#include <atomic>
#include "BeltGeometry.h"
#include <cassert>
#include <cmath>
#include <cstdint>
using std::abs;
using std::sqrt;
enum {_TL, _TR, Coord_X=0, Coord_Y=1};
constexpr int CALIBRATION_IN_PROGRESS=6, READY_TO_CUT=7;
uint32_t clockMs=100;
uint32_t millis(){return clockMs;}
int warnings=0;
#define log_warn(...) (++warnings)
struct {struct {int currentState=CALIBRATION_IN_PROGRESS;} calibration;} Maslow;
class MaslowKinematics {
public:
    float anchor_location[2][2]={{0,0},{100,0}};
    float _centerX=50, _centerY=0;
    bool computeXYfromBeltLengths(float,float,float&,float&) const;
};
METHOD
int main(){
    MaslowKinematics k;
    float x=99,y=99;
    for (int i=0;i<4000;++i){
        clockMs+=50;
        assert(!k.computeXYfromBeltLengths(10,20,x,y));
    }
    assert(warnings==0 && x==99 && y==99);
    Maslow.calibration.currentState=READY_TO_CUT;
    assert(!k.computeXYfromBeltLengths(10,20,x,y) && warnings==1);
    for(int i=0;i<99;++i){clockMs+=50;assert(!k.computeXYfromBeltLengths(10,20,x,y));}
    assert(warnings==1);
    clockMs+=50;
    assert(!k.computeXYfromBeltLengths(10,20,x,y) && warnings==2);
    // 相切时雅可比退化，保留原输出。可解且位于框内的交点仍应正确返回。
    assert(!k.computeXYfromBeltLengths(50,50,x,y) && x==99 && y==99);
    assert(k.computeXYfromBeltLengths(130,130,x,y) && x==0 && y==-120);
}
'''.replace('METHOD', source[start:end]))

    def test_alarm_stops_belt_operation_and_preserves_alarm(self):
        handlers = production_methods('Calibration.cpp', (
            'bool Calibration::beltOperationActive(', 'bool Calibration::abortBeltOperation('))
        methods = production_methods('Maslow.cpp', ('void Maslow_::handleControllerAlarm(', 'void Maslow_::reportLastAlarm('))
        self.compile_and_run(r'''
#include <cassert>
#include <cstdint>
#include <string>
using String=std::string;
enum {_TL,_TR,_BL,_BR,ARM_COUNT};
enum {UNKNOWN,RETRACTING,RETRACTED,EXTENDING,EXTENDEDOUT,TAKING_SLACK,CALIBRATION_IN_PROGRESS,READY_TO_CUT,RELEASE_TENSION};
enum class State {Idle,Homing,Alarm,ConfigAlarm};
uint32_t clockMs=100;
uint32_t millis(){return clockMs;}
int errors=0;
#define log_error(...) (++errors)
#define log_info(...) ((void)0)
struct {State current=State::Alarm; State state(){return current;} void set_state(State x){current=x;}} sys;
struct Axis {int resets=0,pids=0; void reset(){++resets;} void resetPID(){++pids;}};
class Calibration {
public:
    int currentState=CALIBRATION_IN_PROGRESS;
    bool retracting[ARM_COUNT]={true,true,true,true}, extended[ARM_COUNT]={true,true,true,true};
    int resets=0,overrides=0;
    bool beltOperationActive() const;
    bool abortBeltOperation(const String&);
    void clearMotorOverrides(){++overrides;}
    void resetCalibrationState(){++resets;}
    bool requestStateChange(int s){currentState=s;return true;}
};
class Maslow_ {
public:
    bool startupSelfTestsPassed=true;
    struct MotionDiagnostics {
        enum class Mode { Jog, Cycle };
        Mode mode = Mode::Jog;
        unsigned samples = 0;
    } motionDiagnostics;
    struct { unsigned id, count; } pendingJog;
    void finishMotion(bool) { motionDiagnostics.samples = 0; }
    Calibration calibration;
    Axis axis[ARM_COUNT];
    int stops=0, stale=0, watchdog=0;
    String lastAlarmReason;
    uint32_t lastAlarmReport=0;
    void handleControllerAlarm(const String&);
    void reportLastAlarm();
    void stopMotors(){++stops;}
    void resetUpdateWatchdog(){++watchdog;}
    void markBeltPositionsStale(){++stale;}
} Maslow;
HANDLERS
METHODS
int main(){
    Maslow.handleControllerAlarm("FluidNC ALARM:1");
    assert(Maslow.calibration.currentState==UNKNOWN);
    assert(sys.state()==State::Alarm && Maslow.stale==1 && Maslow.stops>0);
    assert(Maslow.calibration.resets==1 && Maslow.calibration.overrides==1);
    for(int i=0;i<4;++i){
        assert(!Maslow.calibration.retracting[i] && !Maslow.calibration.extended[i]);
        assert(Maslow.axis[i].resets==1 && Maslow.axis[i].pids==1);
    }
    assert(Maslow.lastAlarmReason=="FluidNC ALARM:1");
    int events=errors;
    Maslow.reportLastAlarm();
    assert(errors==events);
    clockMs+=5000;
    Maslow.reportLastAlarm();
    assert(errors==events+1);
    // 普通控制器报警不重置已经完成的带长状态。
    Maslow.calibration.currentState=READY_TO_CUT;
    Maslow.motionDiagnostics.mode=Maslow_::MotionDiagnostics::Mode::Cycle;
    Maslow.motionDiagnostics.samples=10;
    Maslow.handleControllerAlarm("FluidNC probe alarm");
    assert(!Maslow.motionDiagnostics.samples);
    assert(Maslow.calibration.currentState==READY_TO_CUT && Maslow.stale==1);
    Maslow.calibration.currentState=EXTENDING;
    sys.set_state(State::Homing);
    assert(Maslow.calibration.abortBeltOperation("encoder feedback failed"));
    assert(Maslow.calibration.currentState==UNKNOWN && sys.state()==State::Idle);
}
'''.replace('HANDLERS',handlers).replace('METHODS',methods))


if __name__ == '__main__':
    unittest.main()
