"""四带跟踪、速度估算与实际输出路径的主机回归。"""
import unittest

import test_spider_v2_feedback as host


class BeltMotionTest(unittest.TestCase):
    compile_and_run = host.SpiderV2FeedbackTest.compile_and_run

    def test_stage5_payout_and_limits(self):
        self.compile_and_run(r"""
#include "BeltMotionControl.h"
#include "BeltDebugLimits.h"
#include <cassert>
using namespace BeltMotion;
int main(){
    float r=3000, f=2500, a=500000;
    limitDebugBlock(r,f,a);
    assert(r==1200 && f==1200 && a==162000);
    r=800; f=500; a=90000;
    limitDebugBlock(r,f,a);
    assert(r==800 && f==500 && a==90000);
    Tracker t;
    t.requested=33;
    t.feedbackTime=100;
    t.outputActive=true;
    t.outputTime=90;
    assert(t.smoothPayout(100,347,1,320,0)==160);
    assert(t.smoothPayout(100,347,1,320,1)<160);
    assert(t.smoothPayout(100,-190,-.37,320,1)==-190);
    assert(t.shape(100,100,150,1,300,320,false)>32);
    assert(t.smoothPayout(100,-190,-.37,320,1)==-45);
    assert(t.smoothPayout(100,-400,-1.5,320,1)==-400);
    assert(t.smoothPayout(100,400,3,320,1)==400);
    assert(t.smoothPayout(140,400,1,320,1)==400);
    t.requested=-5;
    assert(t.smoothPayout(100,-400,-.3,320,1)==-400);
    t.recordDrive(2,60); t.recordDrive(-3,0); t.recordDrive(1,-45);
    assert(t.peakError==3 && t.reversals==1);
    t.reset();
    assert(!t.peakError && !t.reversals);
    t.observe(0,0,500,500);
    t.observe(80,80,504,500);
    assert(t.yielding);
    t.observe(90,90,504,501.4);
    assert(t.yielding);
    t.observe(100,100,504,501.7);
    assert(!t.yielding);
}
""")

    def test_precision_nominal_speeds(self):
        planner = (host.FIRMWARE.parent / "Planner.cpp").read_text(encoding="utf8")
        nominal = host.extract(planner, "float plan_compute_profile_nominal_speed(")
        begin = planner.index("    // Store programmed rate.")
        end = planner.index("    // TODO: Need to check this method", begin)
        code = planner[begin:end]
        self.compile_and_run(r"""
#include <cassert>
#include "BeltDebugLimits.h"
static int beltLimit=100;
struct plan_block_t {
    struct { bool rapidMotion=false, noFeedOverride=false, inverseTime=false, beltDebug=false;
             bool beltMotion=false, systemMotion=false; } motion;
    float rapid_rate=3000, programmed_rate=0, millimeters=160, acceleration=500000;
};
struct {float feed_rate=2500;} data;
struct {int f_override(){return 40;} int r_override(){return 25;}} sys;
constexpr float MINIMUM_FEED_RATE=1;
#define MIN(a,b) ((a)<(b)?(a):(b))
NOMINAL
float run(bool rapid, bool debug){
    plan_block_t b;
    auto* block=&b;
    auto* pl_data=&data;
    b.motion.rapidMotion=rapid;
    b.motion.beltDebug=debug;
    LIMITS
    assert(b.acceleration==(debug?162000:500000));
    return plan_compute_profile_nominal_speed(block);
}
int main(){
    auto near=[](float a,float b){return a-b<.001f && b-a<.001f;};
    assert(near(run(true,true),300) && near(run(false,true),480));
    assert(near(run(true,false),750) && near(run(false,false),1000));
}
""".replace("NOMINAL", nominal).replace("LIMITS", code))

    def test_debug_command(self):
        command = host.production_methods('../ProcessSettings.cpp', ('static Error maslow_belt_debug(',))
        self.compile_and_run(r"""
#include <cassert>
#include <cstring>
#include <sstream>
std::ostringstream logs;
#define log_info(x) logs << x
#define log_warn(x) logs << x
enum class Error {Ok, InvalidValue, IdleError, SystemGcLock};
enum class State {Idle, Cycle};
enum {HORIZONTAL, READY_TO_CUT};
struct Channel {} out;
namespace WebUI {using AuthenticationLevel=int;}
struct {State mode=State::Idle; State state(){return mode;}
    int f_override(){return 100;} int r_override(){return 100;}} sys;
bool queued=false;
bool plan_get_current_block(){return queued;}
Error checkMaslowMotion(){return Error::Ok;}
struct {
    bool safetyOn=true, beltDebug=false, fault=false;
    bool driverFaultActive(){return fault;}
    struct {int orientation=HORIZONTAL, currentState=READY_TO_CUT;
        bool beltOperationActive(){return false;}} calibration;
} Maslow;
METHOD
int main(){
    auto run=[](const char* arg){return maslow_belt_debug(arg,0,out);};
    assert(run(nullptr)==Error::Ok && !Maslow.beltDebug);
    assert(run("10")==Error::InvalidValue);
    queued=true;
    assert(run("1")==Error::IdleError);
    queued=false;
    Maslow.fault=true;
    assert(run("1")==Error::Ok && Maslow.beltDebug);
    assert(logs.str().find("GPIO40 LOW")!=std::string::npos);
    assert(run("0")==Error::Ok && !Maslow.beltDebug);
    Maslow.fault=false;
    Maslow.safetyOn=false;
    assert(run("1")==Error::SystemGcLock);
    Maslow.safetyOn=true;
    assert(run("1")==Error::Ok && Maslow.beltDebug);
    sys.mode=State::Cycle;
    assert(run("0")==Error::IdleError && Maslow.beltDebug);
    sys.mode=State::Idle;
    assert(run("0")==Error::Ok && !Maslow.beltDebug);
}
""".replace("METHOD",command))

    def test_motion_windows(self):
        self.compile_and_run(r"""
#include "BeltMotionControl.h"
#include <cassert>
using namespace BeltMotion;
int main() {
    static_assert(cutLength == 2500 && netLength == 2489, "one knot per belt");
    assert(estimatedRadius(2489) == coreRadius && estimatedRadius(2488) > coreRadius);
    assert(std::abs(Spider::layerRadius(550) - 35.2449f) < .01f);
    assert(std::abs(estimatedRadius(550) - 35.2449f) < .001f && std::abs(estimatedRadius(0) - 37.64669f) < .001f);
    assert(estimatedRadius(3000) == 25 && estimatedRadius(-10) == estimatedRadius(0));
    Tracker t;
    uint32_t start = UINT32_MAX - 99;
    for (int i=0; i<=100; ++i) {
        uint32_t now = start + 10*i;
        t.observe(now, now, 500 + i*.5f, 500 + i*.5f);
    }
    assert(std::abs(t.rpm - 20.32059f) < .002f && std::abs(t.measured-50)<.01);
    assert(!t.slow && t.efficiency == 1 && !t.debt);
    assert(t.command(0,0,0,false)==0);
    assert(t.command(900,5,900,false)==600);
    assert(t.command(200,0.01f,900,false)<=12.01f);
    t.reset();
    for (int i=0;i<=30;++i) t.observe(10*i,10*i,500+i*.2f,500);
    assert(t.slow && t.debt>5 && t.efficiency==0);
    assert(t.command(1023,6,120,false)==160);
    assert(t.command(1023,6,500,false)==600);
    t.observe(310,310,505,500);
    assert(!t.paying && !t.slow && t.debt==0 && t.rpm==0);
    t.observe(320,320,504,500);
    assert(t.command(-1000,-6,300,true)==-600);
    t.reset();
    for (int i=0;i<=75;++i) t.observe(i*10,i*10,1000+i*.01f,1000);
    assert(t.slow && t.debt>0.7f);
    for(int i=76;i<=125;++i) t.observe(i*10,i*10,1000+i*.01f,1000+(i-75)*.01f);
    assert(!t.slow);
    t.observe(1260,1250,1001.26f,1000.5f);
    assert(t.feedbackTime==1250);
    t.observe(1500,1500,1002,1001);
    assert(t.efficiency<0 && t.rpm==0 && !t.debt);
}
""")

    def test_stage4_follow_guard_and_history(self):
        self.compile_and_run(r"""
#include "BeltMotionControl.h"
#include <cassert>
using namespace BeltMotion;
int main(){
    FollowGuard g;
    // 50 mm 以下不降速、不暂停；超过 50 mm 持续 350 ms 才判严重失跟。
    assert(g.level(1000,3,-820)==0);
    assert(g.level(1010,49.9f,600)==0);
    assert(g.level(1020,50.5f,600)==0);
    for(uint32_t t=1030;t<1370;t+=10) assert(g.level(t,50.5f,600)==0);
    assert(g.level(1370,50.5f,600)==3);
    assert(g.level(1380,49.9f,600)==0);
    assert(g.level(1390,50.1f,600)==0);
    // 回落到阈值以下会重新计时。
    assert(g.level(1500,49.0f,600)==0);
    assert(g.level(1510,50.1f,600)==0);
    for(uint32_t t=1520;t<1860;t+=10) assert(g.level(t,50.1f,600)==0);
    assert(g.level(1860,50.1f,600)==3);
    History h;
    for(unsigned i=0;i<50;i++){
        auto* f=h.capture(100*i,false); assert(f); f->line=i;
        assert(!h.capture(100*i+30,false));
    }
    assert(h.count==32);
    for(int j=18;j<50;j++) {
        assert(h.pop(5000+120*j)->line==j);
        assert(!h.pop(5010+120*j));
    }
    assert(!h.capture(12000,true));
    h.clear(); assert(h.capture(12000,false));
    uint32_t start=UINT32_MAX-110;
    Traverse path;
    path.begin(start,30,40);
    assert(path.advance(start,0)==0);
    for(int i=1;i<=30;i++) path.advance(start+10*i,0);
    assert(path.speed==24);
    double prev=path.distance;
    path.advance(start+1300,0);
    assert(path.distance-prev<=.289);
    for(int i=1;i<=25;i++) path.advance(start+1300+10*i,6);
    assert(path.speed==7);
}
""")

    def test_stage4b_settle_and_release(self):
        self.compile_and_run(r"""
#include "BeltMotionControl.h"
#include <cassert>
using namespace BeltMotion;
int main() {
    HoldRecovery recover, stuck, fault;
    uint32_t start=UINT32_MAX-300;
    for (unsigned i=0; i<=6; ++i) {
        uint32_t t=start+200*i;
        assert(recover.deadline(t,7.5f-.3f*i,true)==(i<2 ? 1200U:1800U));
        assert(stuck.deadline(t,6,true)==1200U);
        assert(fault.deadline(t,7.5f-.3f*i,i!=1)==1200U);
    }
    assert(recover.deadline(start+1210,6.5,true)==1200U);
    Tracker t;
    t.paying=true; t.efficiency=1; t.requested=3; t.measured=3;
    assert(t.coordinate(10,80,1,10,400,0)<13);
    assert(t.coordinate(10,80,1,10,50,0)==80);
    assert(t.coordinate(10,80,1.6,10,400,0)==80);
    assert(t.coordinate(10,80,1,300,400,0)==80);
    t.slow=true;
    assert(t.coordinate(10,80,1,10,400,0)==80);
    t.slow=false;
    for(unsigned i=0;i<20;i++) {
        t.coordinate(i*10,-100,.5,10,50,1);
        t.shape(i*10,0,0,.5,10,50,false);
    }
    float relieved=t.coordinate(200,-100,.5,10,50,1);
    assert(relieved<0 && relieved>-25);
    assert(t.coordinate(200,-100,-.5,10,50,1)==-100);
    t.requested=-3;
    assert(t.coordinate(200,-100,.5,10,50,1)==-100);
    t.reset();
    assert(t.shape(300,0,100,.5,30,0,false)>0);
    assert(t.shape(310,0,-80,.5,30,0,false)==0);
    assert(t.shape(330,0,-80,.5,30,0,false)<0);
    assert(t.shape(340,0,90,2,30,0,false)>0);
}
""")

    def test_payout_coast(self):
        self.compile_and_run(r"""
#include "BeltMotionControl.h"
#include <cassert>
using namespace BeltMotion;
int main(){
    Tracker t;
    t.feedbackTime=UINT32_MAX-9;
    t.requested=10; t.measured=30;
    assert(t.coordinate(0,120,.7,20,0,0)==0 && t.coasting);
    assert(t.coordinate(2,120,.9,20,0,0)==0 && t.coasting);
    float fade=t.coordinate(4,120,1,20,0,0);
    assert(!t.coasting && fade>0 && fade<120);
    assert(t.coordinate(6,120,1.6,20,0,0)==120);
    assert(t.coordinate(7,-40,.7,20,0,0)==-40);
    assert(t.coordinate(25,120,.7,20,0,0)==120 && !t.coasting);
    t.feedbackTime=30;
    t.measured=10;
    assert(t.coordinate(30,120,.1,20,0,0)==120);
    t.measured=4;
    assert(t.coordinate(31,120,.1,20,0,0)==120);
    t.requested=-4;
    assert(t.coordinate(32,-60,.1,20,0,0)==-60);
}
""")

    def test_stage4_output(self):
        self.compile_and_run(r"""
#include "BeltMotionControl.h"
#include <cassert>
using namespace BeltMotion;
int main(){
    assert(releaseDemand(100,.6,10,10,0,300)<releaseDemand(100,.6,10,10,0,0));
    assert(releaseDemand(100,1.5,10,10,0,300)==100);
    assert(releaseDemand(100,.6,10,0,0,300)==100);
    assert(releaseDemand(100,.6,10,10,300,300)==100);
    assert(releaseDemand(-100,.6,10,10,0,300)==-100);
    assert(smoothDrive(0,20,.5,25)==0 && smoothDrive(25,20,.5,25)==20);
    Tracker t;
    assert(t.shape(100,0,400,1,0,300,false)==25);
    assert(t.shape(110,25,-400,-1,0,300,false)==0);
    assert(t.shape(120,0,-400,-1,0,300,false)==-50);
    t.requested=-20;
    assert(t.shape(130,-990,-600,-5,0,300,true)==-600);
    for(unsigned i=0;i<40;i++){
        t.observe(i*10,i*10,500+i,500+i);
        t.preload(i*10,400,500+i,0,20,true);
    }
    const float trim=t.trim;
    t.observe(400,400,538,539);
    assert(trim>0 && t.trim==trim && !t.paying);
    MoveAxis sample;
    sample.update(100,100,100,40,100,0);
    sample.update(110,100,101,40,100,0);
    float velocity=sample.measuredSpeed;
    sample.update(115,100,101,40,100,5);
    assert(velocity>0 && sample.measuredSpeed==velocity);
}
""")

    def test_replay_after_hold_and_stop(self):
        method = host.production_methods('Maslow.cpp', ('void Maslow_::serviceBeltHistory(',))
        self.compile_and_run(r"""
#include "BeltMotionControl.h"
#include <cassert>
#include <cstdio>
#include <sstream>
std::ostringstream logs;
#define log_info(x) logs << x << '\n'
enum class State { Cycle, Hold };
struct { struct { bool holdComplete=false; } bit; } suspended;
struct { State mode=State::Cycle; State state(){return mode;} int f_override(){return 85;} int r_override(){return 50;}
    auto suspend(){return suspended;} } sys;
uint32_t nowMs=200;
uint32_t millis(){return nowMs;}
struct Block{int file_line_number=27;} block;
Block* plan_get_current_block(){return &block;}
constexpr int ARM_COUNT=4;
struct Maslow_ {
    bool error=false, beltHoldRequested=false;
    uint32_t beltHoldTime=0;
    BeltMotion::History beltHistory;
    BeltMotion::Tracker beltTrack[4];
    struct Motor{
        double getPosition(){return 480;} double getTarget(){return 479;}
        int getDrivePWM(){return -120;} double getMotorCurrent(){return 71;}
    } axis[4];
    const char* armLabel(int i){return i==0?"TL":"other";}
    void serviceBeltHistory();
};
METHOD
int main(){
    Maslow_ m;
    m.beltTrack[0].requested=-2;
    m.serviceBeltHistory();
    nowMs+=100;
    m.serviceBeltHistory();
    sys.mode=State::Hold;
    m.serviceBeltHistory();
    assert(logs.str().empty());
    suspended.bit.holdComplete=true;
    m.serviceBeltHistory();
    assert(logs.str().find("BELT_REPLAY ms=200 line=27 f=85 TL=480.00,479.00,-20,0,-120,71")!=std::string::npos);
    assert(logs.str().find(" r=50")!=std::string::npos);
    assert(m.beltHistory.count==1);
    m.error=true;
    nowMs+=130;
    m.serviceBeltHistory();
    assert(!m.beltHistory.count);
    m.error=false;
    sys.mode=State::Cycle;
    m.serviceBeltHistory();
    assert(m.beltHistory.count==1 && !m.beltHistory.frozen);
}
""".replace('METHOD', method))

    def test_distance_and_load(self):
        self.compile_and_run(r"""
#include "BeltMotionControl.h"
#include <cassert>
int main() {
    BeltMotion::Tracker near, far;
    for(unsigned t=0;t<=500;t+=10) {
        near.observe(t,t,420,420);
        far.observe(t,t,790,790);
        near.preload(t,420,420,0,10,true);
        far.preload(t,420,790,0,10,true);
    }
    // 预紧不再因误差阈值或低电流门槛清零，长带相对短带有更高补偿但仍受上限约束。
    assert(far.trim>near.trim && near.trim>80 && far.trim<=BeltMotion::preloadMaxPWM);
    assert(far.command(0,0,10,false)<0);
    assert(far.command(0,0,10,true)<0);
    // 小误差时预紧可令输出保持收带取向，而不是在零误差直接归零松带。
    assert(far.command(40,.2,10,false)<0);
    far.preload(510,420,790,.6,0,true);
    assert(far.trim>80);
    far.preload(520,420,790,0,200,true);
    assert(far.trim>0 && far.trim<BeltMotion::preloadMaxPWM);
    const float before=far.trim;
    far.preload(530,420,790,0,600,true);
    assert(far.trim>=0 && far.trim<before);
    far.preload(540,420,790,0,1500,true);
    assert(!far.trim);
    far.preload(550,420,790,0,10,true);
    far.preload(560,420,790,0,10,false);
    assert(!far.trim);
    far.requested=-15;
    assert(!far.overloaded(UINT32_MAX-200,6,-1023));
    assert(far.overloaded(60,7,-1023));
    assert(!far.overloaded(70,7,-500));
    assert(!far.overloaded(80,7,-1023));
    far.reset();
    assert(!far.stressed && !far.trim);
}
""")

    def test_calibration_move_controller(self):
        self.compile_and_run(r"""
#include "BeltMotionControl.h"
#include <cassert>
#include <cmath>
int main() {
    BeltMotion::MoveAxis m;
    uint32_t t = 0;
    assert(m.update(t, 100, 100, 50, 100) == 0);
    float previous = 0;
    for (int i = 1; i <= 60; ++i) {
        t = i * 10;
        float d = m.update(t, 100, 100, 50, 100);
        assert(std::abs(d - previous) <= 25.01f);
        previous = d;
    }
    // 静止时保留收带预紧，输出有斜率且不超过收回限幅。
    assert(m.drive < -50 && m.drive >= -800 && m.trim > 60);
    // 目标连续外放且实际落后时，速度前馈与位置误差给出正向放带且限幅 600。
    m.reset();
    t = 0;
    m.update(t, 100, 100, 40, 100);
    previous = 0;
    for (int i = 1; i <= 120; ++i) {
        t = i * 10;
        const float target = 100 + i * 0.2f;
        const float d = m.update(t, target, target - 1.2f, 40, 100);
        assert(std::abs(d - previous) <= 25.01f);
        previous = d;
    }
    assert(m.drive > 50 && m.drive <= 600);
    // 预紧降低后输出可以随目标反向平滑切换，不发生跳变。
    for (int i = 121; i <= 140; ++i) {
        t = i * 10;
        const float target = 100 + i * 0.2f;
        const float d = m.update(t, target, target + 0.8f, 40, 100);
        assert(std::abs(d - previous) <= 25.01f);
        previous = d;
    }
    assert(m.drive < 0);
    m.update(t + 200, 100, 100, 100, 100);
    assert(!m.active && m.drive == 0);
}
""")


    def test_ready_idle_hold_deadband_slew_and_feedback(self):
        methods = host.production_methods('MotorUnit.cpp', (
            'void MotorUnit::resetIdleHold(', 'bool MotorUnit::holdIdleReference(',
        ))
        self.compile_and_run(r"""
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include "IdleHold.h"
uint32_t nowMs = 0;
uint32_t millis() { return nowMs; }
struct FakePID { void reset() {} } positionPID;
class MotorUnit {
public:
    bool fresh = true;
    double pos = 500, setpoint = 0, _commandPWM = 0, lastDrive = 0;
    int stopCalls = 0;
    IdleHold::Controller idleHoldController;
    bool encoderFeedbackFresh(uint32_t) { return fresh; }
    double getPosition() { return pos; }
    void driveLinear(double pwm) { lastDrive = pwm; _commandPWM = std::lround(pwm); }
    void stop() { ++stopCalls; lastDrive = 0; _commandPWM = 0; resetIdleHold(); }
    void resetIdleHold();
    bool holdIdleReference(uint32_t now);
};
METHODS
int main() {
    MotorUnit m;
    uint32_t t = 1000;
    m._commandPWM = -908;
    assert(m.holdIdleReference(t));
    assert(m.setpoint == 500 && m.idleHoldController.active && m.lastDrive == 0);
    for (double offset : {0.0, .1, -.1, .2, -.2}) {
        m.pos = 500 + offset;
        assert(m.holdIdleReference(t+=10) && std::lround(m.lastDrive)==0);
    }
    m.pos = 500.5;
    assert(m.holdIdleReference(t+=10) && m.lastDrive==-25);
    assert(m.holdIdleReference(t+=10) && std::lround(m.lastDrive)==-30);
    m.pos = 498;
    assert(m.holdIdleReference(t+=10) && m.lastDrive==0);
    assert(m.holdIdleReference(t+=10) && m.lastDrive==25);
    assert(m.holdIdleReference(t+=40) && m.lastDrive==100);
    m.pos = 500;
    assert(m.holdIdleReference(t+=10) && m.lastDrive==0);
    m.pos = 502;
    assert(m.holdIdleReference(t+=50) && m.lastDrive==-100);
    m.fresh = false;
    assert(!m.holdIdleReference(t + 10));
    assert(m.stopCalls == 1 && !m.idleHoldController.active && m.lastDrive == 0);
    m.fresh = true;
    assert(m.holdIdleReference(UINT32_MAX-4) && m.setpoint==502 && m.lastDrive==0);
    m.pos = 503;
    assert(m.holdIdleReference(5) && m.lastDrive==-25);
    assert(!m.holdIdleReference(106) && m.lastDrive==0);
    m.pos = NAN;
    assert(!m.holdIdleReference(107) && !m.idleHoldController.active);
}
""".replace('METHODS', methods))

    def test_idle_diagnostics_capture_oscillation(self):
        methods = host.production_methods('Maslow.cpp', ('void Maslow_::recordIdleHold(',))
        self.compile_and_run(r"""
#include "IdleHold.h"
#include <cassert>
#include <sstream>
#include <string>
std::ostringstream logs;
#define log_info(x) (logs << x << "\n")
enum class State { Idle, Jog, Cycle, Hold, Homing };
enum { _TL, _TR, _BL, _BR, ARM_COUNT };
struct Maslow_ {
    struct Axis {
        double pos=500;
        int pwm=0;
        double getPosition(){return pos;}
        double getTarget(){return 500;}
        int getDrivePWM(){return pwm;}
    } axis[ARM_COUNT];
    uint32_t jogCommandId=7, idleStart=0, idleLastLog=0, idleJogId=0;
    bool idleLogging=false;
    IdleHold::Window idleWindows[ARM_COUNT];
    int armLabel(int arm){return arm;}
    void recordIdleHold(uint32_t, State);
};
METHODS
int main(){
    Maslow_ m;
    auto& a=m.axis[_BR];
    const uint32_t t=UINT32_MAX-300;
    m.recordIdleHold(t,State::Jog);
    a.pos=500.5; a.pwm=-30; m.recordIdleHold(t+100,State::Idle);
    a.pos=500; a.pwm=0; m.recordIdleHold(t+200,State::Idle);
    a.pos=499.5; a.pwm=30; m.recordIdleHold(t+300,State::Idle);
    a.pos=500; a.pwm=0; m.recordIdleHold(t+999,State::Idle);
    assert(logs.str().empty());
    m.recordIdleHold(t+1000,State::Idle);
    assert(logs.str().find("IDLEHOLD ms=1000 jog=7 axis=3 pos=500 delta_mm=0 span_mm=1 pwm=0 peak_pwm=30 flips=1")!=std::string::npos);
    a.pwm=-10; m.recordIdleHold(t+2000,State::Idle);
    assert(logs.str().find("span_mm=0 pwm=-10 peak_pwm=10 flips=1")!=std::string::npos);
    for(unsigned i=3;i<=5;++i) m.recordIdleHold(t+1000*i,State::Idle);
    assert(!m.idleLogging);
    const auto done=logs.str();
    m.recordIdleHold(t+6000,State::Idle);
    assert(done==logs.str());
    m.recordIdleHold(t+6100,State::Cycle);
    assert(m.idleLogging && m.idleJogId==0 && m.idleWindows[_BR].flips==0);
    m.recordIdleHold(t+6200,State::Homing);
    assert(!m.idleLogging);
}
""".replace('METHODS', methods))

    def test_motor_independent_motion_and_guards(self):
        methods = host.production_methods('MotorUnit.cpp', ('void MotorUnit::driveLinear(',))
        methods += host.production_methods('Maslow.cpp', (
            'void Maslow_::recomputePID(', 'void Maslow_::stopMotors('))
        self.compile_and_run(r"""
#include "BeltMotionControl.h"
#include "WheelMotion.h"
#include <cassert>
#include <string>
using String = std::string;
#define log_info(...) ((void)0)
#define log_warn(...) ((void)0)
enum { _TL, _TR, _BL, _BR, ARM_COUNT };
enum { BACKWARD, FORWARD, coolingFanPin, HIGH };
enum class State { Jog, Cycle, Hold };
void digitalWrite(int,int) {}
constexpr int HORIZONTAL=0;
int feedOverrideEvent=0, rapidOverrideEvent=0, feedHoldEvent=0, percent=100, rapid=100, holds=0;
struct Block {int file_line_number=82;};
Block* plan_get_current_block(){return nullptr;}
void plan_set_belt_limit(int) {}
void protocol_send_event(int* e){assert(e==&feedHoldEvent);++holds;}
struct { struct {bool holdComplete=false;} bit; } holdFlags;
struct { auto suspend(){return holdFlags;} int f_override(){return percent;} int r_override(){return rapid;} State mode = State::Jog; State state(){return mode;} } sys;
uint32_t nowMs;
uint32_t millis(){return nowMs;}
struct MotorUnit {
    double pos=500, target=500, _commandPWM=0;
    bool fresh=true;
    struct Driver {
        int pwm=0;
        void stop(){pwm=0;}
        void runAtSpeed(int d,int v){pwm=d==FORWARD?v:-v;}
    } motor;
    void driveLinear(double);
    void stop(){motor.stop();_commandPWM=0;}
    bool encoderFeedbackFresh(uint32_t){return fresh;}
    uint32_t getEncoderFeedbackAge(uint32_t){return 0;}
    double getPosition(){return pos;}
    double getTarget(){return target;}
    double getPositionError(){return pos-target;}
    double positionCommand(){return (target-pos)*200;}
    int getDrivePWM(){return motor.pwm;}
    double getMotorCurrent(){return 100;}
    void recomputePID(){driveLinear(positionCommand());}
    void resetIdleHold(){}
};
struct Maslow_ {
    MotorUnit axis[4];
    BeltMotion::Tracker beltTrack[4];
    unsigned lastBeltDerate=0,spoolLogTime=0, beltHoldTime=0;
    BeltMotion::HoldRecovery beltRecovery;
    unsigned holdLogTime=0;
    bool beltHoldRequested=false;
    BeltMotion::FollowGuard followGuard[4];
    WheelMotion::Output wheelOutput[ARM_COUNT];
    WheelMotion::LoadGuard loadGuard[ARM_COUNT];
    WheelMotion::SlackGuard slackGuard[ARM_COUNT];
    WheelMotion::FeedGuard feedGuard;
    bool servoFaultReported=false, safetyOn=true, beltDebug=false;
    struct {int orientation=0;} calibration;
    bool alarm=false;
    void recomputePID();
    void stopMotors();
    const char* armLabel(int){return "BR";}
    void eStop(String){alarm=true;stopMotors();}
};
METHODS
int main(){
    Maslow_ probe;
    for(int i=0;i<80;++i) {
        nowMs = i*10;
        probe.axis[_TL].target = probe.axis[_TL].pos = 400-i*.1;
        probe.axis[_BR].target = probe.axis[_BR].pos = 790+i*.1;
        probe.recomputePID();
    }
    // 远近带零误差时均无偏置；暂停保留原有 200 PWM，恢复运动时撤销。
    for (auto mode : {State::Jog, State::Cycle, State::Hold, State::Cycle}) {
        sys.mode=mode;
        nowMs+=10;
        probe.recomputePID();
        for(int i=0;i<4;++i) {
            assert(probe.axis[i].motor.pwm == (mode==State::Hold ? -200 : 0));
            assert(probe.beltTrack[i].trim==0);
        }
    }
    // 过渡区两侧均按 |误差|/0.3 缩放，保留整数截断；边界及以外不减弱。
    for (auto mode : {State::Cycle, State::Jog}) {
        sys.mode=mode;
        for (int sign : {1,-1}) {
            Maslow_ soft;
            auto& motor=soft.axis[_TL];
            motor.pos=0;
            const double gaps[]={0, .05, .1, .15, .2, .299, .3, .305, .5};
            const int expected[]={0, 1, 6, 15, 26, 59, 60, 61, 100};
            for (unsigned i=0; i<sizeof(gaps)/sizeof(gaps[0]); ++i) {
                motor.target=sign*gaps[i];
                nowMs+=10;
                soft.recomputePID();
                assert(motor.motor.pwm==sign*expected[i]);
            }
            motor.target=-sign*.15;
            nowMs+=10;
            soft.recomputePID();
            assert(motor.motor.pwm==0);
            nowMs+=10;
            soft.recomputePID();
            assert(motor.motor.pwm==-sign*15);
        }
    }
    // 正负半毫米误差经 P=200 得到正负 100，换向第一帧回零。
    for (auto mode : {State::Cycle, State::Jog}) {
        sys.mode=mode;
        for (int sign : {1,-1}) {
            probe.axis[_BR].target=probe.axis[_BR].pos+sign*.5;
            for (int j=0;j<4;++j) {
                nowMs+=10;
                probe.recomputePID();
                if (!j && sign<0) assert(probe.axis[_BR].motor.pwm==0);
            }
            assert(probe.axis[_BR].motor.pwm==sign*100);
        }
    }
    probe.axis[_BR].target=probe.axis[_BR].pos;
    probe.calibration.orientation=1;
    nowMs+=10;
    probe.recomputePID();
    for(auto& motor:probe.axis) assert(motor.motor.pwm==0);
    probe.calibration.orientation=0;
    probe.axis[_TR].pos+=5;
    nowMs+=10;
    probe.recomputePID();
    assert(probe.beltTrack[_BR].trim==0);
    // 恢复水平控制的第一帧只允许按实际时差增力，后续仍可持续收带。
    assert(probe.axis[_TR].motor.pwm < 0 && probe.axis[_TR].motor.pwm >= -180);
    for (int i=0; i<3; ++i) { nowMs+=10; probe.recomputePID(); }
    assert(probe.axis[_TR].motor.pwm < -200);
    Maslow_ m;
    auto& a=m.axis[_TR];
    a.driveLinear(-1); assert(a.motor.pwm==-1);
    a.driveLinear(1); assert(a.motor.pwm==1);
    a.driveLinear(2000); assert(a.motor.pwm==1023);
    a.driveLinear(NAN); assert(a.motor.pwm==0);
    // 112912.167 日志中的 2.73 mm 误差，两个方向均可平滑达到 546 PWM。
    for (auto mode : {State::Cycle, State::Jog}) {
        sys.mode=mode;
        Maslow_ symmetric;
        auto& pay=symmetric.axis[_TL];
        auto& pull=symmetric.axis[_BR];
        pay.pos=pull.pos=0;
        pay.target=2.73;
        pull.target=-2.73;
        for(int i=0;i<10;++i) {
            nowMs+=10;
            symmetric.recomputePID();
            assert(pay.motor.pwm==-pull.motor.pwm);
        }
        assert(pay.motor.pwm==546 && !symmetric.alarm);
    }
    // BL 放带和 TR 收带的满量程对称，暂停仍沿用独立限制。
    for(int i=0;i<=30;++i){
        nowMs+=10;
        a.target=500-i*.2;
        m.axis[_BL].target=500+i*.2;
        m.recomputePID();
    }
    assert(m.axis[_BL].motor.pwm==1023 && a.motor.pwm==-1023);
    sys.mode=State::Hold;
    m.recomputePID();
    assert(!m.beltTrack[_BL].active && a.motor.pwm==-1023 && m.axis[_BL].motor.pwm==200);
    sys.mode=State::Cycle;
    m.recomputePID();
    assert(m.beltTrack[_BL].active && !m.beltTrack[_BL].debt);
    // 满力且持续 5.5 mm 时先限速，不改用户倍率；原 50 mm 失跟暂停仍生效。
    percent=100; rapid=100; holds=0;
    Maslow_ medium;
    for(int i=0;i<20;++i){nowMs+=10; medium.recomputePID();}
    auto& b=medium.axis[_TR];
    for(int i=0;i<120;++i) {
        nowMs+=10;
        b.target-=.1;
        b.pos=b.target+5.5;
        medium.recomputePID();
    }
    assert(medium.feedGuard.percent==40 && percent==100 && rapid==100 && holds==0 && !medium.alarm);
    b.pos=b.target+50.5;
    for(int i=0;i<36;++i){nowMs+=10; medium.recomputePID();}
    assert(holds==1 && medium.beltHoldRequested && !medium.alarm);
    sys.mode=State::Hold;
    holdFlags.bit.holdComplete=true;
    medium.recomputePID();
    assert(b.motor.pwm==-500 && b.getPositionError()>50);
    holdFlags.bit.holdComplete=false;
    sys.mode=State::Cycle;
    for(int i=0;i<51;++i){nowMs+=10; medium.recomputePID();}
    assert(medium.alarm);
    Maslow_ debug;
    debug.beltDebug=true;
    sys.mode=State::Cycle;
    debug.recomputePID();
    assert(!debug.alarm);
    debug.servoFaultReported=true;
    for(auto state : {State::Cycle, State::Jog, State::Hold}) {
        sys.mode=state;
        debug.recomputePID();
    }
    assert(!debug.alarm);
    sys.mode=State::Cycle;
    debug.axis[_TL].pos=550.1;
    for(int i=0;i<40;++i){nowMs+=10; debug.recomputePID();}
    assert(debug.beltHoldRequested && !debug.beltRecovery.unsafe && !debug.alarm);
    debug.safetyOn=false;
    debug.recomputePID();
    assert(debug.alarm);
    m.axis[_BR].fresh=false;
    m.recomputePID();
    assert(m.alarm);
    for (int i=0;i<4;++i) assert(m.axis[i].motor.pwm==0);
}
""".replace('METHODS', methods))

    def test_position_guard_in_all_motion_modes(self):
        method = host.production_methods('Maslow.cpp', ('void Maslow_::safety_control(',))
        self.compile_and_run(r"""
#include <cassert>
#include <cmath>
#include <initializer_list>
using std::abs;
#define log_warn(...) ((void)0)
#define String(x) 0
unsigned millis(){return 100;}
static constexpr float MASLOW_POSITION_ERROR_LIMIT_MM = 50.0f;
static constexpr int MASLOW_POSITION_ERROR_MAX_HITS = 10;
enum class State { Jog, Cycle, Hold, Idle };
struct { State mode; State state(){return mode;} } sys;
struct Axis {
    double error=0;
    double getPositionError(){return error;}
    double getBeltSpeed(){return 0;}
    double getMotorCurrent(){return 0;}
    double power=0;
    int getDrivePWM(){return static_cast<int>(power);}
};
struct Maslow_ {
    Axis axis[4];
    bool stopped=false;
    void safety_control();
    void panic(int){assert(false);}
    void eStop(const char*){stopped=true;}
} Maslow;
METHOD
int main(){
    // 负向收带和正向放带都需要累计。中断条件清零，告警消隐不影响保护。
    for (int sign : {-1,1}) {
        sys.mode = State::Cycle;
        Maslow.stopped = false;
        auto &a = Maslow.axis[1];
        a.error = 2;
        a.power = sign * 451;
        for (int i=0; i<2999; ++i) Maslow.safety_control();
        a.power = 450;
        Maslow.safety_control();
        a.power = sign * 451;
        for (int i=0; i<3000; ++i) Maslow.safety_control();
        assert(!Maslow.stopped);
        Maslow.safety_control();
        assert(Maslow.stopped);
        a.power = a.error = 0;
    }
    for(auto state : {State::Jog,State::Cycle,State::Hold}){
        Maslow.stopped=false;
        sys.mode=state;
        Maslow.axis[2].error=50;
        for(int i=0;i<12;++i) Maslow.safety_control();
        Maslow.axis[2].error=-50.1;
        for(int i=0;i<10;++i) Maslow.safety_control();
        assert(!Maslow.stopped);
        Maslow.safety_control();
        assert(Maslow.stopped);
        sys.mode=State::Idle;
        Maslow.safety_control();
    }
}
""".replace('METHOD', method))
