"""Spider 机械、测量、快照和控制边界。只编译主机代码，不访问设备。"""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

from host_compiler import compiler_command, executable

FLUID = Path(__file__).resolve().parents[2]
SRC = FLUID / "src"


def run_cpp(program):
    with tempfile.TemporaryDirectory() as directory:
        cpp = Path(directory) / "case.cpp"
        binary = executable(directory)
        cpp.write_text("#include <cassert>\n#include <cmath>\n" + program, encoding="utf-8")
        subprocess.run(compiler_command() + ["-std=c++11", "-I", str(SRC / "Maslow"), str(cpp), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


class SpiderRedesignTest(unittest.TestCase):
    def test_first_measurement_cannot_poison_frame(self):
        from test_spider_v2_feedback import production_methods
        body = production_methods("Calibration.cpp", ("bool Calibration::adjustFrameSizeToMatchFirstMeasurement(",))
        run_cpp(r"""
#include "SquareCalculation.cpp"
#include "MaslowEnums.h"
#define log_error(msg) ((void)0)
#define log_info(msg) ((void)0)
struct Frame {
    float value=0;
    int writes=0;
    void setFrameSize(float x){++writes;value=x;}
} frame;
Frame* getKinematics(){return &frame;}
static float** measurements=nullptr;
struct Calibration {
    int orientation=HORIZONTAL;
    float** calibration_data=nullptr;
    bool adjustFrameSizeToMatchFirstMeasurement();
};
""" + body + r"""
int main(){
    Calibration c;
    assert(!c.adjustFrameSizeToMatchFirstMeasurement());
    float* row=nullptr;
    c.calibration_data=&row;
    assert(!c.adjustFrameSizeToMatchFirstMeasurement());
    float good[]={800,800,800,800};
    row=good;
    assert(c.adjustFrameSizeToMatchFirstMeasurement() && frame.writes==1);
    assert(std::fabs(frame.value-800*std::sqrt(2.))<.001);
    float bad[]={700,1800,600,550};
    row=bad;
    assert(!c.adjustFrameSizeToMatchFirstMeasurement());
    bad[0]=NAN;assert(!c.adjustFrameSizeToMatchFirstMeasurement());
    bad[0]=-1;assert(!c.adjustFrameSizeToMatchFirstMeasurement());
    assert(frame.writes==1);
    c.orientation=VERTICAL;
    measurements=&row;row=good;
    assert(c.adjustFrameSizeToMatchFirstMeasurement() && frame.writes==2);
}
""")

    def test_magnet_and_active_test_sequence(self):
        from test_spider_v2_feedback import production_methods
        body = production_methods("MotorUnit.cpp", ("bool MotorUnit::magnetReady(",
            "bool MotorUnit::motor_test(", "bool MotorUnit::test("))
        run_cpp(r"""
#include <string>
#include <cstdint>
using String=std::string;
#define log_warn(x) ((void)0)
#define log_info(x) ((void)0)
constexpr int AS5600_OK=0;
uint32_t clock_ms=50;
uint32_t millis(){return clock_ms++;}
struct {
    bool error=false;
    String errorMessage;
    String axis_id_to_label(int){return "TL";}
    struct {bool ready=true;bool setPort(int){return ready;}} I2CMux;
} Maslow;
struct MotorUnit {
    int _encoderAddress=2;
    bool encoderReferenceValid=true, fresh=true;
    bool updateEncoderPosition(){return fresh;}
    bool encoderFeedbackFresh(uint32_t){return fresh;}
    struct {
        int writes=0,current=31; bool on=false;
        void forward(int){++writes;on=true;}
        int readCurrent(){return current;}
        void stop(){on=false;}
    } motor;
    struct {
        int value=0x20,error=0;
        uint8_t readStatus(){return value;}
        int lastError(){return error;}
    } encoder;
    bool magnetReady();
    bool motor_test();
    bool test();
};
""" + body + r"""
int main(){
    MotorUnit axis;
    for(int value:{0,8,16,24,40,56,255}){
        axis.encoder.value=value;
        assert(!axis.motor_test() && axis.motor.writes==0 && !axis.motor.on);
    }
    axis.encoder.value=51;axis.encoder.error=-103;
    assert(!axis.motor_test() && axis.motor.writes==0);
    axis.encoder.error=0;Maslow.I2CMux.ready=false;
    assert(!axis.test() && Maslow.error && axis.motor.writes==0);
    Maslow.error=false;Maslow.I2CMux.ready=true;axis.fresh=false;
    assert(!axis.motor_test() && axis.motor.writes==0);
    axis.fresh=true;
    for(int value:{48,51}){
        MotorUnit weak;
        weak.encoder.value=value;
        assert(weak.magnetReady() && weak.test() && !Maslow.error);
        assert(weak.motor.writes==1 && !weak.motor.on);
    }
    axis.encoder.value=32;
    assert(axis.test() && axis.motor.writes==1 && !axis.motor.on);
    axis.motor.current=0;
    assert(!axis.test() && Maslow.error && !axis.motor.on);
}
""")

    def test_actual_stall_and_follow_guard(self):
        from test_spider_v2_feedback import production_methods
        body=production_methods("Maslow.cpp", ("void Maslow_::safety_control(",))
        run_cpp(r"""
#include <cstdint>
#include <cstdlib>
#include <initializer_list>
using std::abs;
#define log_warn(x) ((void)0)
enum class State{Idle,Jog,Cycle,Hold};
struct { State mode=State::Cycle; State state(){return mode;} } sys;
uint32_t millis(){return 10;}
constexpr float MASLOW_POSITION_ERROR_LIMIT_MM=50;
constexpr int MASLOW_POSITION_ERROR_MAX_HITS=10;
struct Motor {
    int drive=0; double speed=0,error=0;
    double getMotorCurrent(){return 0;}
    int getDrivePWM(){return drive;}
    double getBeltSpeed(){return speed;}
    double getPositionError(){return error;}
};
struct Maslow_ {
    Motor axis[4]; int stops=0;
    void eStop(const char*){++stops;}
    void safety_control();
} Maslow;
""" + body + r"""
int main(){
    auto& m=Maslow;
    auto& a=m.axis[2];
    auto call=[&](unsigned n){while(n--)m.safety_control();};
    for(int sign:{1,-1}){
        m.stops=0;
        a.drive=sign*451;
        call(2500);a.speed=.11;call(1);a.speed=0;
        call(3000); assert(!m.stops);
        call(1);assert(m.stops==1);
        sys.mode=State::Idle;call(1);sys.mode=State::Cycle;
    }
    a.drive=450;m.stops=0;call(3001);assert(m.stops==0);
    a.error=-51;call(10);assert(m.stops==0);call(1);assert(m.stops==1);
}
""")

    def test_hardware_units(self):
        run_cpp(r"""
#include "SpiderHardware.h"
using namespace Spider;
int main() {
    static_assert(netLength == 2489 && beltCount == 4, "stock");
    static_assert(gearboxRatio == 60 && drumRatio == 1.5f, "ratio");
    assert(std::fabs(encoderTravel - 43.9736) < 1e-5);
    assert(std::fabs(layerRadius(0) * 2 - 75.29338) < 0.001);
    assert(std::fabs(speedAtRPM(ratedRPM, 2489) - 130.8997) < .001);
    assert(std::fabs(speedAtRPM(freeRPM, 0) - 262.82348) < .001);
    assert(std::fabs(choppingA - 2.2f) < .001);
    assert(std::fabs(ratedA * senseVoltsPerAmp - .48f) < 1e-6);
    float last = drumRadius(0);
    for (int length=0; length<=2489; ++length) {
        const float r = drumRadius(length);
        assert(r <= last && r >= 25 && r <= 38.5f);
        assert(std::fabs(gearboxRPM(speedAtRPM(-75, length), length) + 75) < 1e-4);
        last = r;
    }
    assert(!insideStock(0) && !insideStock(2489) && !insideStock(NAN) && !insideStock(INFINITY));
    assert(insideStock(2488.99));
}
""")

    def test_belt_geometry_and_reach(self):
        run_cpp(r"""
#include "BeltGeometry.h"
using namespace Spider;
int main() {
    const Point tl = {-900,600}, tr = {900,600}, center = {0,0};
    static_assert(endExtension == 10.0f, "Check belt end offset");
    const float off = outletRadius + endExtension;
    Travel window[4];
    assert(!allAllow(window,NAN) && allAllow(window,1000));
    window[2].maximum=1000;
    assert(!allAllow(window,1000));
    window[2].minimum=30;
    assert(!segmentInRange({-400,180},{400,180},center,0,0,off,window[2]));
    assert(segmentInRange({-400,181},{400,181},center,0,0,off,window[2]));
    window[3].minimum=window[3].maximum;
    assert(!allAllow(window,600));
    float x = 0, y = 0;
    for (int i=-600; i<=600; i+=25) for (int j=-300; j<=300; j+=25) {
        const float a = radialLength(tl.x-i, tl.y-j, 100, off);
        const float b = radialLength(tr.x-i, tr.y-j, -56, off);
        assert(intersectTop(tl,tr,toPlane(a,100,off),toPlane(b,-56,off),center,x,y));
        assert(std::fabs(x-i)<.001 && std::fabs(y-j)<.001);
    }
    assert(!intersectTop(tl,tl,500,500,center,x,y));
    assert(!intersectTop(tl,tr,900,900,center,x,y));
    assert(!intersectTop(tl,tr,900,NAN,center,x,y));
    assert(toPlane(50,50,off)==0 && toPlane(-500,10,off)==0);
    assert(radialLength(100,0,30,off)==0);
    assert(segmentInRange({0,0},{100,50},tl,0,50,off));
    assert(!segmentInRange({-400,0},{400,0},center,0,0,off));
    assert(!segmentInRange({200,0},{200,0},center,0,2500,off));
    assert(!segmentInRange({200,0},{2489+off,0},center,0,0,off));
    assert(!segmentInRange({NAN,0},{400,0},center,0,0,off));
    const float r = std::hypot(tl.x,tl.y);
    const Point outlet = {tl.x*140.25f/r,tl.y*140.25f/r};
    assert(std::fabs(fixedExitLength({100,50},tl,outlet,0,0,30)-971.60051)<.001);
    assert(std::fabs(fixedExitLength({100,50},tl,outlet,.02f,0,30)-971.36049)<.001);
}
""")

    def test_mux_four_channels_and_bus_faults(self):
        run_cpp(r"""
#include "BeltMux.h"
struct Bus {
    unsigned reg = 0, data = 0, writes = 0;
    bool nack = false, shortRead = false, noData = false, stuck = false, shortWrite = false;
    void beginTransmission(uint8_t a) { assert(a==0x70); }
    int write(uint8_t mask) {
        assert(mask==0 || mask==1 || mask==2 || mask==4 || mask==8);
        data=mask; return shortWrite ? 0 : 1;
    }
    int endTransmission() { ++writes; if (!nack) reg=data; return nack ? 1 : 0; }
    int requestFrom(uint8_t a, uint8_t count) { assert(a==0x70 && count==1); return !shortRead; }
    int available() { return !noData; }
    int read() { return (stuck ? 3 : reg) | 0xa0; }
};
int main() {
    Bus b; Spider::BeltMux<Bus> mux;
    assert(!mux.setPort(0));
    assert(mux.begin(b) && b.reg==0);
    for (int i=0; i<4; ++i) assert(mux.setPort(i) && b.reg==(1u<<i));
    assert(!mux.setPort(4) && b.reg==0);
    assert(!mux.setPort(255) && b.reg==0);
    b.nack=true; assert(!mux.setPort(1)); b.nack=false;
    for (auto flag : { &b.nack,&b.shortRead,&b.noData,&b.stuck,&b.shortWrite }) {
        *flag=true;
        assert(!mux.begin(b) && !mux.setPort(0));
        *flag=false;
        assert(mux.begin(b) && b.reg==0);
    }
}
""")

    def test_snapshot_rejects_mismatches_and_wraps_angle(self):
        run_cpp(r"""
#include "BeltSnapshot.h"
using namespace Spider;
int main() {
    BeltSnapshot s = {};
    auto& g = s.geometry;
    g.scaleX=g.scaleY=1; g.outlet=outletRadius; g.end=endExtension;
    for (auto& m:g.mmPerTurn) m=encoderTravel;
    assert(g.matches(g) && s.validPositions());
    auto t = g; t.directions=1; assert(!t.matches(g));
    t=g; t.anchor[2][2]=1; assert(!t.matches(g));
    t=g; t.mmPerTurn[3]=44; assert(!t.matches(g));
    t=g; t.scaleX=NAN; assert(!t.matches(g));
    t=g; t.fixedZ=1; assert(!t.matches(g));
    t=g; t.end=8; assert(!t.matches(g));
    t=g; t.end=30; assert(!t.matches(g));
    t=g; t.outlet=123.4f; assert(!t.matches(g));
    s.position[0]=1; assert(!s.validPositions());
    for (auto& v:s.position) v=500;
    Travel window[4];
    window[1].maximum=500;
    assert(!s.validPositions(window));
    s.angle[1]=4094; assert(s.adjust(1,2));
    assert(std::fabs(s.position[1]-(500.f-encoderTravel/1024))<.0001);
    assert(!s.adjust(3,1024) && !s.adjust(4,1) && !s.adjust(0,4096));
    s.position[3]=2488.99f; assert(s.adjust(3,4094)); assert(!s.validPositions());
    s.position[3]=NAN; assert(!s.validPositions());
}
""")

    def test_horizontal_low_speed_and_load_guard(self):
        run_cpp(r"""
#include "SpoolControl.h"
using namespace BeltMotion::Spool;
int main() {
    Coordinator c;
    Axis& pull = c.axes[0];
    Axis& pay = c.axes[3];
    // 2.5 mm/s：80 ms 只走 0.2 mm，旧门槛会漏掉该窗口。
    for (unsigned i=0; i<=3; ++i) {
        pull.command(i*80,500,500-i*.2,400,-800);
        pay.command(i*80,700,704+i*.2,40,800);
        c.update(i*80);
    }
    assert(pull.demand<-.19 && pay.demand>.19);
    assert(pay.spoolState==Axis::SpoolState::PayOutSlack);
    assert(pull.spoolTakeupLimitPwm==-600);
    assert(pull.command(245,500,499.39,400,-800)==-600);
    assert(pull.demand<-.19);
    pull.command(260,500,499.54,400,0);
    assert(!pull.spoolTakeupLimitPwm && pull.demand==0);
    Axis a;
    for(unsigned ms=0; ms<=2000; ms+=10) {
        int risk=a.loadRisk(ms,ms<1500?5:11,-1023);
        assert(risk==(ms<320?0:ms<2000?2:3));
    }
    assert(a.loadRisk(2010,0,0)==0);
    assert(a.loadRisk(2200,11,-1023)==0);
    a.spoolPayoutDebt=12;
    a.loadRisk(2400,-12,160);
    for(unsigned ms=2410;ms<=2720;ms+=10)a.loadRisk(ms,-12,160);
    assert(a.loadRisk(2730,-12,160)==2);
    Axis far;
    int pwm=0;
    for(unsigned ms=0;ms<=800;ms+=10){
        double length=700+ms*.003;
        double drive=far.command(ms,length,length,10,0,400,true);
        pwm=far.pacedDrive(ms,pwm,drive,0);
    }
    assert(far.extraTrim==60 && pwm==-260);
    assert(far.command(801,702.4,703.5,10,220,400,true,true)==0);
    assert(far.command(802,702.4,702.4,10,0,400,true,true)==-200 && far.extraTrim==0);
    assert(far.command(810,702.4,704.4,10,400,400,true)>0 && far.extraTrim==0);
    far.command(820,702.4,702.4,220,0,400,true);
    assert(far.extraTrim==0);
    assert(far.command(830,702.4,702.4,20,0,400,false)==-200);
    c.resetMotion();
    assert(!c.axes[3].spoolPayoutDebt && !c.axes[0].demand);
}
""")

    def test_horizontal_cap_recovery(self):
        run_cpp(r"""
#include "SpoolControl.h"
using namespace BeltMotion::Spool;
int main() {
    const double x[]={-500,500,-500,500}, y[]={500,500,-500,-500};
    Coordinator c;
    c.geometry.sample(0,0,x,y);
    c.geometry.sample(1,1,x,y);
    assert(c.geometry.cap==70);
    c.geometry.sample(2,2,x,y,true);
    assert(c.geometry.cap==40);
    c.update(100);
    assert(c.percent==40);
    c.geometry.cap=85;
    c.update(110);
    c.update(609);
    assert(c.percent==40);
    c.update(610);
    assert(c.percent==50);
    for(unsigned ms=1110;ms<=2610;ms+=500)c.update(ms);
    assert(c.percent==85);
    c.update(2620,2);
    assert(c.percent==40);
    c.update(2630);
    c.update(5629);
    assert(c.percent==40);
    c.update(5630);
    assert(c.percent==50);
    c.axes[0].spoolPayoutDebt=12;
    c.update(5640);
    assert(c.percent<=45);
    c.timeout(1,5650);
    c.update(5650);
    assert(c.percent==40);
}
""")

    def test_slew_never_defeats_caps(self):
        run_cpp(r"""
#include "SpoolControl.h"
using BeltMotion::Spool::Axis;
int main() {
    Axis probe;
    assert(probe.pacedDrive(0,0,600,2.5)==42);
    Axis a;
    assert(a.pacedDrive(0,0,-1023,0)==-25);
    assert(a.pacedDrive(0,-25,-500,1)==-25);
    assert(a.pacedDrive(2,-25,500,1)==0);
    assert(a.pacedDrive(2,0,500,1)==0);
    assert(a.pacedDrive(4,0,500,1)==10);
    assert(a.pacedDrive(6,10,2,0)==2);
    assert(a.pacedDrive(500,0,-1023,5)==-180);
    assert(a.pacedDrive(501,-180,0,0)==0);
    assert(a.pacedDrive(502,-900,NAN,1)==0);
    assert(a.pacedDrive(505,-900,-600,1)==-600);
    a.pacedDrive(0xfffffffdU,0,100,1);
    assert(a.pacedDrive(2,0,100,1)==25);
    unsigned now = 1000;
    for(int prev=-1023;prev<=1023;prev+=17) for(int cmd=-1023;cmd<=1023;cmd+=11) {
        const int out=a.pacedDrive(++now,prev,cmd,.2);
        assert(std::abs(out)<=std::abs(cmd) && out*cmd>=0 && std::abs(out)<=std::abs(prev)+5);
        if (prev*cmd<0) assert(out==0);
    }
}
""")

    def test_fallback_matches_external_profile(self):
        try:
            import yaml
        except ImportError:
            self.skipTest("读取配置需安装 PyYAML")
        standard=yaml.safe_load((FLUID/"data/maslow.yaml").read_text(encoding="utf8"))
        source=(SRC/"Machine/MachineConfig.cpp").read_text(encoding="utf8")
        fallback=yaml.safe_load(source.split('R"SPIDER(',1)[1].split(')SPIDER"',1)[0])
        def compare(part, expected, path):
            if isinstance(part,dict):
                for key,value in part.items():
                    if not path and key=="name":
                        continue
                    compare(value,expected[key],path+[key])
            else:
                self.assertEqual(part,expected,".".join(path))
        compare(fallback,standard,[])
        self.assertEqual(set(fallback["axes"]),set("abcdz"))
        for corner in ("TL","TR","BL","BR"):
            for bound in ("Min","Max"):
                self.assertNotIn("Maslow_"+corner+"_"+bound+"_mm",standard)
                self.assertIn('M + "_'+corner+'_'+bound+'_mm"',source)

    def test_profile_sources_and_motor_map(self):
        path = FLUID / "data/maslow.yaml"
        yaml = path.read_text(encoding="utf-8")
        fallback = (SRC / "Machine/MachineConfig.cpp").read_text(encoding="utf-8")
        for config in (yaml, fallback):
            self.assertIn("beltEndExtension: 10.0", config)
            self.assertIn("armLength: 140.25", config)
            self.assertIn("fixedZ: true", config)
            self.assertNotIn("shared_step_dir:", config)
            self.assertIn("step_pin: gpio.46", config)
            self.assertIn("step_pin: gpio.15", config)
            self.assertIn("direction_pin: gpio.16", config)
        self.assertIn("Maslow_Extend_Dist: 661.356445", yaml)
        source = (SRC / "Maslow/Maslow.cpp").read_text(encoding="utf-8")
        table = {"tl": (45, 21, 18, 2), "tr": (42, 41, 6, 1), "bl": (37, 36, 8, 3), "br": (9, 3, 7, 0)}
        for label, pins in table.items():
            for key, value in zip(("In1Pin", "In2Pin", "ADCPin", "EncoderLine"), pins):
                name = (label.upper() if key == "EncoderLine" else label) + key
                self.assertRegex(source, rf"#define\s+{name}\s+{value}\b")


if __name__ == "__main__":
    unittest.main()
