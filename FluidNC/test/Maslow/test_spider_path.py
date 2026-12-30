"""编译实际插补、坐标变换及配置校验函数。模拟规划入队，绝不触碰硬件。"""
import unittest
from test_spider_redesign import SRC, run_cpp


def extract(file, begin, end):
    source = (SRC / file).read_text(encoding="utf-8-sig")
    start = source.index(begin)
    return source[start:source.index(end, start)]


class SpiderPathTest(unittest.TestCase):
    def test_production_path_and_preflight(self):
        kin = "Kinematics/MaslowKinematics"
        # 使用生产类的实际字段和成员函数，移除只在嵌入式平台上的基类。
        header = extract(kin + ".h", "namespace Kinematics", "}  //  namespace Kinematics")
        header = header.replace(" : public KinematicSystem", "").replace(" override", "")
        header = header.replace("private:", "public:").replace("~MaslowKinematics();", "")
        paths = extract(kin + ".cpp", "    void MaslowKinematics::calculateCenter", "    bool MaslowKinematics::canHome")
        forward = extract(kin + ".cpp", "    bool MaslowKinematics::computeXYfromBeltLengths", "    void MaslowKinematics::releaseMotors")
        anchors = extract(kin + ".cpp", "    bool MaslowKinematics::setCalibrationAnchors", "    void MaslowKinematics::setSpoilboardThickness")
        arc = extract("MotionControl.cpp", "static void arcPass(", "// Execute dwell")
        home = extract("GCode.cpp", "            // Move to intermediate position before going home.", "            break;")
        run_cpp(r"""
#include <atomic>
#include <cstring>
#include "MaslowEnums.h"
#include "BeltGeometry.h"
#define log_error(expr) ((void)0)
#define log_warn(expr) ((void)0)
#define ARC_ANGULAR_TRAVEL_EPSILON 5e-7f
#define N_ARC_CORRECTION 12
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
using AxisMask = unsigned;
using MotorMask = unsigned;
namespace Configuration { class HandlerBase; }
enum { X_AXIS, Y_AXIS, Z_AXIS, A_AXIS, MAX_N_AXIS=6 };
struct plan_line_data_t {
    struct {
        bool inverseTime=false, rapidMotion=false, systemMotion=false, noFeedOverride=false;
        bool beltMotion=false, beltDebug=false;
    } motion;
    bool is_jog=false, beltTravelRejected=false;
    float feed_rate=20;
};
struct { unsigned _numberAxis=5; } axes;
struct { decltype(axes)* _axes=&axes; float _arcTolerance=.002f; } machine;
auto* config=&machine;
struct { bool abort(){return false;} } sys;
struct {
    float workAreaX=1500,workAreaY=800,workAreaCenterOffsetX=0,workAreaCenterOffsetY=0;
    float scaleX=1,scaleY=1;
    Spider::Travel travel[ARM_COUNT];
    bool beltDebug=false;
    struct { int currentState=READY_TO_CUT, orientation=HORIZONTAL; } calibration;
    void recordJogCommand(float*,float*,float){}
} Maslow;
unsigned millis(){return 0;}
float steps_to_mpos(int n,int){return n;}
int get_axis_motor_steps(int){return 42;}
void copyAxes(float* a,const float* b){std::memcpy(a,b,axes._numberAxis*sizeof(float));}
float vector_distance(float* a,float* b,int n){
    float v=0;
    while(n--){const float d=a[n]-b[n];v+=d*d;}
    return std::sqrt(v);
}
int submitted=0;
double totalMinutes=0;
bool mc_move_motors(float* target,plan_line_data_t* p){
    for(int i=0;i<4;++i)assert(Spider::insideStock(target[i]));
    ++submitted;
    if(p->motion.inverseTime)totalMinutes+=1./p->feed_rate;
    return true;
}
bool mc_linear(float*,plan_line_data_t*,float*);
""" + header + paths + forward + anchors + r"""
MaslowKinematics k;
MaslowKinematics* getMaslowKinematics(){return &k;}
}
using Kinematics::k;
bool mc_linear(float* t,plan_line_data_t* p,float* pos){
    p->beltTravelRejected=false;
    return k.cartesian_to_motors(t,p,pos);
}
""" + arc + r"""
enum class AxisCommand {None,Travel};
#define FAIL(code) return false
bool goHome(float* start, float* via, float* coord_data, plan_line_data_t* pl_data){
    struct {float* position;} gc_state{start};
    struct {struct {float* xyz;} values;} gc_block{{via}};
    auto axis_command=AxisCommand::Travel;
""" + home + r"""
    return true;
}
int main(){
    assert(k.setCalibrationAnchors(0,1200,1800,1200,1800));
    assert(!k.setCalibrationAnchors(10,1200,0,1200,1800));
    assert(!k.setCalibrationAnchors(0,1200,1800,NAN,1800));
    assert(!k.setCalibrationAnchors(0,1200,1800,1200,300));
    assert(k.getCenterX()==900 && k.getCenterY()==600);
    float target[]={15,20,0,0,0,999}, origin[6]={}, motor[6]={0,0,0,0,0,713};
    float restored[6]={0,0,0,3,4,777};
    Maslow.scaleX=1.002f; Maslow.scaleY=.998f;
    for(bool fixed:{true,false}) {
        k._fixedZ=fixed;
        const float length=k.computeTL(15,20,0);
        assert((length==k.computeTL(15,20,40))==fixed);
        for(int i=-6;i<=6;++i)for(int j=-3;j<=3;++j){
            float point[6]={float(i*100),float(j*100),17,0,0,0};
            k.transform_cartesian_to_motors(motor,point);
            k.motors_to_cartesian(restored,motor,5);
            for(int n=0;n<3;++n)assert(std::fabs(restored[n]-point[n])<.002);
            assert(motor[5]==713 && restored[5]==777 && restored[3]==0 && restored[4]==0);
        }
    }
    Maslow.scaleX=Maslow.scaleY=1; k._fixedZ=true;
    plan_line_data_t p;
    p.motion.inverseTime=true;
    Maslow.travel[_TL].maximum=900;
    assert(!mc_linear(target,&p,origin) && p.beltTravelRejected && !submitted);
    Maslow.travel[_TL].maximum=2489;
    assert(mc_linear(target,&p,origin));
    assert(submitted==5 && p.feed_rate==20 && p.motion.inverseTime);
    assert(std::fabs(totalMinutes-.05)<1.e-6);
    submitted=0;totalMinutes=0;
    float start[6]={100,0}, end[6]={100,0}, offset[6]={-100,0};
    mc_arc(end,&p,start,offset,100,0,1,2,false,1);
    assert(!p.beltTravelRejected && submitted>50 && std::fabs(totalMinutes-.05)<1.e-5);
    assert(p.feed_rate==20 && p.motion.inverseTime);
    submitted=0;start[0]=100;start[1]=0;
    Maslow.workAreaY=150;
    mc_arc(end,&p,start,offset,100,0,1,2,true,1);
    assert(p.beltTravelRejected && submitted==0 && start[0]==100 && start[1]==0);
    mc_arc(end,&p,start,offset,100,0,1,2,true,5000);
    assert(p.beltTravelRejected && submitted==0);
    float home[6]={0,90};
    assert(!goHome(start,target,home,&p) && !submitted && start[0]==100);
    home[1]=0;
    assert(goHome(start,target,home,&p) && submitted>0 && start[0]==0 && start[1]==0);
    submitted=0;
    Maslow.workAreaX=Maslow.workAreaY=4000;
    float a[6]={-1200,600}, b[6]={-600,600}; // 横穿 TL 内圈
    assert(!mc_linear(b,&p,a) && p.beltTravelRejected && !submitted);
    b[0]=1900;b[1]=0;
    assert(!mc_linear(b,&p,home) && p.beltTravelRejected && !submitted);
    axes._numberAxis=4;
    assert(!mc_linear(target,&p,home) && p.beltTravelRejected && !submitted);
    axes._numberAxis=5;
    k.setCalibrationAnchors(139.2f,3230.6f,4308.9f,3230.7f,4340.4f);
    assert(!mc_linear(target,&p,home) && p.beltTravelRejected && !submitted);
}
""")


    def test_shared_step_and_direction(self):
        standard = extract("Motors/StandardStepper.cpp", "    void StandardStepper::validate()", "\n}")
        tmc = extract("Motors/TMC2209Driver.cpp", "    void TMC2209Driver::validate()", "    void TMC2209Driver::init()")
        pulse = extract("Motors/StandardStepper.cpp", "    void IRAM_ATTR StandardStepper::step()", "    void IRAM_ATTR StandardStepper::set_disable")
        run_cpp(r"""
#include <cstring>
#include <string>
#define Assert(v,msg) do {if(!(v))throw 1;}while(false)
#define IRAM_ATTR
enum {RMT_CHANNEL_MAX=8};
struct Step {enum {RMT=0, I2S_STREAM, I2S_STATIC};};
using Stepping=Step;
struct Pin {
    int calls=0;
    bool wired=true;
    bool defined()const{return wired;}
    std::string label="gpio.15";
    std::string name()const{return label;}
    void on(){++calls;}
    void off(){++calls;}
    void write(bool){++calls;}
};
struct StandardStepper {
    Pin _step_pin,_dir_pin;
    int _rmt_chan_num=8;
    bool _sharedStepDir=false;
    virtual const char* name()const{return "standard";}
    void validate();
    void step();
    void unstep();
    void set_direction(bool);
};
struct TMC2209Driver: StandardStepper{
    bool _configuredSharedStepDir=false;
    int _uart_num=1,_addr=0,_microsteps=1,index=0;
    const char* name()const override{return "tmc_2209";}
    int dual_axis_index(){return index;}
    int axis_index(){return 0;}
    void validate();
};
struct Motor {StandardStepper* _driver;};
struct Axis {Motor* _motors[2];} axis;
struct {Axis* _axis[1]={&axis}; char letter='Z'; char axisName(int){return letter;}} axes;
struct {int _engine=3;} engine;
struct {decltype(axes)* _axes=&axes; decltype(engine)* _stepping=&engine; std::string _board="Maslow";} cfg;
auto* config=&cfg;
""" + standard + pulse + tmc + r"""
int main(){
    TMC2209Driver a,b;
    Motor first{&a},second{&b};
    axis._motors[0]=&first;axis._motors[1]=&second;
    b._addr=b.index=1;
    b._step_pin.wired=b._dir_pin.wired=false;
    auto rejects=[&](){try{b.validate();return false;}catch(...){return true;}};
    a.validate();
    assert(rejects());
    a._dir_pin.label="gpio.16";
    b._step_pin.wired=true;b._step_pin.label="gpio.46";
    b.validate();b.validate();
    assert(b._sharedStepDir);
    b.step();b.unstep();b.set_direction(true);
    assert(!b._step_pin.calls && !b._dir_pin.calls);
    axes.letter='A';b.validate();assert(!b._sharedStepDir);axes.letter='Z';
    cfg._board="Other";b.validate();assert(!b._sharedStepDir);cfg._board="Maslow";
    a._dir_pin.label="gpio.17";assert(rejects());a._dir_pin.label="gpio.16";
    b._step_pin.wired=false;
    b._configuredSharedStepDir=true;
    b.validate();
    for(auto* driver:{&a,&b}){
        driver->step();driver->unstep();driver->set_direction(true);
    }
    assert(a._step_pin.calls==2 && a._dir_pin.calls==1);
    assert(b._step_pin.calls==0 && b._dir_pin.calls==0);
    b.index=0;assert(rejects());b.index=1;
    b._addr=0;assert(rejects());b._addr=1;
    b._uart_num=2;assert(rejects());b._uart_num=1;
    b._microsteps=2;assert(rejects());b._microsteps=1;
    b._dir_pin.wired=true;assert(rejects());b._dir_pin.wired=false;
    a._step_pin.wired=false;assert(rejects());a._step_pin.wired=true;
    StandardStepper other;
    first._driver=&other;assert(rejects());
    first._driver=nullptr;assert(rejects());
    axis._motors[0]=nullptr;assert(rejects());
}
""")


if __name__ == "__main__":
    unittest.main()
