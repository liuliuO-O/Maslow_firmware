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
    bool fresh=true;
    bool hasFreshEncoderPosition(unsigned long) const { return fresh; }
    uint32_t failures=0,steps=0;
    double getPosition(){return position;}
    double getTarget(){return target;}
    double getMotorPower(){return pwm;}
    uint32_t getEncoderReadFailures(){return failures;}
    uint32_t getEncoderLargeSteps(){return steps;}
    void setTarget(double p){target=p;++sets;}
    void stop(){pwm=0;++stops;}
    void reset(){}
    void resetPID(){}
    double recomputePID(){++pids;pwm=std::max(-1023.0,std::min(1023.0,(target-position)*300));return pwm;}
    bool pull_tight(int adc){lastThreshold=adc;++pulls;pwm=-500;if(pulls>=finishAfter){stop();return true;}return false;}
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
    tick(6);
    assert(Maslow.axis[_BR].lastThreshold == 850);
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

    def test_bootstrap_travel_tracks_measured_lengths_and_stops_on_faults(self):
        root = Path(__file__).resolve().parents[3]
        source = (root / "FluidNC/src/Maslow/Calibration.cpp").read_text(encoding="utf-8-sig")
        constants = "\n".join(re.findall(
            r"^\s*(?:constexpr double (?:FITNESS_|calibrationMovePauseTrackingErrorMm)|static constexpr float BOOTSTRAP17_).*?;",
            source, re.MULTILINE))
        production = constants + "\n" + "\n".join(extract_function(source, signature) for signature in (
            "bool Calibration::generate_calibration_grid(",
            "int Calibration::get_direction(", "void Calibration::finishCalibrationMove(",
            "bool Calibration::move_with_slack(", "bool Calibration::moveCalibratedHorizontal(",
        ))
        self.compile_and_run(r"""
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
unsigned long clockMs = 100;
unsigned long millis() { return clockMs; }
void serviceCalibrationWatchdogs(bool) {}
std::string M = "Maslow";
std::string lastError;
#define log_info(message) do { std::ostringstream s; s << message; } while(false)
#define log_debug(message) log_info(message)
#define log_warn(message) log_info(message)
#define log_error(message) do { std::ostringstream s; s << message; lastError=s.str(); } while(false)
struct Geometry {
    float getTlX() { return 0; }
    float getTrX() { return 1000; }
    float getBlY() { return 0; }
    float getTlY() { return 1100; }
    double computeTL(double x,double y,int) { return 1000+x+y/2; }
    double computeTR(double x,double y,int) { return 1000-x+y/2; }
    double computeBL(double x,double y,int) { return 1000+x-y/2; }
    double computeBR(double x,double y,int) { return 1000-x-y/2; }
} geometry;
Geometry* getKinematics() { return &geometry; }
struct Axis {
    double position=1000, target=1000, drive=0, peak=0;
    unsigned tracks=0, releases=0;
    bool fresh=true;
    MaslowCalibrationHold::Controller controller;
    bool hasFreshEncoderFeedback(unsigned long) { return fresh; }
    double getPosition() { return position; }
    double getTarget() { return target; }
    void setTarget(double value) { target=value; }
    double getPositionError() { return position-target; }
    double current=0;  // per-axis ADC, default 0 keeps every other scenario unchanged
    double getMotorCurrent() { return current; }
    double getMotorPower() { return drive; }
    unsigned getEncoderReadFailures() { return 0; }
    uint32_t steps=0;
    uint32_t getEncoderLargeSteps() { return steps; }
    void stop() { drive=0; controller.reset(); }
    void reset() {}
    void resetPID() {}
    void recomputePID() { assert(false && "bootstrap used legacy position PID"); }
    void decompressBelt() { ++releases; }
    void comply() { assert(false && "bootstrap travel used passive payout"); }
    void driveOut(int pwm) { assert(pwm>=0 && pwm<=400); drive=pwm; if(pwm>0) ++releases; }
    bool recomputeCalibrationHold(const MaslowCalibrationHold::Profile& profile) {
        assert(profile.movingReference && profile.driveLimitPwm==700 && profile.assistLimitPwm==0);
        ++tracks;
        if (!controller.update(clockMs,position,target,profile)) return false;
        const double next=controller.output();
        assert(std::fabs(next-drive)<=10.0001 && std::fabs(next)<=700); // 4 ms ticks
        drive=next;
        peak=std::max(peak,std::fabs(drive));
        return true;
    }
};
struct Machine {
    Axis axis[4];
    float workAreaX=800,workAreaY=800;
    double x=0,y=0;
    bool stopped=false;
    void stopMotors() { for(auto& a:axis) a.stop(); }
    void eStop(const char*) { stopped=true; stopMotors(); }
    void serviceMotionDrive() {}
    double getTargetX() { return x; }
    double getTargetY() { return y; }
    void setTargets(double px,double py,int z) {
        x=px; y=py;
        axis[_TL].target=geometry.computeTL(x,y,z); axis[_TR].target=geometry.computeTR(x,y,z);
        axis[_BL].target=geometry.computeBL(x,y,z); axis[_BR].target=geometry.computeBR(x,y,z);
    }
} Maslow;
Calibration::Calibration() {}
void Calibration::diagnosticStage(const char*) {}
void Calibration::diagnosticMoveTracking(bool) {}
bool Calibration::prepareCalibrationMove() { return true; }
float grid[17][2] = {};
void Calibration::allocateCalibrationMemory() { calibrationGrid=grid; }
PRODUCTION
void setup(Calibration& c,int point) {
    c.orientation=HORIZONTAL; c.calibrationInProgress=true; c.calibrationBootstrap17=true;
    c.recomputePoints[0]=5; c.waypoint=point-1;
    Maslow=Machine{}; clockMs=100; lastError.clear();
}
int main() {
    Calibration early;
    setup(early,5);
    Maslow.axis[_TL].position+=210;
    Maslow.axis[_BL].position-=160;
    bool arrived=false;
    for(int i=0;i<4000 && !arrived;++i,clockMs+=4) {
        for(auto& a:Maslow.axis) a.position+=0.004*0.12*a.drive;
        arrived=early.move_with_slack(0,0,-60,0);
        assert(!Maslow.stopped);
        if(i==200) { // Encoder-confirmed payout must finish before XY advances.
            assert(early.measurementState.movePayoutPrimeComplete);
            assert(early.measurementState.movePayoutPrimed[_TR] &&
                   early.measurementState.movePayoutPrimed[_BR]);
        }
    }
    assert(arrived && std::fabs(Maslow.axis[_TL].position-1150)<=2);
    assert(std::fabs(Maslow.axis[_BL].position-780)<=2);
    assert(Maslow.axis[_TL].peak>0 && Maslow.axis[_TR].tracks==0 && Maslow.axis[_BR].releases>0);
    // The next segment runs with four controlled belts after the first fit.
    // Model the first fit rebasing provisional measured offsets into geometry;
    // production correctly rejects carrying the synthetic +210/-160 mm offsets
    // into a post-fit segment.
    Maslow.setTargets(-60,0,0);
    for(auto& a:Maslow.axis) a.position=a.target;
    early.waypoint=6;
    arrived=false;
    for(int i=0;i<3000 && !arrived;++i,clockMs+=4) {
        for(auto& a:Maslow.axis) a.position+=0.004*0.12*a.drive;
        arrived=early.move_with_slack(-60,0,-60,30);
    }
    assert(arrived && !Maslow.stopped);
    for(auto& a:Maslow.axis) assert(a.tracks && a.peak>0 && a.drive==0);
    // Drive the entire generated bootstrap grid with the same model. The first six
    // points are seeded relative to the first measurement, here centered at zero.
    Calibration full;
    setup(full,1);
    assert(full.generate_calibration_grid() && full.pointCount==16);
    int coarse[6][2]={{0,0},{1,0},{1,1},{0,1},{-1,1},{-1,0}};
    for(int i=0;i<6;++i) {
        grid[i][0]=coarse[i][0]*full.coarseStepX;
        grid[i][1]=coarse[i][1]*full.coarseStepY;
    }
    for(int i=1;i<=full.pointCount;++i) {
        full.waypoint=i;
        arrived=false;
        for(int tick=0;tick<20000 && !arrived;++tick,clockMs+=4) {
            for(auto& a:Maslow.axis) a.position+=0.004*0.12*a.drive;
            arrived=full.move_with_slack(grid[i-1][0],grid[i-1][1],grid[i][0],grid[i][1]);
            assert(!Maslow.stopped);
        }
        assert(arrived);
    }
    // Point 2 now begins encoder-confirmed payout immediately. Only the left
    // pair may receive outward drive and XY must remain at the start point.
    Calibration release;
    setup(release,2);
    const auto start=clockMs;
    for(unsigned elapsed : {0u,249u,250u,299u,300u}) {
        clockMs=start+elapsed;
        assert(!release.move_with_slack(0,0,60,0));
        if(elapsed>0) assert(Maslow.axis[_TL].releases>0 && Maslow.axis[_BL].releases>0);
        assert(Maslow.axis[_TR].releases==0 && Maslow.axis[_BR].releases==0);
        assert(release.measurementState.travelStarted);
        assert(release.measurementState.movePayoutPrimeComplete==(elapsed==300));
        assert(Maslow.x==0 && Maslow.y==0);
    }
    // Replay the steady 4 mm tracking lag from point 2 against the coarse gates.
    Calibration lagging;
    setup(lagging,2);
    arrived=false;
    for(int tick=0;tick<4000 && !arrived;++tick,clockMs+=4) {
        if(lagging.measurementState.travelStarted && !lagging.measurementState.movePayoutPrimeComplete) {
            for(auto& a:Maslow.axis) a.position+=0.004*0.12*a.drive;
        } else {
            for(auto& a:Maslow.axis) a.position=a.target;
            if(lagging.measurementState.travelStarted) Maslow.axis[_TR].position+=4.0;
        }
        arrived=lagging.move_with_slack(0,0,60,0);
        assert(!Maslow.stopped);
    }
    assert(arrived);
    // Point 5: a large 9.5 mm lag remains inside the wide
    // bootstrap window and must recover as the reference decelerates.
    Calibration point5;
    setup(point5,5);
    arrived=false;
    for (int tick=0;tick<5000 && !arrived;++tick,clockMs+=4) {
        if(point5.measurementState.travelStarted && !point5.measurementState.movePayoutPrimeComplete) {
            for(auto& a:Maslow.axis) a.position+=0.004*0.12*a.drive;
        } else {
            for(auto& a:Maslow.axis) a.position=a.target;
            const double travelled=-Maslow.x;
            // Build up lag as the reference accelerates; the belt catches up as it slows.
            Maslow.axis[_BL].position+=std::min({9.5, travelled*0.6, (60-travelled)*0.6});
        }
        arrived=point5.move_with_slack(0,0,-60,0);
        assert(!Maslow.stopped);
    }
    assert(arrived && std::fabs(Maslow.x+60)<1e-6);

    // Payout starts from rest and stops driving on surplus length (BR is given
    // +25 mm surplus, so it must never be driven).  TR stays stationary with a
    // growing deficit, which is the field point-5 drive-loss signature: the new
    // local guard must stop it within ~2 s instead of the absolute timeout.
    Calibration payout;
    setup(payout,5);
    const unsigned long payoutStart=clockMs;
    for(int i=0;i<3000 && !Maslow.stopped;++i,clockMs+=4) {
        for(int arm : {_TL,_BL,_BR}) Maslow.axis[arm].position=Maslow.axis[arm].target;
        if(payout.measurementState.travelStarted) Maslow.axis[_BR].position+=25;
        assert(!payout.move_with_slack(0,0,-60,0));
        assert(Maslow.axis[_BR].drive==0);
    }
    assert(Maslow.stopped && Maslow.axis[_TR].releases>0);
    assert(lastError.find("放带无进展")!=std::string::npos);
    // 2 s window plus the time for the mock reference to build 2 mm of demand
    // and slew the payout PWM to 300; still far below the 14 s absolute timeout.
    assert(clockMs-payoutStart<4000);
    // BL is the retracting belt on this -60 mm x move. Hold its encoder still
    // while the other three belts track, and drive it at the field point-2
    // signature (-700 PWM, 712 ADC). The local retract guard must stop it in
    // ~2 s with an attributable reason instead of the 14 s absolute timeout.
    Calibration frozen;
    setup(frozen,5);
    Maslow.axis[_BL].current=712.0;
    const unsigned long retractStart=clockMs;
    for(int tick=0;tick<3000 && !Maslow.stopped;++tick,clockMs+=4) {
        for(int arm : {_TL,_TR,_BR}) Maslow.axis[arm].position+=0.004*0.12*Maslow.axis[arm].drive;
        assert(!frozen.move_with_slack(0,0,-60,0));
    }
    assert(Maslow.stopped && Maslow.x>-60);
    assert(lastError.find("收带卡滞")!=std::string::npos);
    assert(lastError.find("左下(BL)")!=std::string::npos);
    assert(clockMs-retractStart>=2000 && clockMs-retractStart<4000);
    for(int point : {7,8}) {
        Calibration c;
        setup(c,point);
        assert(!c.move_with_slack(0,0,0,60));
        for(int i=0;i<1000 && !c.measurementState.movePayoutPrimeComplete;++i) {
            clockMs+=4;
            for(auto& axis:Maslow.axis) axis.position+=0.004*0.12*axis.drive;
            assert(!c.move_with_slack(0,0,0,60));
            assert(!Maslow.stopped);
        }
        assert(c.measurementState.movePayoutPrimeComplete);
        const auto guardStart=clockMs;
        for(int i=0;i<700 && !Maslow.stopped;++i) {
            clockMs+=4;
            if(point==8) {
                // BL is the retracting belt on this +60 mm y move. Hold it at a
                // constant +20 mm surplus with the field high-current signature
                // and keep the other belts at target so only BL is at fault. The
                // retract guard must name it within ~2 s, not the absolute timeout.
                Maslow.axis[_BL].position=Maslow.axis[_BL].target+20.094;
                Maslow.axis[_BL].current=712.0;
                for(int arm : {_TL,_TR,_BR}) Maslow.axis[arm].position=Maslow.axis[arm].target;
            } else {
                // Payout tracking receives 4 mm of bounded headroom.  Stay just
                // beyond the 16 mm no-progress gate after that allowance.
                Maslow.axis[_TL].position=Maslow.axis[_TL].target+(i%2 ? -21.0 : 21.0);
            }
            assert(!c.move_with_slack(0,0,0,60));
        }
        if(point==8) {
            assert(Maslow.stopped);
            assert(lastError.find("收带卡滞")!=std::string::npos);
            assert(lastError.find("左下(BL)")!=std::string::npos);
            assert(clockMs-guardStart>=2000 && clockMs-guardStart<4000);
        } else {
            // Oscillation criterion was removed in 200b5a7: alternating sides are
            // left to the absolute timeout, so this 2.8 s replay must not stop.
            assert(!Maslow.stopped && clockMs-guardStart>=2800);
        }
    }
    // Logged point 8: BR crosses each side of the paused target repeatedly even
    // while another belt is worse. With the oscillation criterion removed this
    // 1 s replay must stay below both the 2 s no-progress and absolute timeouts.
    Calibration oscillating;
    setup(oscillating,8);
    assert(!oscillating.move_with_slack(0,0,0,60));
    for(int i=0;i<1000 && !oscillating.measurementState.movePayoutPrimeComplete;++i) {
        clockMs+=4;
        for(auto& axis:Maslow.axis) axis.position+=0.004*0.12*axis.drive;
        assert(!oscillating.move_with_slack(0,0,0,60));
        assert(!Maslow.stopped);
    }
    assert(oscillating.measurementState.movePayoutPrimeComplete);
    const double brErrors[]={24.317,-16.178,27.560};
    for(int tick=0;tick<=250 && !Maslow.stopped;++tick) {
        clockMs+=4;
        int phase=tick/125;
        Maslow.axis[_BR].position=Maslow.axis[_BR].target+brErrors[phase];
        Maslow.axis[_TL].position=Maslow.axis[_TL].target+(phase==1 ? 17.714 : 0);
        assert(!oscillating.move_with_slack(0,0,0,60));
        assert(!Maslow.stopped);
    }
    assert(!Maslow.stopped);
    assert(lastError.find("带长反复越过目标")==std::string::npos);
    Calibration stale;
    setup(stale,5);
    Maslow.axis[_TR].fresh=false;
    assert(!stale.move_with_slack(0,0,-60,0) && Maslow.stopped);
    for(auto& a:Maslow.axis) assert(a.tracks==0 && a.releases==0);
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

    def test_production_fixed_reference_scope_holding_timeouts_and_feedback_faults(self):
        root=Path(__file__).resolve().parents[3]
        source=(root/"FluidNC/src/Maslow/Calibration.cpp").read_text(encoding="utf-8-sig")
        production="\n".join(extract_function(source,signature) for signature in (
            "void Calibration::resetHorizontalSampling(",
            "bool Calibration::failHorizontalSampling(",
            "bool Calibration::takeStableHorizontalMeasurement(",
            "bool Calibration::take_measurement(",
            "void Calibration::resetMeasurementState(",
        ))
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
#define log_debug(x) log_info(x)
void serviceCalibrationWatchdogs(bool=false){}
struct Axis {
    enum TightOutcome : unsigned char { TIGHT_PULLING, TIGHT_OK, TIGHT_STALLED, TIGHT_NO_DRIVE };
    double position=1000,target=1000,pwm=0;
    int pulls=0,pids=0,sets=0,stops=0,finishAfter=1;
    uint32_t failures=0,steps=0;
    bool holdHealthy=true;
    bool tightFault(){return false;}
    TightOutcome tightOutcome(){return TIGHT_PULLING;}
    double getPosition(){return position;}
    double getTarget(){return target;}
    double getMotorPower(){return pwm;}
    double getMotorCurrent(){return 0;}
    uint32_t getEncoderReadFailures(){return failures;}
    uint32_t getEncoderLargeSteps(){return steps;}
    uint32_t getDriveLossEvents(){return driveLossEvents;}
    uint32_t getCalibrationHoldStuckMs(){return 0;}
    uint32_t driveLossEvents=0;
    void setTarget(double p){target=p;++sets;}
    void stop(){pwm=0;++stops;}
    void reset(){}
    void resetPID(){}
    double recomputePID(){++pids;pwm=std::max(-1023.0,std::min(1023.0,(target-position)*300));return pwm;}
    bool recomputeCalibrationHold(const MaslowCalibrationHold::Profile& profile){
        if(!holdHealthy){pwm=0;return false;}
        recomputePID();pwm=std::clamp(pwm,-profile.driveLimitPwm,profile.driveLimitPwm);return true;
    }
    bool lastHoldAfterTight=true;
    uint16_t lastRampMs=0;
    bool pull_tight(int,bool holdAfterTight=true,uint16_t rampMs=0){lastRampMs=rampMs;lastHoldAfterTight=holdAfterTight;++pulls;pwm=-500;if(pulls>=finishAfter){stop();return true;}return false;}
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
void setup(Calibration& c) {
    clockMs=100;Maslow=Machine{};haveKinematics=true;
    c.calibrationInProgress=true;
    for(int i=0;i<4;i++){Maslow.axis[i].position=1000+10*i;Maslow.axis[i].target=-1;c.axis_homed[i]=true;}
}
bool step(Calibration& c,float out[4],int point=0,unsigned long ms=25) {
    clockMs+=ms;return c.take_measurement(out,UP,0,850,point);
}
void prime(Calibration& c,float out[4]) {
    assert(!step(c,out)); // Start preload at this point.
    for (const auto& axis : Maslow.axis) assert(axis.lastRampMs==(c.calibrationBootstrap17 ? 20000 : 0));
    assert(c.horizontalInitialTensionComplete);
    assert(!step(c,out)); // First bottom belt reaches tension.
    assert(!step(c,out)); // Second bottom belt reaches tension.
    assert(c.horizontalSampling.holdingSamples);
}
bool snapshot(Calibration& c,float out[4]) {
    for(int i=0;i<35;i++)if(step(c,out))return true;
    return false;
}
int main() {
    float out[4]={};
    Calibration c;setup(c);prime(c,out);
    // Bootstrap tensioning now holds the duty that judged the belt tight instead
    // of releasing it: a released belt restarted its 20 s ramp from PWM 1 and was
    // dragged backwards while the remaining belts finished (2026-11-20).
    for(auto& axis:Maslow.axis) assert(axis.lastHoldAfterTight && axis.lastRampMs==20000);
    int pulls[4],sets[4];double targets[4];
    for(int i=0;i<4;i++){pulls[i]=Maslow.axis[i].pulls;sets[i]=Maslow.axis[i].sets;targets[i]=Maslow.axis[i].target;}
    // Warm-ups and retained samples observe the same references and preload.
    for(int sample=0;sample<6;sample++){
        assert(snapshot(c,out));
        for(int i=0;i<4;i++){
            assert(out[i]==1000+10*i);
            assert(Maslow.axis[i].pulls==pulls[i]);
            assert(Maslow.axis[i].sets==sets[i] && Maslow.axis[i].target==targets[i]);
        }
    }
    assert(!step(c,out,1)); // New waypoint gets its own preload/reference.
    assert(c.horizontalSampling.point==1 && Maslow.axis[_TL].pulls==pulls[_TL]+1);
    c.resetMeasurementState();
    assert(c.horizontalSampling.point==-1 && !c.horizontalInitialTensionComplete);

    // The first completed bottom axis actively holds while the other is pending.
    Calibration staged;setup(staged);assert(!step(staged,out));
    Maslow.axis[_BL].finishAfter=4;assert(!step(staged,out));
    const int firstPulls=Maslow.axis[_BR].pulls;
    for(int i=0;i<3;i++)assert(!step(staged,out));
    assert(Maslow.axis[_BR].pids>=3 && Maslow.axis[_BR].pulls==firstPulls);

    // A discontinuity after reference capture stops before any further PID use.
    Calibration jump;setup(jump);prime(jump,out);
    const int pids=Maslow.axis[_TL].pids;++Maslow.axis[_TL].steps;
    assert(!step(jump,out));
    assert(jump.horizontalMeasurementFault && Maslow.stops==1);
    assert(jump.horizontalSamplingReferenceInvalid);
    for(int i=0;i<4;i++)assert(!jump.axis_homed[i]);
    assert(Maslow.axis[_TL].pids==pids && jump.horizontalSampling.point==-1);
    Calibration readFailure;setup(readFailure);prime(readFailure,out);++Maslow.axis[_TR].failures;
    assert(!step(readFailure,out) && readFailure.horizontalMeasurementFault);

    Calibration stale;setup(stale);prime(stale,out);Maslow.axis[_TL].holdHealthy=false;
    assert(!step(stale,out) && stale.horizontalMeasurementFault);
    for(int i=0;i<4;i++)assert(!stale.axis_homed[i]);

    // Invalid feedback never starts a pull. Settling cannot run indefinitely.
    Calibration invalid;setup(invalid);Maslow.axis[0].position=std::numeric_limits<double>::quiet_NaN();
    assert(!step(invalid,out) && invalid.horizontalMeasurementFault);
    for(auto& a:Maslow.axis)assert(a.pulls==0);
    // A steady offset observed on BL passes; the waypoint limit is inclusive on both sides.
    for (double offset : {1.095, 2.5, -2.5}) {
        Calibration stable;setup(stable);prime(stable,out);
        Maslow.axis[_BL].position += offset;
        assert(snapshot(stable,out));
    }
    for (double offset : {2.51, -2.51}) {
        Calibration outside;setup(outside);prime(outside,out);
        Maslow.axis[_BL].position += offset;
        assert(!snapshot(outside,out));
        logs.clear();
        assert(!step(outside,out,0,8000) && outside.horizontalMeasurementFault);
        assert(logs.front().find("偏差超2.5mm掩码=4 ")!=std::string::npos);
    }
    Calibration drifting;setup(drifting);prime(drifting,out);Maslow.axis[_BR].position+=11.7;
    logs.clear();
    assert(!step(drifting,out,0,8000) && drifting.horizontalMeasurementFault);
    // Since 2bfe325 the timeout emits a summary line plus one detail line per arm.
    bool sawDiagnostic=false,sawTimeout=false,sawArmDetail=false;
    for(const auto& line:logs){
        if(line.find("8 秒稳定窗口诊断")!=std::string::npos)sawDiagnostic=true;
        if(line.find("8 秒内未能稳定采样")!=std::string::npos)sawTimeout=true;
        if(line.find("右下(BR)")!=std::string::npos&&line.find("偏差 11.7 mm，PWM -600")!=std::string::npos
           &&line.find("电流 0 ADC，读取失败 0")!=std::string::npos)sawArmDetail=true;
    }
    assert(sawDiagnostic&&sawTimeout&&sawArmDetail);
    assert(logs[0].find("第 1 点")!=std::string::npos);
    Calibration preloadTimeout;setup(preloadTimeout);Maslow.axis[_BL].finishAfter=100000;
    assert(!step(preloadTimeout,out));
    assert(!step(preloadTimeout,out,0,30000) && preloadTimeout.horizontalMeasurementFault);
    Calibration bottomTimeout;setup(bottomTimeout);
    assert(!step(bottomTimeout,out));Maslow.axis[_BR].finishAfter=100000;
    assert(!step(bottomTimeout,out,0,30000) && bottomTimeout.horizontalMeasurementFault);
    // Two loose lower belts may take more than 30 s in total.
    Calibration loose;setup(loose);assert(!step(loose,out));
    Maslow.axis[_BR].finishAfter=Maslow.axis[_BL].finishAfter=3;
    assert(!step(loose,out,0,17000) && !loose.horizontalSampling.holdingSamples);
    assert(!step(loose,out,0,1000));
    assert(!step(loose,out,0,17000) && !loose.horizontalSampling.holdingSamples);
    assert(!step(loose,out,0,1000) && loose.horizontalSampling.holdingSamples);
    assert(!loose.horizontalMeasurementFault);
    Calibration conflict;setup(conflict);prime(conflict,out);Maslow.axis[_TL].position+=50;
    assert(!step(conflict,out));assert(!step(conflict,out,0,1500));
    assert(conflict.horizontalMeasurementFault);

    // The new policy is limited to active horizontal calibration's first six points.
    Calibration tension;setup(tension);tension.calibrationInProgress=false;
    assert(!step(tension,out));assert(tension.horizontalSampling.point==-1);
    Calibration precision;setup(precision);precision.calibrationBootstrap17=false;prime(precision,out);
    Maslow.axis[_TR].position+=3;assert(!step(precision,out));
    assert(Maslow.axis[_TR].pwm==-800 && Maslow.axis[_BR].lastHoldAfterTight);
    Calibration vertical;setup(vertical);vertical.orientation=VERTICAL;
    step(vertical,out);assert(vertical.horizontalSampling.point==-1);
    Calibration grid;setup(grid);assert(step(grid,out,6) && grid.horizontalSampling.point==-1);
    assert(Maslow.axis[_BL].lastRampMs==20000);
    assert(Maslow.axis[_BL].lastHoldAfterTight && Maslow.axis[_BR].lastHoldAfterTight);
    Maslow.axis[_TL].position+=5;
    assert(step(grid,out,6) && Maslow.axis[_TL].pwm==-600);
    Maslow.axis[_TR].holdHealthy=false;
    assert(!step(grid,out,6) && grid.horizontalMeasurementFault);
    Calibration latePrecision;setup(latePrecision);latePrecision.calibrationBootstrap17=false;
    assert(step(latePrecision,out,6));
    assert(Maslow.axis[_BL].lastHoldAfterTight && Maslow.axis[_BR].lastHoldAfterTight);
}
""".replace("PRODUCTION",production))

if __name__=="__main__":
    unittest.main()
