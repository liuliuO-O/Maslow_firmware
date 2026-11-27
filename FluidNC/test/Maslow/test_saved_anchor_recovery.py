"""Exercise the production saved-anchor restore and fit with simulated I/O."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from test_calibration_bootstrap import compiler_command, extract_function

ROOT = Path(__file__).resolve().parents[3]


class SavedAnchorRecoveryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        calibration = (ROOT / 'FluidNC/src/Maslow/Calibration.cpp').read_text(encoding='utf-8-sig')
        machine = (ROOT / 'FluidNC/src/Maslow/Maslow.cpp').read_text(encoding='utf-8-sig')
        production = '\n'.join(extract_function(calibration, signature) for signature in (
            'bool Calibration::beginApplyTension(',
            'bool Calibration::failApplyTension(',
            'bool Calibration::applyTensionFeedbackHealthy(',
            'bool Calibration::updateApplyTensionHold(',
            'bool Calibration::updateReadyTensionHold(',
            'void Calibration::beginReadyTensionHold(',
            'bool Calibration::savedAnchorHoldSettled(',
            'bool Calibration::keepSettledSavedAnchorHold(',
            'void Calibration::logSavedAnchorSettling(',
            'void Calibration::logSavedAnchorSampling(',
            'unsigned Calibration::detectMotionStall(',
            'void Calibration::logStalledAxes(',
            'void Calibration::logUnsettledAxes(',
            'void Calibration::resetMotionStallTracking(',
            'bool Calibration::beginSavedAnchorMotionSettling(',
            'bool Calibration::maintainSavedAnchorHold(',
            'bool Calibration::updateApplyTensionRelease(',
            'bool Calibration::takeSlackFunc(',
            'bool Calibration::all_axis_homed(',
            'bool Calibration::allAxisExtended(',
        )) + '\n' + extract_function(machine, 'void Maslow_::stopMotors(')
        geometry = (ROOT / 'FluidNC/src/Kinematics/MaslowKinematics.cpp').read_text(encoding='utf-8-sig')
        production += '\n' + extract_function(geometry, 'double MaslowKinematics::compute(').replace('MaslowKinematics::', 'FieldGeometry::')
        cls.temp = tempfile.TemporaryDirectory(prefix='maslow-saved-anchor-')
        cls.addClassCleanup(cls.temp.cleanup)
        folder = Path(cls.temp.name)
        (folder / 'Arduino.h').write_text('#pragma once\n#include <cstdint>\nunsigned long millis();\n', encoding='utf-8')
        cpp = folder / 'recovery.cpp'
        cls.binary = folder / ('recovery.exe' if os.name == 'nt' else 'recovery')
        cpp.write_text(HARNESS.replace('PRODUCTION_CODE', production), encoding='utf-8')
        subprocess.run(compiler_command(ROOT) + ['-std=c++17', '-O0',
            '-I', str(folder), '-I', str(ROOT / 'FluidNC/src/Maslow'),
            str(cpp), '-o', str(cls.binary)], check=True)

    def check(self, scenario):
        subprocess.run([str(self.binary), scenario], check=True)

    def test_coordinated_preload_then_off_center_ready_hold(self):
        self.check('success')

    def test_preload_stops_when_a_belt_has_no_current_or_inward_progress(self):
        self.check('no_response')

    def test_drift_feedback_time_and_retraction_fail_safely(self):
        self.check('faults')

    def test_geometry_gates_all_four_belts_without_refitting_anchors(self):
        self.check('geometry')

    def test_failed_restore_can_restart_without_repeating_anchor_calibration(self):
        self.check('retry')

    def test_motion_settles_before_ready_hold_and_save(self):
        self.check('settle')

    def test_jammed_axis_is_named_and_stops_driving_instead_of_timing_out(self):
        self.check('settle_stall')

    def test_geometry_retry_can_recover_and_bounds_release_failures(self):
        self.check('release_retry')

    def test_long_preload_continues_while_retracting_then_samples(self):
        self.check('long_preload')

    def test_preload_progress_is_directional_bounded_and_wrap_safe(self):
        self.check('preload_progress')

    def test_accepted_endpoint_yields_to_inward_tension_wait(self):
        self.check('accepted_wait')

    def test_wait_still_stops_on_drift_feedback_loss_and_missing_load(self):
        self.check('wait_faults')

    def test_partial_output_without_progress_also_yields(self):
        self.check('partial_wait')

    def test_repeated_settle_misses_void_the_reference_after_three(self):
        self.check('settle_streak')


HARNESS = r'''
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
#include "CalibrationSampleWindow.h"
#include "SavedAnchorRecovery.h"

constexpr int Z_AXIS = 2;
uint32_t clockMs = 0;
unsigned long millis() { return clockMs; }
std::vector<std::string> logs;
#define log_info(x) do {std::ostringstream s;s << x;logs.push_back(s.str());} while(false)
#define log_warn(x) log_info(x)
#define log_error(x) log_info(x)
#define log_debug(x) log_info(x)
void serviceCalibrationWatchdogs(bool=false) {}
enum class State { Idle, Homing, Alarm };
struct { State value=State::Idle; void set_state(State s){value=s;} State state() const {return value;} } sys;
struct Axis {
    double position=0, target=0, settledLength=0, pwm=0, velocity=0, assist=0;
    double holdOverride=std::numeric_limits<double>::quiet_NaN(), currentOverride=-1;
    bool fresh=true, holdHealthy=true, noCurrent=false;
    int pulls=0, holds=0, finishAfter=1, targets=0;
    uint32_t failures=0, steps=0;
    double getPosition() const { return position; }
    double getTarget() const { return target; }
    double getPositionError() const { return position-target; }
    double getMotorPower() const { return pwm; }
    bool hasFreshEncoderFeedback(uint32_t) const { return fresh; }
    uint32_t getEncoderReadFailures() const { return failures; }
    uint32_t getEncoderLargeSteps() const { return steps; }
    void stop() { pwm=0; }
    void reset() { pulls=0; }
    void resetPID() {}
    void resetSettleHold() {}
    void setTarget(double p) { target=p; ++targets; }
    double getMotorCurrent() const { return currentOverride >= 0 ? currentOverride : noCurrent ? 0 : pulls>=finishAfter && pwm<0 ? 765 : 250; }
    double getBeltSpeed() const { return 0; }
    double getCalibrationHoldVelocity() const { return velocity; }
    double getCalibrationHoldAssist() const { return assist; }
    void driveIn(int duty) {
        ++pulls;
        pwm=-duty;
        if (pulls>=finishAfter) position=settledLength;
    }
    bool recomputeCalibrationHold() {
        ++holds;
        pwm=std::clamp(300*(target-position),-MaslowCalibrationHold::maxDrivePWM,MaslowCalibrationHold::maxDrivePWM);
        if (std::isfinite(holdOverride)) pwm=holdOverride;
        return holdHealthy;
    }
};
struct Maslow_ {
    Calibration calibration;
    Axis axis[4];
    float scaleX=1, scaleY=1;
    float workAreaX=500, workAreaY=300, workAreaCenterOffsetX=0, workAreaCenterOffsetY=0;
    int motionUpdates=0, positionSaves=0, staleMarks=0;
    void stopMotors();
    void recomputePID() { ++motionUpdates; }
    // Mirrors the settle profile: proportional term plus the breakaway assist,
    // clamped to the full 1023 bridge range (see CalibrationHoldController.h).
    bool recomputeSavedAnchorSettle() {
        ++motionUpdates;
        for (auto& a : axis) {
            const double error = a.target - a.position;  // same sign convention as Controller::update
            const double assist = std::fabs(error) > 0.25 ? (error < 0 ? -800.0 : 800.0) : 0.0;
            a.pwm = std::clamp(300.0 * error + assist, -1023.0, 1023.0);
        }
        return true;
    }
    void saveZPos() {}
    void saveBeltPositions() { ++positionSaves; }
    void markBeltPositionsStale() { ++staleMarks; }
} Maslow;
struct Kinematics {
    float getCenterX() const { return 493; }
    float getCenterY() const { return 536; }
    double compute(int arm,double x,double y,double z) const {
        static constexpr double ax[4]={-490,499,-489,489};
        static constexpr double ay[4]={540,535,-540,-540};
        static constexpr double az[4]={-40,20,-20,-10};
        return std::hypot(std::hypot(ax[arm]-x,ay[arm]-y)-153.4,z+az[arm]);
    }
} kin;
Kinematics* getKinematics() {return &kin;}

struct FieldGeometry {
    double compute(int arm, double x, double y, double z) const;
    const float anchor_location[ARM_COUNT][3] = {
        {-1.432132f,1080.465942f,-40}, {989.286133f,1074.734497f,20}, {0,0,-20}, {979.778625f,0,-10}
    };
    float _centerX=493.1997024f, _centerY=535.7992156f;
    float _beltEndExtension=30, _armLength=123.400002f, _spoilboardThickness=0, _workThickness=0;
    bool _fixedZ=false;
};
float mpos[5]={0,0,3,0,0};
float* get_mpos() {return mpos;}
int readyTransitions=0;
bool releaseStuck=false;
Calibration::Calibration() {}
void Calibration::printCurrentState() {}
bool Calibration::requestStateChange(int state) {
    assert(state==READY_TO_CUT && currentState==TAKING_SLACK);
    ++readyTransitions; currentState=state; sys.set_state(State::Idle);
    return true;
}
PRODUCTION_CODE

void prepare(double x=12, double y=-8, double bias=0) {
    clockMs=10;
    Maslow=Maslow_{};
    auto& c=Maslow.calibration;
    c.currentState=EXTENDEDOUT;
    c.retractCurrentThreshold=850;
    sys.set_state(State::Idle);
    readyTransitions=0;
    releaseStuck=false;
    logs.clear();
    for (int a=0;a<4;++a) {
        auto& axis=Maslow.axis[a];
        c.axis_homed[a]=c.extended[a]=true;
        axis.finishAfter=a+1;
        axis.settledLength=kin.compute(a,x,y,mpos[2])+(a==0?bias:0);
        axis.position=axis.settledLength+20;
    }
}
void begin() {
    auto& c=Maslow.calibration;
    assert(c.beginApplyTension());
    c.currentState=TAKING_SLACK;
    sys.set_state(State::Homing);
}
bool tick(uint32_t elapsed=25) {
    clockMs+=elapsed;
    if(Maslow.calibration.applyTensionRecovery.retryReleasing && !releaseStuck) {
        for(auto& a:Maslow.axis) if(a.pwm>0) a.position+=std::min(.1,std::max(0.,a.target-a.position));
    }
    return Maslow.calibration.takeSlackFunc();
}
void prime() {
    for (int i=0;i<100 && !Maslow.calibration.applyTensionRecovery.sampling;++i) assert(!tick());
    assert(Maslow.calibration.applyTensionRecovery.sampling);
}
void finish() {
    bool done=false;
    for (int i=0;i<1600 && !done;++i) done=tick();
    assert(done);
}
// Quality failures hand control back as Idle/EXTENDEDOUT and keep the reference;
// only a lost reference alarms.  See failApplyTension.
void stopped(int expectedState, bool homed, State expectedSys=State::Alarm) {
    auto& c=Maslow.calibration;
    assert(c.currentState==expectedState && c.all_axis_homed()==homed);
    assert(sys.value==expectedSys && readyTransitions==0);
    assert(!c.applyTensionRecovery.active && !c.savedAnchorHoldActive);
    for (const auto& a:Maslow.axis) assert(a.pwm==0);
}
void acceptedEndpoint(bool saturated=true) {
    prepare(); begin(); finish();
    auto& c=Maslow.calibration;
    assert(c.beginSavedAnchorMotionSettling());
    Maslow.axis[_TR].position=Maslow.axis[_TR].target+2.188;
    Maslow.axis[_BR].position=Maslow.axis[_BR].target-.596;
    assert(c.maintainSavedAnchorHold());
    clockMs+=100;
    assert(c.maintainSavedAnchorHold());
    assert(c.applyTensionRecovery.endpointAccepted);
    if(saturated) Maslow.axis[_TR].holdOverride=-800;
    for(auto& a:Maslow.axis) { a.finishAfter=100000; a.currentOverride=765; }
    for(int i=0;i<140 && !c.applyTensionRecovery.readyTensionHold;++i) {
        clockMs+=25;
        assert(c.maintainSavedAnchorHold());
    }
    assert(c.applyTensionRecovery.readyTensionHold);
}
int main(int argc,char**argv) {
    assert(argc==2);
    const std::string scenario=argv[1];
    auto& c=Maslow.calibration;
    if (scenario=="success") {
        prepare(173,-107); begin();
        // All outputs start together, and an early-loaded belt keeps applying
        // load while the last belt is still taking up slack.
        assert(!tick());
        for (const auto& axis : Maslow.axis) assert(axis.pulls==1 && axis.pwm<0);
        assert(!tick());
        assert(Maslow.axis[0].pulls==2 && Maslow.axis[0].pwm<0);
        assert(Maslow.axis[0].holds==0 && Maslow.axis[0].targets==0);
        prime();
        for (const auto& axis : Maslow.axis) {
            assert(axis.targets==1 && std::fabs(axis.target-axis.position)<.001);
        }
        finish();
        assert(readyTransitions==1 && c.currentState==READY_TO_CUT && sys.value==State::Idle);
        assert(c.applyTensionRecovery.snapshots==6 && c.savedAnchorHoldActive);
        // Recent travel adds at most one progress window before stable capture.
        assert(clockMs<6000+MaslowSavedAnchorRecovery::preloadProgressWindowMs);
        bool recoveredOffCenter=false;
        for (const auto& message : logs) {
            if (message.find("RESTORE fit converged=1 x=173 y=-107")!=std::string::npos) recoveredOffCenter=true;
        }
        assert(recoveredOffCenter);
        for (const auto& axis : Maslow.axis) assert(std::fabs(axis.getTarget()-axis.getPosition())<.001);
        assert(c.maintainSavedAnchorHold());
        assert(c.keepSettledSavedAnchorHold());
        Maslow.stopMotors(); // Production stop must disarm the Idle hold.
        assert(!c.savedAnchorHoldActive && !c.maintainSavedAnchorHold());
        for (const auto& a:Maslow.axis) assert(a.pwm==0);
    } else if (scenario=="settle") {
        prepare(); begin(); finish();
        assert(c.beginSavedAnchorMotionSettling());
        Maslow.axis[0].position += 8;
        const double target=Maslow.axis[0].getTarget();
        assert(c.maintainSavedAnchorHold());
        assert(Maslow.motionUpdates==1 && Maslow.positionSaves==0);
        Maslow.axis[0].position=target;
        assert(c.maintainSavedAnchorHold());
        assert(!c.keepSettledSavedAnchorHold());
        clockMs+=100;
        assert(c.maintainSavedAnchorHold());
        assert(Maslow.positionSaves==1 && !c.applyTensionRecovery.motionSettling);
        assert(Maslow.axis[0].getTarget()==target);
        assert(c.beginSavedAnchorMotionSettling());
        Maslow.axis[0].position+=8;
        clockMs=c.applyTensionRecovery.motionSettlingStarted+3950;
        assert(c.maintainSavedAnchorHold());
        Maslow.axis[0].position=target+.25;
        assert(c.maintainSavedAnchorHold());
        clockMs+=50;
        assert(c.maintainSavedAnchorHold());
        assert(std::any_of(logs.begin(), logs.end(), [](const auto& line) {
            return line.find("MOTION_SETTLE result=stopped elapsed_ms=4000 longest_in_tolerance_ms=50")!=std::string::npos
                && line.find("outside_mask=1 peak_error_mm TL=8")!=std::string::npos;
        }));
        // Duty, current and net travel belong on the same line: without them a
        // 3.4 mm miss cannot be told apart from a belt that was never driven.
        assert(std::any_of(logs.begin(), logs.end(), [](const auto& line) {
            return line.find("MOTION_SETTLE result=stopped")!=std::string::npos
                && line.find(" pwm=")!=std::string::npos && line.find(" adc=")!=std::string::npos
                && line.find(" travel_mm=")!=std::string::npos;
        }));
        // One missed settle is a precision failure, not a lost reference, and it
        // must leave the machine able to jog: Jog only drives the belts while
        // currentState == READY_TO_CUT, so handing back EXTENDEDOUT left the
        // planner free to accept a move that no axis was ever driven for.
        assert(sys.value==State::Idle && c.currentState==READY_TO_CUT && c.all_axis_homed());
        assert(c.savedAnchorHoldActive && !c.applyTensionRecovery.motionSettling);
        assert(Maslow.staleMarks==0 && c.settleFailureStreak==1);
        assert(Maslow.positionSaves==1);
    } else if (scenario=="settle_stall") {
        prepare(); begin(); finish();
        assert(c.beginSavedAnchorMotionSettling());
        const uint32_t settleStart=c.applyTensionRecovery.motionSettlingStarted;
        // BL is mechanically jammed: full duty commanded, no travel at all.
        Maslow.axis[_BL].position=Maslow.axis[_BL].getTarget()+3.4;
        bool alive=true;
        for (int i=0;i<400 && alive;++i) { alive=c.maintainSavedAnchorHold(); clockMs+=25; }
        assert(!alive);
        // A jam must be named in about the stall window, not after 4 s of current.
        assert(clockMs-settleStart<2000);
        assert(std::any_of(logs.begin(), logs.end(), [](const auto& line) {
            return line.find("MOTION_STALL axis=BL pwm=-1023 adc=")!=std::string::npos
                && line.find("moved_mm=0")!=std::string::npos;
        }));
        assert(std::any_of(logs.begin(), logs.end(), [](const auto& line) {
            return line.find("motion stalled at full output")!=std::string::npos;
        }));
        // Distinct conclusion from a settle timeout: the reference is fine, the
        // mechanics are not, so the machine stops driving instead of keeping
        // Ready, and the miss does not count towards voiding the reference.
        assert(sys.value==State::Idle && c.currentState==EXTENDEDOUT && c.all_axis_homed());
        assert(!c.savedAnchorHoldActive && c.settleFailureStreak==0 && Maslow.staleMarks==0);
        for (const auto& a : Maslow.axis) assert(a.pwm==0);
    } else if (scenario=="preload_progress") {
        MaslowSavedAnchorRecovery::PreloadProgress p;
        p.reset(10,100);
        assert(!p.update(510,98)); // Strictly more than 2 mm.
        assert(p.update(1010,97.9) && p.recent(1010));
        assert(!p.recent(2011));
        assert(!p.update(2011,97.8)); // Old observations do not renew a timeout.
        assert(!p.update(2030,100)); // Outward travel is not progress.
        assert(!p.update(2050,98)); // Nor returning to a previous length.
        assert(p.update(2090,95.7));
        p.reset(100,100);
        for(int i=1;i<=20;++i) assert(!p.update(100+i*100,100-i*.1)); // Slow drift <2 mm/s.
        assert(!p.recent(2100));
        p.reset(UINT32_MAX-500,100);
        assert(p.update(499,97.9) && p.recent(500));
        assert(!p.recent(1500));
    } else if (scenario=="long_preload") {
        prepare();
        auto& longBelt=Maslow.axis[_BR];
        longBelt.position=longBelt.settledLength+720;
        longBelt.finishAfter=100000;
        longBelt.currentOverride=250;
        begin();
        const double start=longBelt.position;
        // 8 mm/s for 80 s: exceeds both former time limits and 300 mm.
        for(int i=0;i<3200;++i) {
            longBelt.position-=.2;
            assert(!tick());
            assert(c.currentState==TAKING_SLACK && !c.applyTensionRecovery.sampling);
            assert(longBelt.pwm<=0);
        }
        assert(start-longBelt.position>639);
        assert(std::fabs(c.applyTensionRecovery.startLength[_BR]-start)<.001);
        assert(c.applyTensionRecovery.retractionCheckpoint[_BR]<start-600);
        assert(std::any_of(logs.begin(),logs.end(),[](const auto& s) {
            return s.find("RESTORE_PRELOAD_CONTINUE belt=3")!=std::string::npos;
        }));
        // A long run that stops making progress is still bounded.
        longBelt.currentOverride=765;
        longBelt.position=longBelt.settledLength;
        // This final observation exceeds the last distance segment but has
        // recent measured inward progress, so it renews just like normal travel.
        longBelt.finishAfter=1;
        prime(); finish();
        assert(c.currentState==READY_TO_CUT && c.savedAnchorHoldActive && clockMs>80000);
        prepare();
        for(auto& a:Maslow.axis) {a.finishAfter=100000; a.currentOverride=250;}
        begin();
        for(int i=0;i<1400;++i) {Maslow.axis[_BR].position-=.2; assert(!tick());}
        const auto last=c.applyTensionRecovery.lastPreloadProgress;
        bool done=false;
        for(int i=0;i<1600 && !done;++i) done=tick();
        assert(done && clockMs-last>=30000 && c.currentState==EXTENDEDOUT);
    } else if (scenario=="accepted_wait" || scenario=="partial_wait") {
        acceptedEndpoint(scenario=="accepted_wait");
        double targets[4];
        for(int i=0;i<4;++i) targets[i]=Maslow.axis[i].target;
        for(int i=0;i<120;++i) { clockMs+=25; assert(c.maintainSavedAnchorHold()); }
        assert(c.currentState==READY_TO_CUT && c.savedAnchorHoldActive && sys.value==State::Idle);
        assert(c.settleFailureStreak==0 && Maslow.staleMarks==0);
        for(int i=0;i<4;++i) {
            assert(Maslow.axis[i].target==targets[i]);
            assert(Maslow.axis[i].pwm<=0 && Maslow.axis[i].pwm>=-800);
        }
        assert(c.beginSavedAnchorMotionSettling());
        assert(!c.applyTensionRecovery.readyTensionHold && !c.applyTensionRecovery.endpointAccepted);
        // The next move's out-of-band jam is still fatal.
        Maslow.axis[_TR].position=Maslow.axis[_TR].target+3.4;
        bool alive=true;
        for(int i=0;i<80 && alive;++i) {clockMs+=25; alive=c.maintainSavedAnchorHold();}
        assert(!alive && c.currentState==EXTENDEDOUT && !c.savedAnchorHoldActive);
    } else if (scenario=="wait_faults") {
        acceptedEndpoint();
        Maslow.axis[_BR].position=Maslow.axis[_BR].target-2.6;
        clockMs+=25; assert(!c.maintainSavedAnchorHold());
        assert(c.currentState==EXTENDEDOUT && !c.savedAnchorHoldActive);
        for(const auto& a:Maslow.axis) assert(a.pwm==0);
        acceptedEndpoint();
        Maslow.axis[_TR].fresh=false;
        clockMs+=25; c.maintainSavedAnchorHold();
        assert(c.currentState==UNKNOWN && sys.value==State::Alarm);
        acceptedEndpoint();
        Maslow.axis[_BR].currentOverride=0;
        bool alive=true;
        for(int i=0;i<400 && alive;++i) {clockMs+=25; alive=c.maintainSavedAnchorHold();}
        assert(!alive && c.currentState==EXTENDEDOUT && !c.savedAnchorHoldActive);
        for(const auto& a:Maslow.axis) assert(a.pwm==0);
    } else if (scenario=="settle_streak") {
        prepare(); begin(); finish();
        // The first two misses keep the reference so Apply Tension can be retried
        // without a retract/extend cycle.
        assert(c.failApplyTension("motion endpoint did not settle", false));
        assert(Maslow.staleMarks==0 && c.settleFailureStreak==1 && sys.value==State::Idle && c.all_axis_homed());
        c.currentState=READY_TO_CUT;
        assert(c.failApplyTension("motion endpoint did not settle", false));
        assert(Maslow.staleMarks==0 && c.settleFailureStreak==2);
        c.currentState=READY_TO_CUT;
        // The third consecutive miss falls back to the strict rule.
        assert(c.failApplyTension("motion endpoint did not settle", false));
        assert(Maslow.staleMarks==1 && c.settleFailureStreak==0 && sys.value==State::Idle);
        assert(std::any_of(logs.begin(), logs.end(), [](const auto& line) {
            return line.find("reference kept, miss 2/3")!=std::string::npos;
        }));
        assert(std::any_of(logs.begin(), logs.end(), [](const auto& line) {
            return line.find("belt reference voided")!=std::string::npos;
        }));
        // A lost reference still alarms and clears the homed flags immediately.
        prepare(); begin(); finish();
        assert(c.failApplyTension("encoder feedback lost while holding Ready position", true));
        assert(Maslow.staleMarks==1 && sys.value==State::Alarm && !c.all_axis_homed() && c.currentState==UNKNOWN);
    } else if (scenario=="no_response") {
        prepare();
        auto& br = Maslow.axis[_BR];
        br.finishAfter=10000;
        br.noCurrent=true;
        begin();
        finish();
        stopped(EXTENDEDOUT,true,State::Idle);
        assert(clockMs>=5700 && clockMs<6500);
        assert(std::any_of(logs.begin(),logs.end(),[](const auto& line) {
            return line.find("RESTORE_NO_RESPONSE belt=BR")!=std::string::npos;
        }));

        MaslowSavedAnchorRecovery::PreloadDrive monitor;
        assert(!monitor.unresponsive(0,899,0,716.536));
        assert(!monitor.unresponsive(10,1023,0,716.536));
        assert(!monitor.unresponsive(510,1023,0,715.936)); // A freely retracting belt can read zero ADC.
        assert(!monitor.unresponsive(1010,1023,0,715.336));
        assert(!monitor.unresponsive(1250,1023,15,715.336)); // Measured current resets the window.
        assert(!monitor.unresponsive(1260,1023,0,715.336));
        assert(!monitor.unresponsive(2009,1023,0,715.336));
        assert(monitor.unresponsive(2010,1023,0,715.336));
    } else if (scenario=="faults") {
        prepare();c.axis_homed[0]=false;assert(!c.beginApplyTension());
        for (const auto& a:Maslow.axis) assert(a.pulls==0);

        prepare();begin();++Maslow.axis[1].steps;assert(tick());stopped(UNKNOWN,false);
        for (const auto& a:Maslow.axis) assert(a.pulls==0);
        prepare();begin();prime();++Maslow.axis[2].failures;
        assert(!tick());  // One isolated I2C miss must not void the reference.
        Maslow.axis[2].failures += MaslowCalibrationStability::maxTransientEncoderReadFailures;
        assert(tick());stopped(UNKNOWN,false);
        prepare();begin();prime();Maslow.axis[3].fresh=false;assert(tick());stopped(UNKNOWN,false);
        prepare();begin();Maslow.axis[0].position-=301;assert(tick(1001));stopped(EXTENDEDOUT,true,State::Idle);
        prepare();begin();assert(tick(30000));stopped(EXTENDEDOUT,true,State::Idle);
        prepare();begin();assert(tick(60000));stopped(EXTENDEDOUT,true,State::Idle);

        prepare();begin();prime();
        int preloadUpdates=Maslow.axis[0].pulls;
        bool done=false;
        for (int i=0;i<500 && !done;++i) {
            // Position remains inside the 1 mm target gate, but keeps oscillating.
            Maslow.axis[0].position=Maslow.axis[0].target+(i%2?0.75:-0.75);
            done=tick();
        }
        assert(done);stopped(EXTENDEDOUT,true,State::Idle);
        assert(std::any_of(logs.begin(), logs.end(), [](const auto& line) {
            return line.find("RESTORE_SAMPLE result=stopped snapshots=0 position_error_mask=0 pwm_limit_mask=0 span_reset_mask=1")!=std::string::npos;
        }));
        for (const auto& axis:Maslow.axis) assert(axis.pulls==preloadUpdates);

        prepare();begin();prime();Maslow.axis[0].position+=8;
        assert(!tick());assert(tick(1500));stopped(EXTENDEDOUT,true,State::Idle);
    } else if (scenario=="release_retry") {
        prepare(12,-8,6); begin();
        while(!c.applyTensionRecovery.retryReleasing) assert(!tick());
        assert(c.applyTensionRecovery.geometryRetries==1 && readyTransitions==0);
        for(int arm=0;arm<4;++arm) assert(std::fabs(Maslow.axis[arm].target-c.applyTensionRecovery.releaseLength[arm]-2)<.001);
        // A friction-related length error clears on the next tensioning pass.
        Maslow.axis[0].settledLength-=6;
        finish();
        assert(c.currentState==READY_TO_CUT && readyTransitions==1);
        assert(c.applyTensionRecovery.geometryRetries==1);
        assert(std::any_of(logs.begin(),logs.end(),[](const auto& s){return s.find("RESTORE_BELT belt=BL")!=std::string::npos;}));
        prepare(12,-8,6); begin();
        while(!c.applyTensionRecovery.retryReleasing) assert(!tick());
        releaseStuck=true; finish();
        stopped(EXTENDEDOUT,true,State::Idle);
        assert(std::any_of(logs.begin(),logs.end(),[](const auto& s){return s.find("cannot release all belts")!=std::string::npos;}));
        prepare(12,-8,6); begin();
        while(!c.applyTensionRecovery.retryReleasing) assert(!tick());
        Maslow.axis[_BR].fresh=false;
        assert(tick()); stopped(UNKNOWN,false);
        prepare(12,-8,6); begin(); finish();
        stopped(EXTENDEDOUT,true,State::Idle);
        unsigned releases=0;
        for(const auto& s:logs) if(s.find("RESTORE_RETRY phase=release")!=std::string::npos) ++releases;
        assert(releases==2);
    } else if (scenario=="geometry") {
        // Four lengths within the failed log's printed rounding, including the low-residual case.
        const FieldGeometry field;
        const double fieldLengths[ARM_COUNT]={583.50935,593.03165,559.93335,570.77565};
        const auto fieldFit=MaslowSavedAnchorRecovery::fitPosition(fieldLengths,
            [&field](int arm,double x,double y){return field.compute(arm,x,y,0);}, [](){});
        assert(fieldFit.acceptable(2.5) && fieldFit.maxResidual<0.85);
        assert(std::hypot(fieldFit.x+10.916,fieldFit.y+9.559)<.02);

        MaslowSavedAnchorRecovery::PreloadDrive preload;
        for (int i=0;i<100;++i) preload.update(.01,250,0,850,8);
        const double duty=preload.duty;
        preload.update(.01,250,-15,850,8);
        assert(preload.duty<duty);
        preload.update(.01,1000,0,850,8);
        assert(preload.duty<duty);
        assert(!MaslowSavedAnchorRecovery::PreloadDrive::loaded(765,-8,850));
        assert(MaslowSavedAnchorRecovery::PreloadDrive::loaded(765,0,850));
        const auto predict=[](int arm,double x,double y){return kin.compute(arm,x,y,mpos[2]);};
        double lengths[4];
        for (int arm=0;arm<4;++arm) lengths[arm]=predict(arm,46,-31);
        auto fit=MaslowSavedAnchorRecovery::fitPosition(lengths,predict,[](){});
        assert(fit.acceptable(2.5) && std::hypot(fit.x-46,fit.y+31)<.01);
        lengths[0]+=6;
        fit=MaslowSavedAnchorRecovery::fitPosition(lengths,predict,[](){});
        assert(fit.converged && !fit.acceptable(2.5) && fit.acceptable(5));
        lengths[0]=std::numeric_limits<double>::quiet_NaN();
        assert(!MaslowSavedAnchorRecovery::fitPosition(lengths,predict,[](){}).converged);
        for (double& length:lengths) length=500;
        assert(!MaslowSavedAnchorRecovery::fitPosition(lengths,[](int,double,double){return 500.;},[](){}).converged);

        prepare(12,-8,6);begin();finish();stopped(EXTENDEDOUT,true,State::Idle);
        prepare(12,-8,6);c.applyTensionMaxResidualMm=5;begin();finish();assert(readyTransitions==1);
        prepare(300,0);begin();finish();stopped(EXTENDEDOUT,true,State::Idle);
    } else if (scenario=="retry") {
        prepare();begin();prime();assert(tick(12000));stopped(EXTENDEDOUT,true,State::Idle);
        // Acknowledging a quality failure needs no new home or anchor fit.
        sys.set_state(State::Idle);begin();finish();
        assert(readyTransitions==1 && c.all_axis_homed());
        ++Maslow.axis[0].failures;
        assert(c.maintainSavedAnchorHold());  // Transient I2C miss stays healthy.
        assert(c.currentState==READY_TO_CUT && c.all_axis_homed());
        Maslow.axis[0].failures += MaslowCalibrationStability::maxTransientEncoderReadFailures;
        assert(c.maintainSavedAnchorHold());
        assert(c.currentState==UNKNOWN && sys.value==State::Alarm && !c.all_axis_homed());
    } else assert(false);
}
'''

if __name__ == '__main__':
    unittest.main()
