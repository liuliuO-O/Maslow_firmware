"""Exercise bootstrap travel pacing, endpoint tolerance, stalls and timeouts."""
import os
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

from test_calibration_bootstrap import compiler_command, extract_function

ROOT = Path(__file__).resolve().parents[3]
CPP = ROOT / "FluidNC/src/Maslow/Calibration.cpp"
HDR = ROOT / "FluidNC/src/Maslow/Calibration.h"

FUNC_SIG = "bool Calibration::moveCalibratedHorizontal("


def extract_measurement_state(header):
    """摘出 MeasurementState 定义（含 reversalLogMs 字段）及其 measurementState 实例。"""
    start = header.index("struct MeasurementState {")
    end = header.index("} measurementState;", start) + len("} measurementState;")
    return header[start:end]


HARNESS = r'''
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using std::max;
using std::min;

constexpr int ARM_COUNT = 4;
enum { _TL = 0, _TR = 1, _BL = 2, _BR = 3 };
enum { UP = 0, DOWN = 1, LEFT = 2, RIGHT = 3 };

unsigned long testClock = 100;
unsigned long millis() { return testClock; }

std::vector<std::string> logs;
std::vector<std::string> estops;
int finishCalls = 0;
#define QA_LOG(x) do { std::ostringstream _qa; _qa << x; logs.push_back(_qa.str()); } while (false)
#define log_info(x) QA_LOG(x)
#define log_warn(x) QA_LOG(x)
#define log_error(x) QA_LOG(x)
#define log_debug(x) QA_LOG(x)

// 生产常量基线（Calibration.cpp:27），不得放宽
constexpr double calibrationMovePauseTrackingErrorMm = 4.0;

#include "CalibrationHoldController.h"
#include "CalibrationStabilityWindow.h"

struct Axis {
    double position = 1000.0;
    double target = 1000.0;
    double motorPower = 0.0;
    double motorCurrent = 1200.0;
    double driveOutStep = 1.0;
    int stopCount = 0;
    bool holdOk = true;
    double getPosition() const { return position; }
    double getTarget() const { return target; }
    void setTarget(double v) { target = v; }
    double getPositionError() const { return position - target; }
    double getMotorPower() const { return motorPower; }
    double getMotorCurrent() const { return motorCurrent; }
    uint32_t getEncoderReadFailures() const { return 0; }
    uint32_t getEncoderLargeSteps() const { return 0; }   // 跳变检查桩：恒为 0，不干扰本测试场景
    void stop() { ++stopCount; motorPower = 0.0; }
    void reset() {}
    void resetPID() {}
    void driveOut(int pwm) { motorPower = pwm; if (pwm > 0) position += driveOutStep; }
    bool recomputeCalibrationHold(const MaslowCalibrationHold::Profile&) { return holdOk; }
};

struct FakeMachine {
    Axis axis[ARM_COUNT];
    bool geometricTargets = false;
    void setTargets(double x, double, double) {
        if (!geometricTargets) return;
        axis[_TL].target = axis[_BL].target = 1000.0 + x;
        axis[_TR].target = axis[_BR].target = 1000.0 - x;
    }
    double getTargetX() const { return 0; }
    double getTargetY() const { return 0; }
    void stopMotors() {}
    void eStop(const std::string& m) { estops.push_back(m); }
} Maslow;

struct FakeKinematics {};
FakeKinematics fakeKinematics;
FakeKinematics* getKinematics() { return &fakeKinematics; }

class Calibration {
public:
__MEASUREMENT_STATE__
    // 上一段已含 "} measurementState;" 实例声明
    int waypoint = 2;                       // 第 3 个采集点（现场故障点）
    bool calibrationInProgress = true;
    uint32_t diagnosticEncoderBaseline[ARM_COUNT] = {};
    bool moveCalibratedHorizontal(double, double, double, double, bool);
    int get_direction(double, double, double, double);
    void finishCalibrationMove(int);
};

__PRODUCTION__

int Calibration::get_direction(double, double, double, double) { return RIGHT; }
void Calibration::finishCalibrationMove(int) { ++finishCalls; }

Calibration cal;

void resetCase() {
    testClock = 100;
    logs.clear(); estops.clear(); finishCalls = 0;
    cal = Calibration{};
    Maslow.geometricTargets = false;
    for (auto& a : Maslow.axis) {
        a.position = 1000.0; a.target = 1000.0; a.motorPower = 0.0; a.motorCurrent = 1200.0;
        a.driveOutStep = 1.0; a.stopCount = 0; a.holdOk = true;
    }
}

// 通过 position = target + err 注入各带 signedError
void setErrors(double e0, double e1 = 0.0, double e2 = 0.0, double e3 = 0.0) {
    const double e[4] = {e0, e1, e2, e3};
    for (int a = 0; a < 4; ++a) Maslow.axis[a].position = Maslow.axis[a].target + e[a];
}

void tick(double fx, double fy, double tx, double ty, bool slack, unsigned long dt = 20) {
    testClock += dt;
    cal.moveCalibratedHorizontal(fx, fy, tx, ty, slack);
    // Production now relieves preload for at most 300 ms / 4 mm. The
    // default fake motor advances 1 mm per call; finish that bounded phase so
    // legacy pacing scenarios still start from the actual trajectory boundary.
    for (int i=0; i<20 && cal.measurementState.travelStarted &&
         !cal.measurementState.movePayoutPrimeComplete && estops.empty(); ++i) {
        testClock += 20;
        cal.moveCalibratedHorizontal(fx, fy, tx, ty, slack);
    }
}

int caltrackCount() {
    int n = 0;
    for (const auto& l : logs) if (l.find("CALTRACK") != std::string::npos) ++n;
    return n;
}

bool logHas(const char* needle) {
    for (const auto& l : logs) if (l.find(needle) != std::string::npos) return true;
    return false;
}

int main(int argc, char** argv) {
    if (argc != 2) { std::cerr << "need scenario\n"; return 9; }
    const std::string s = argv[1];

    if (s.rfind("coarse_payout_", 0) == 0) {
        resetCase();
        cal.waypoint=1;
        Maslow.geometricTargets=true;
        cal.measurementState.tlExtending=true;
        cal.measurementState.blExtending=true;
        tick(0,0,150,0,true);
        const double before=cal.measurementState.moveElapsedMs;
        // Field point 2: TL deficit ~12 mm, pulling TR +7.965/BR +7.059.
        setErrors(-11.992,7.965,0.0,7.059);
        tick(0,0,150,0,true);
        const double pace=(cal.measurementState.moveElapsedMs-before)/20.0;
        if (s=="coarse_payout_logged") {
            std::cout << "COARSE pace=" << pace << " estop=" << estops.size()
                      << " payout=" << cal.measurementState.movePayout[_TL] << "\n";
            return 0;
        }
        if (s=="coarse_payout_endpoint" || s=="coarse_payout_arrival_logged") {
            cal.measurementState.moveElapsedMs=20000.0;
            for(int i=0;i<20;++i) {
                setErrors(s=="coarse_payout_arrival_logged" ? -11.992 : -19.0,0.0,0.0,0.0);
                tick(0,0,150,0,true);
            }
            const int premature=finishCalls;
            for(int i=0;i<20 && !finishCalls;++i) {
                setErrors(-17.0,0.0,0.0,0.0);
                tick(0,0,150,0,true);
            }
            std::cout << "COARSE_ENDPOINT premature=" << premature << " finish=" << finishCalls
                      << " estop=" << estops.size() << "\n";
            return 0;
        }
        const bool pulling=s=="coarse_payout_pulling_blocked";
        for(int i=0;i<130 && estops.empty();++i) {
            // Keep the pulling-axis fault unambiguous after geometric targets
            // advance; 19 mm is only 3 mm beyond the 16 mm guard.
            setErrors(pulling ? -5.0 : -21.0,pulling ? 19.0 : 0.0,0.0,0.0);
            // The paying-out belt really unwinds here (0.02 mm/tick, enough
            // to keep the guard window fresh). Without encoder motion the new
            // payout no-progress guard would (correctly) stop it.
            Maslow.axis[_TL].position += i * 0.02;
            tick(0,0,150,0,true);
        }
        std::cout << "COARSE_BLOCKED estop=" << estops.size() << " finish=" << finishCalls
                  << " correct_arm=" << logHas(pulling ? "右上(TR)" : "左上(TL)") << "\n";
        return 0;
    }

    if (s.rfind("payout_", 0) == 0) {
        resetCase();
        cal.waypoint = 8;
        Maslow.geometricTargets = true;
        tick(0, 0, -150, 0, false);
        const double before = cal.measurementState.moveElapsedMs;
        // Logged point 9: left pair retracts with ~4.5 mm lag, TR pays out
        // with ~12.5 mm deficit. Keep all four positional controllers active.
        setErrors(4.5, -12.5, 4.5, 0.0);
        tick(0, 0, -150, 0, false);
        const double pace = (cal.measurementState.moveElapsedMs - before) / 20.0;
        if (s == "payout_logged") {
            std::cout << "PAYOUT pace=" << pace << " estop=" << estops.size()
                      << " right=" << cal.measurementState.movePayout[_TR]
                      << " left=" << cal.measurementState.movePayout[_TL] << "\n";
            return 0;
        }
        if (s == "payout_endpoint") {
            cal.measurementState.moveElapsedMs = 20000.0;
            for (int i=0; i<20; ++i) {
                setErrors(0.0, -19.0, 0.0, 0.0);
                tick(0, 0, -150, 0, false);
            }
            const int premature = finishCalls;
            for (int i=0; i<20 && !finishCalls; ++i) {
                setErrors(0.0, -17.0, 0.0, 0.0);
                tick(0, 0, -150, 0, false);
            }
            std::cout << "ENDPOINT premature=" << premature << " finish=" << finishCalls
                      << " estop=" << estops.size() << "\n";
            return 0;
        }
        const bool surplus = s == "payout_surplus";
        if (surplus) {
            const double elapsed = cal.measurementState.moveElapsedMs;
            setErrors(0.0, 12.5, 0.0, 0.0);
            tick(0, 0, -150, 0, false);
            std::cout << "SURPLUS pace=" << (cal.measurementState.moveElapsedMs-elapsed)/20.0 << "\n";
            return 0;
        }
        for (int i=0; i<130 && estops.empty(); ++i) {
            setErrors(0.0, -21.0, 0.0, 0.0);
            tick(0, 0, -150, 0, false);
        }
        std::cout << "PAYOUT_BLOCKED estop=" << estops.size() << " finish=" << finishCalls
                  << " right=" << logHas("右上(TR)") << "\n";
        return 0;
    }

    if (s.rfind("relief_", 0) == 0) {
        resetCase();
        cal.waypoint = 1;
        Maslow.geometricTargets = true;
        cal.measurementState.tlExtending = true;
        cal.measurementState.blExtending = true;
        for(auto& axis:Maslow.axis) axis.driveOutStep = 0.0;
        cal.moveCalibratedHorizontal(0,0,150,0,true);
        // Replay the field plateau after 1.267 mm, with no later outward
        // motion. Also exercise completely stationary / high-current relief.
        if(s=="relief_field") {
            Maslow.axis[_TL].position += 1.267;
            Maslow.axis[_BL].position += 1.267;
            Maslow.axis[_TL].motorCurrent = 35.8;
            Maslow.axis[_BL].motorCurrent = 73.1;
        }
        bool premature=false;
        for(int i=1;i<=15;++i) {
            testClock+=20;
            cal.moveCalibratedHorizontal(0,0,150,0,true);
            if(i<15 && cal.measurementState.movePayoutPrimeComplete) premature=true;
        }
        const bool complete=cal.measurementState.movePayoutPrimeComplete;
        const double before=cal.measurementState.moveElapsedMs;
        testClock+=20;
        cal.moveCalibratedHorizontal(0,0,150,0,true);
        std::cout << "RELIEF complete=" << complete << " premature=" << premature
                  << " advance=" << (cal.measurementState.moveElapsedMs>before)
                  << " estop=" << estops.size() << " finish=" << finishCalls << "\n";
        return 0;
    }

    if (s.rfind("prime_", 0) == 0) {
        resetCase();
        cal.waypoint = 4;
        Maslow.geometricTargets = true;
        cal.measurementState.trExtending = true;
        cal.measurementState.brExtending = true;
        tick(0, 0, -150, 0, true);
        if (s == "prime_confirm") {
            std::cout << "PRIME complete=" << cal.measurementState.movePayoutPrimeComplete
                      << " tr_required=" << cal.measurementState.movePayoutPrimeRequired[_TR]
                      << " tr_out=" << Maslow.axis[_TR].position-
                                            cal.measurementState.movePayoutPrimeStart[_TR]
                      << " elapsed=" << cal.measurementState.moveElapsedMs
                      << " estop=" << estops.size() << "\n";
            return 0;
        }

        // Recreate point 5 after priming: TR is commanded outward with a raw
        // deficit beyond 12 mm, then its encoder moves inward against +PWM.
        Maslow.axis[_TR].driveOutStep = 0.0;
        for (int i=0; i<10 && estops.empty(); ++i) {
            setErrors(0.0, -14.0, 0.0, 0.0);
            tick(0, 0, -150, 0, true);
        }
        tick(0, 0, -150, 0, true);
        std::cout << "PRIME_GUARD estop=" << estops.size()
                  << " right=" << logHas("放带轴 右上(TR)")
                  << " reverse=" << logHas("轨迹放带时反向回缩")
                  << " msg=" << (estops.empty() ? "" : estops[0]) << "\n";
        return 0;
    }

    // ---------- 1. pace 减速曲线 ----------
    if (s.rfind("pace_", 0) == 0) {
        const bool slack = s.find("coarse") != std::string::npos;
        const double err = std::stod(s.substr(s.rfind('_') + 1));
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 100, 0, slack);                       // 初始化帧：travelStarted=true, deltaMs=0
        if (!cal.measurementState.travelStarted) { std::cerr << "not started\n"; return 8; }
        const double before = cal.measurementState.moveElapsedMs;
        setErrors(err, 0, 0, 0);
        tick(0, 0, 100, 0, slack, 20);                   // 测量帧
        const double after = cal.measurementState.moveElapsedMs;
        const double pace = (after - before) / 20.0;
        const double pause = 20.0;
        const double decel = 12.0;
        const double minPace = 0.15;
        const double floor = minPace;
        const double expected = std::max(floor, std::min(1.0, (pause - err) / (pause - decel)));
        std::cout << std::fixed << std::setprecision(6)
                  << "PACE err=" << err << " actual=" << pace << " expected=" << expected
                  << " finite=" << std::isfinite(pace) << " estop=" << estops.size() << "\n";
        return 0;
    }

    // Bootstrap endpoint tolerance applies both before and after the first fit.
    if (s.rfind("settle_", 0) == 0 && s.find("150ms") == std::string::npos) {
        const bool slack = s.find("coarse") != std::string::npos;
        const double err = std::stod(s.substr(s.rfind('_') + 1));
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 0, 0, slack);
        int frames = 0;
        for (; frames < 120 && finishCalls == 0 && estops.empty(); ++frames) {
            setErrors(err, 0, 0, 0);
            tick(0, 0, 0, 0, slack, 20);
        }
        std::cout << "SETTLE err=" << err << " slack=" << slack
                  << " finish=" << finishCalls << " frames=" << frames
                  << " estop=" << estops.size() << "\n";
        return 0;
    }

    // ---------- 3. 越界反复换边：振荡判据已删除，不得急停也不得记日志 ----------
    if (s == "estop_osc") {
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 100, 0, true);
        setErrors(16, 0, 0, 0);  tick(0, 0, 100, 0, true, 20);   // 首次越界
        setErrors(-16, 0, 0, 0); tick(0, 0, 100, 0, true, 100);  // 换边1（旧实现：CALTRACK#1）
        setErrors(16, 0, 0, 0);  tick(0, 0, 100, 0, true, 100);  // 换边2（旧实现：<2s → 振荡急停）
        std::cout << "OSC estop=" << estops.size()
                  << " reason_osc=" << logHas("带长反复越过目标")
                  << " caltrack=" << caltrackCount()
                  << " msg=" << (estops.empty() ? "" : estops[0]) << "\n";
        return 0;
    }

    // ---------- 4. 恒定大误差不再因两秒无进展急停 ----------
    if (s == "estop_stalled") {
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 100, 0, false);                              // 精校准 progressCheck=4.0
        for (int i = 0; i < 130 && estops.empty(); ++i) {
            setErrors(21, 0, 0, 0);
            tick(0, 0, 100, 0, false, 20);
        }
        std::cout << "STALLED estop=" << estops.size() << " t=" << testClock
                  << " reason_stalled=" << logHas("暂停后跟踪无进展")
                  << " msg=" << (estops.empty() ? "" : estops[0]) << "\n";
        return 0;
    }

    // ---------- 5. 急停：绝对超时 3*durationMs+3000 ----------
    if (s == "estop_timeout") {
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 0, 0, false);                                // durationMs=500 → 阈值 4500ms
        for (int i = 0; i < 6 && estops.empty(); ++i) {
            setErrors(1, 0, 0, 0);                              // <4 不越界、<4 不 stalled
            tick(0, 0, 0, 0, false, 1600);
        }
        std::cout << "TIMEOUT estop=" << estops.size() << " t=" << testClock
                  << " reason_timeout=" << logHas("移动跟踪超时")
                  << " msg=" << (estops.empty() ? "" : estops[0]) << "\n";
        return 0;
    }

    // ---------- 6. 到点稳定 150ms ----------
    if (s == "settle_150ms") {
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 0, 0, true);
        unsigned long tStableStart = 0, tFinish = 0;
        for (int i = 0; i < 120 && finishCalls == 0; ++i) {
            setErrors(0, 0, 0, 0);
            tick(0, 0, 0, 0, true, 20);
            if (tStableStart == 0 && cal.measurementState.stabilizeTimer != 0)
                tStableStart = cal.measurementState.stabilizeTimer;
        }
        tFinish = testClock;
        std::cout << "SETTLE150 finish=" << finishCalls
                  << " tStableStart=" << tStableStart << " tFinish=" << tFinish
                  << " diff=" << (tFinish - tStableStart) << "\n";
        return 0;
    }

    // ---------- 7. reversalLogMs 随 travelStarted 初始化清零 ----------
    if (s == "reversal_init_clear") {
        resetCase();
        cal.measurementState.travelStarted = false;
        cal.measurementState.excursion[_TL].reversalLogMs = 12345;   // 预置脏值
        cal.measurementState.excursion[_TL].side = 1;
        cal.measurementState.excursion[_TL].reversed = true;
        setErrors(0, 0, 0, 0);
        tick(0, 0, 100, 0, true);                               // 初始化帧应整体清零
        std::cout << "REVINIT started=" << cal.measurementState.travelStarted
                  << " logMs=" << cal.measurementState.excursion[_TL].reversalLogMs
                  << " side=" << cal.measurementState.excursion[_TL].side
                  << " reversed=" << cal.measurementState.excursion[_TL].reversed << "\n";
        return 0;
    }

    // ---------- 8. 换边日志已删除：100ms / 300ms 间隔均不再产生 CALTRACK ----------
    // 保留两种激励的时间轴，用于回归确认日志限流与振荡急停已一并移除。
    if (s.rfind("throttle_", 0) == 0) {
        const unsigned long gap = (s.find("100") != std::string::npos) ? 100UL : 300UL;
        resetCase();
        setErrors(0, 0, 0, 0);
        tick(0, 0, 100, 0, true);                                // 初始化 t≈120
        // 与原节流场景保持相同时间轴，便于对比删除前后的行为
        setErrors(16, 0, 0, 0);  tick(0, 0, 100, 0, true, 300);   // 首次越界
        setErrors(-16, 0, 0, 0); tick(0, 0, 100, 0, true, 100);   // 换边1（旧实现：CALTRACK#1）
        setErrors(16, 0, 0, 0);  tick(0, 0, 100, 0, true, gap);   // 换边2（旧实现：视 gap 记 #2）
        std::cout << "THROTTLE gap=" << gap << " caltrack=" << caltrackCount()
                  << " estop=" << estops.size() << "\n";
        return 0;
    }

    // ---------- 收带卡滞局部守卫：只对高 PWM/高电流的收带跟踪轴生效 ----------
    if (s.rfind("retract_", 0) == 0) {
        resetCase();
        cal.waypoint = 1;                          // 现场第 2 点
        const bool slackCase    = s == "retract_slack_payout";
        const bool lowCurrent   = s == "retract_low_current";
        const bool progressCase = s == "retract_progress";
        if (slackCase) cal.measurementState.tlExtending = true;
        setErrors(0, 0, 0, 0);
        tick(0, 0, 0, 0, slackCase);               // 进入 XY 轨迹阶段，无几何放带
        for (int i = 1; i <= 150 && estops.empty(); ++i) {
            testClock += 20;
            if (slackCase) {
                // 松弛放带轴：16 mm 欠带、+400 PWM、约 20 ADC，但带长持续
                // 外放（0.02 mm/tick），收带守卫不得误停，放带守卫也应放行。
                Maslow.axis[_TL].position = Maslow.axis[_TL].target - 16.0 + i * 0.02;
                Maslow.axis[_TL].motorCurrent = 20.0;
                cal.moveCalibratedHorizontal(0, 0, 0, 0, true);
            } else {
                // 收带跟踪轴：正偏差、满幅收带 PWM。progressCase 每 tick 净收带
                // 0.02 mm（400 ms 内 0.4 mm），观察窗会不断重置；其余场景
                // 编码器完全不动。
                const double error = progressCase ? 23.0 - i * 0.02 : 23.609;
                Maslow.axis[_TR].position = Maslow.axis[_TR].target + error;
                Maslow.axis[_TR].motorPower = -700.0;
                Maslow.axis[_TR].motorCurrent = lowCurrent ? 20.0 : 750.0;
                cal.moveCalibratedHorizontal(0, 0, 0, 0, false);
            }
        }
        const char* needles[] = {"收带卡滞", "带路受阻或卷轴打滑", "右上(TR)",
                                 "实测", "目标", "偏差", "PWM", "电流",
                                 "收带位移", "持续"};
        bool fields = true;
        for (const char* needle : needles) fields = fields && logHas(needle);
        std::cout << "RETRACT scenario=" << s << " estop=" << estops.size()
                  << " elapsed=" << (testClock - 120) << " fields=" << fields
                  << " reason=" << logHas("带路受阻或卷轴打滑")
                  << " axis=" << logHas("右上(TR)")
                  << " msg=" << (estops.empty() ? "" : estops[0]) << "\n";
        return 0;
    }

    // ---------- 放带无进展守卫：只有位移能重置观察窗，电流仅用于归因 ----------
    if (s.rfind("outfeed_", 0) == 0) {
        resetCase();
        cal.waypoint = 4;                          // 现场第 5 点
        const bool lightLoad   = s == "outfeed_light_load";
        const bool noSlack     = s == "outfeed_not_slack";
        const bool missingSmall= s == "outfeed_missing_small";
        const bool spikeSingle = s == "outfeed_spike_single";
        const bool spikePeriod = s == "outfeed_spike_periodic";
        if (!noSlack) cal.measurementState.trExtending = true;
        setErrors(0, 0, 0, 0);
        tick(0, 0, 0, 0, !noSlack);                // 进入 XY 轨迹阶段
        for (int i = 1; i <= 150 && estops.empty(); ++i) {
            testClock += 20;
            // 右侧放带轴：默认 23 mm 欠带、+400 PWM、10 ADC 且带长不动。
            // lightLoad 每 tick 真实外放 0.02 mm；missingSmall 只欠带 1 mm。
            // 尖峰场景每 1500 ms 中有 300 ms 跳到 417 ADC（现场终态电流）。
            const double error = missingSmall ? -1.0
                                              : (-23.0 + (lightLoad ? i * 0.02 : 0.0));
            const unsigned long elapsed = static_cast<unsigned long>(i * 20);
            const bool spiking = spikeSingle ? (elapsed >= 1000 && elapsed < 1300)
                                             : (spikePeriod && elapsed % 1500 < 300);
            Maslow.axis[_TR].position = Maslow.axis[_TR].target + error;
            Maslow.axis[_TR].motorPower = 400.0;
            Maslow.axis[_TR].motorCurrent = spiking ? 417.0 : 10.0;
            cal.moveCalibratedHorizontal(0, 0, 0, 0, !noSlack);
        }
        const char* needles[] = {"放带无进展", "右上(TR)", "实测", "目标",
                                 "偏差", "PWM", "电流", "放带位移", "持续"};
        bool fields = true;
        for (const char* needle : needles) fields = fields && logHas(needle);
        const char* cls = logHas("驱动无输出") ? "low" : (logHas("带路卡滞") ? "high" : "none");
        std::cout << "PAYOUTGUARD scenario=" << s << " estop=" << estops.size()
                  << " elapsed=" << (testClock - 120) << " fields=" << fields
                  << " reason=" << logHas("放带无进展")
                  << " axis=" << logHas("右上(TR)") << " cls=" << cls
                  << " msg=" << (estops.empty() ? "" : estops[0]) << "\n";
        return 0;
    }

    std::cerr << "unknown scenario " << s << "\n";
    return 3;
}
'''


class CalibrationDecelerationQATest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        source = CPP.read_text(encoding="utf-8-sig")
        header = HDR.read_text(encoding="utf-8-sig")
        production = extract_function(source, FUNC_SIG)
        measurement_state = extract_measurement_state(header)
        cls.function_text = production
        cls.source_text = source
        cls.header_text = header
        program = (HARNESS.replace("__MEASUREMENT_STATE__", measurement_state)
                          .replace("__PRODUCTION__", production))
        cls.temp = tempfile.TemporaryDirectory(prefix="maslow-decel-qa-")
        cls.addClassCleanup(cls.temp.cleanup)
        folder = Path(cls.temp.name)
        cpp = folder / "decel.cpp"
        exe = folder / ("decel.exe" if os.name == "nt" else "decel")
        cpp.write_text(program, encoding="utf-8")
        result = subprocess.run(
            compiler_command(ROOT) + ["-std=c++17", "-O0", "-g", "-I", str(ROOT/"FluidNC/src/Maslow"), str(cpp), "-o", str(exe)],
            text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        if result.returncode:
            raise AssertionError("生产减速函数 harness 编译失败:\n" + result.stdout)
        cls.exe = exe

    def run_scenario(self, name):
        result = subprocess.run([str(self.exe), name], capture_output=True, text=True)
        detail = (result.stdout + "\n" + result.stderr).strip()
        self.assertEqual(result.returncode, 0, "场景 {} (rc={}):\n{}".format(name, result.returncode, detail))
        return detail

    def parse_pace(self, name):
        out = self.run_scenario(name)
        m = re.search(r"actual=([0-9.]+).*expected=([0-9.]+).*finite=([01]).*estop=(\d+)", out)
        self.assertIsNotNone(m, out)
        return float(m.group(1)), float(m.group(2)), int(m.group(3)), int(m.group(4))

    def test_point2_logged_payout_deficit_allows_pulling_progress(self):
        out=self.run_scenario("coarse_payout_logged")
        pace=float(re.search(r"pace=([0-9.]+)",out).group(1))
        self.assertAlmostEqual(pace,1.0,places=5)
        self.assertIn("estop=0 payout=1",out)

    def test_point2_payout_arrival_remains_bounded(self):
        self.assertIn("premature=0 finish=1 estop=0",self.run_scenario("coarse_payout_endpoint"))

    def test_point2_logged_payout_error_can_settle_after_travel(self):
        self.assertIn("premature=1 finish=1 estop=0",self.run_scenario("coarse_payout_arrival_logged"))

    def test_point2_payout_deficit_beyond_allowance_stops(self):
        self.assertIn("estop=0 finish=0",self.run_scenario("coarse_payout_blocked"))

    def test_point2_pulling_error_does_not_receive_payout_allowance(self):
        self.assertIn("estop=0 finish=0",self.run_scenario("coarse_payout_pulling_blocked"))

    def test_point9_payout_deficit_does_not_freeze_pulling_pair(self):
        out = self.run_scenario("payout_logged")
        pace = float(re.search(r"pace=([0-9.]+)", out).group(1))
        self.assertGreater(pace, 0.8, out)
        self.assertIn("estop=0 right=1 left=0", out)

    def test_relief_ends_early_at_maximum_outward_travel(self):
        out = self.run_scenario("prime_confirm")
        self.assertIn("complete=1", out)
        self.assertIn("tr_required=4", out)
        self.assertIn("tr_out=4", out)
        self.assertIn("elapsed=0", out)
        self.assertIn("estop=0", out)

    def test_point2_field_plateau_continues_after_bounded_relief(self):
        self.assertIn("complete=1 premature=0 advance=1 estop=0 finish=0",
                      self.run_scenario("relief_field"))

    def test_stationary_relief_does_not_require_independent_payout(self):
        self.assertIn("complete=1 premature=0 advance=1 estop=0 finish=0",
                      self.run_scenario("relief_stationary"))

    def test_reverse_payout_does_not_stop_calibration(self):
        out = self.run_scenario("prime_reverse")
        self.assertIn("estop=0", out)

    def test_payout_headroom_does_not_relax_arrival_or_surplus_gates(self):
        self.assertIn("premature=0 finish=1 estop=0", self.run_scenario("payout_endpoint"))
        self.assertIn("pace=0.9375", self.run_scenario("payout_surplus"))

    def test_payout_error_does_not_trigger_progress_estop(self):
        self.assertIn("estop=0 finish=0", self.run_scenario("payout_blocked"))

    def test_bootstrap_pacing_before_and_after_first_fit(self):
        for phase in ("coarse", "fitted"):
            for err in (0, 3, 4, 8, 12, 15, 20, 21):
                with self.subTest(phase=phase, err=err):
                    actual, _, finite, stops = self.parse_pace(f"pace_{phase}_{err}")
                    self.assertEqual((finite, stops), (1, 0))
                    floor = 0.15
                    self.assertAlmostEqual(actual, max(floor, min(1, (20 - err) / 8)), places=5)
        self.assertIn("constexpr double minPace = 0.15;", self.function_text)
        self.assertIn("constexpr double paceFloor = minPace;", self.function_text)
        self.assertIn("std::max(paceFloor, std::min(1.0,", self.function_text)

    def test_bootstrap_endpoint_before_and_after_first_fit(self):
        # 转点误差 17 mm 可交给后续满张力采样收敛；19 mm 仍拒绝采样。
        for phase in ("coarse", "fitted"):
            self.assertIn("finish=1", self.run_scenario(f"settle_{phase}_17"))
            self.assertIn("finish=0", self.run_scenario(f"settle_{phase}_19"))

    def test_repeated_large_reversals_no_longer_stop(self):
        out = self.run_scenario("estop_osc")
        self.assertIn("estop=0", out)
        self.assertIn("reason_osc=0", out)
        self.assertIn("caltrack=0", out)
        self.assertNotIn("oscillatingArm", self.function_text)
        self.assertNotIn("带长反复越过目标", self.function_text)

    def test_two_second_stall_estop_removed(self):
        out = self.run_scenario("estop_stalled")
        self.assertIn("estop=0", out)
        self.assertNotIn("now - move.progressCheckedAt >= 2000", self.function_text)
        self.assertNotIn("暂停后跟踪无进展", self.function_text)

    def test_estop_absolute_timeout(self):
        out = self.run_scenario("estop_timeout")
        self.assertIn("estop=1", out)
        self.assertIn("reason_timeout=1", out)
        self.assertIn("3.0 * durationMs + 3000.0", self.function_text)

    def test_driven_retract_stall_stops_with_attributable_reason(self):
        out = self.run_scenario("retract_stall")
        self.assertIn("estop=1", out)
        self.assertIn("msg=Calibration retracting belt stalled under drive", out)
        self.assertIn("fields=1 reason=1 axis=1", out)
        elapsed = int(re.search(r"elapsed=(\d+)", out).group(1))
        self.assertGreaterEqual(elapsed, 2000, "2 s 无位移守卫过早/过晚触发")
        self.assertLess(elapsed, 3000, "卡滞不应拖到绝对超时")

    def test_unloaded_slack_payout_does_not_trip_retract_guard(self):
        out = self.run_scenario("retract_slack_payout")
        self.assertIn("estop=0", out)
        self.assertIn("reason=0 axis=0", out)

    def test_retracting_belt_with_encoder_progress_does_not_trip(self):
        out = self.run_scenario("retract_progress")
        self.assertIn("estop=0", out)
        self.assertIn("reason=0", out)

    def test_retract_guard_requires_actual_effort(self):
        out = self.run_scenario("retract_low_current")
        self.assertIn("estop=0", out)
        self.assertIn("reason=0", out)

    def test_no_drive_payout_stops_with_attributable_reason(self):
        out = self.run_scenario("outfeed_no_drive")
        self.assertIn("estop=1", out)
        self.assertIn("msg=Calibration payout belt has no drive output", out)
        self.assertIn("fields=1 reason=1 axis=1 cls=low", out)
        elapsed = int(re.search(r"elapsed=(\d+)", out).group(1))
        self.assertGreaterEqual(elapsed, 2000, "2 s 无进展守卫过早触发")
        self.assertLess(elapsed, 3000, "放带失驱不应拖到绝对超时")

    def test_single_current_spike_does_not_interrupt_window(self):
        out = self.run_scenario("outfeed_spike_single")
        self.assertIn("estop=1", out)
        self.assertIn("fields=1 reason=1", out)
        elapsed = int(re.search(r"elapsed=(\d+)", out).group(1))
        self.assertGreaterEqual(elapsed, 2000)
        self.assertLess(elapsed, 3000)

    def test_periodic_current_spikes_do_not_reset_window(self):
        out = self.run_scenario("outfeed_spike_periodic")
        self.assertIn("estop=1", out)
        self.assertIn("fields=1 reason=1", out)
        elapsed = int(re.search(r"elapsed=(\d+)", out).group(1))
        self.assertGreaterEqual(elapsed, 2000)
        self.assertLess(elapsed, 4000, "周期性电流尖峰不得让守卫漏抓到绝对超时")
        # 电流只参与归因文案，不得参与观察窗判据
        self.assertNotIn("payoutStallMaxCurrentAdc", self.function_text)
        self.assertIn("const bool payingOut = slack[arm] && pwm >= payoutStallMinPwm &&\n"
                      "                               missing >= payoutStallMinMissingMm;",
                      self.function_text)
        self.assertIn("payoutLowCurrentClassifyAdc", self.function_text)

    def test_small_payout_demand_does_not_trip(self):
        out = self.run_scenario("outfeed_missing_small")
        self.assertIn("estop=0", out)
        self.assertIn("reason=0", out)

    def test_low_current_but_moving_payout_does_not_trip(self):
        out = self.run_scenario("outfeed_light_load")
        self.assertIn("estop=0", out)
        self.assertIn("reason=0", out)

    def test_payout_guard_respects_slack_direction(self):
        out = self.run_scenario("outfeed_not_slack")
        self.assertIn("estop=0", out)
        self.assertIn("reason=0", out)
        # 方向仍由几何 extending 标志决定，未被实测趋势动态改写。
        self.assertIn("withSlack && move.trExtending", self.function_text)

    def test_settle_requires_150ms(self):
        out = self.run_scenario("settle_150ms")
        self.assertIn("finish=1", out)
        m = re.search(r"diff=(\d+)", out)
        self.assertIsNotNone(m, out)
        diff = int(m.group(1))
        self.assertGreaterEqual(diff, 150, "到点稳定不足 150ms")
        self.assertLess(diff, 175, "到点稳定远超时长")
        self.assertIn("constexpr unsigned long settledMs = 150;", self.function_text)

    # ---- 诊断日志 ----
    def test_reversal_log_ms_initialized_clean(self):
        out = self.run_scenario("reversal_init_clear")
        self.assertIn("started=1", out)
        self.assertIn("logMs=0", out)
        self.assertIn("side=0", out)
        self.assertIn("reversed=0", out)
        self.assertIn("for (auto& excursion : move.excursion) excursion = {};", self.function_text)

    def test_no_caltrack_log_and_no_oscillation_estop_criterion(self):
        for scenario in ("throttle_100", "throttle_300"):
            with self.subTest(scenario=scenario):
                out = self.run_scenario(scenario)
                self.assertIn("caltrack=0", out, "换边日志已删除，不应再产生 CALTRACK")
                self.assertIn("estop=0", out, "振荡不再触发急停")
        self.assertNotIn("CALTRACK", self.function_text)
        self.assertNotIn("reversalLogMs", self.function_text)
        self.assertIn("if (now - move.moveBegin >= 3.0 * durationMs + 3000.0)", self.function_text)
        self.assertNotIn("Calibration payout failed to move outward", self.function_text)
        # 字段本身保留（dead field 无害），初始化清零行为仍受 test_reversal_log_ms_initialized_clean 覆盖
        self.assertIn("unsigned long reversalLogMs = 0;", self.header_text)


if __name__ == "__main__":
    unittest.main()
