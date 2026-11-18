"""QA 独立回归：Maslow stall-recovery 状态机（safety_control）安全边界测试。

直接提取生产 Maslow.cpp 的 safety_control() 与 StallRecovery 定义，
用受控的时钟 / 轴 / 状态驱动，验证：
  A 真卡死必须在有界时间内 eStop，且保留全部点名字段；
  B 瞬时卡滞（1 次重试）可恢复并继续当前 G-code 指令；
  C 恢复后的 15mm 守卫追赶窗口是否真的能保护正在追赶的轴（重点怀疑）；
  D $X / 退出运动后不得留下静默封锁。

不修改任何生产源码；本文件仅为测试代码。
"""
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

from test_calibration_bootstrap import compiler_command, extract_function

ROOT = Path(__file__).resolve().parents[3]


def extract_stall_block(source):
    """提取 safety_control 依赖的匿名 namespace（常量 + StallRecovery）。"""
    anchor = source.index('constexpr uint32_t kStallWindowMs')
    start = source.rfind('namespace {', 0, anchor)
    end = source.index('}  // namespace', anchor) + len('}  // namespace')
    return source[start:end]


HARNESS = r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

constexpr int ARM_COUNT = 4;
enum { _TL = 0, _TR = 1, _BL = 2, _BR = 3 };
#define TLEncoderLine 2
#define TREncoderLine 1
#define BLEncoderLine 3
#define BREncoderLine 0

uint32_t clockMs = 0;
unsigned long millis() { return clockMs; }
using String = std::string;

std::vector<std::string> logs;
#define log_info(x) do { std::ostringstream _qa_s; _qa_s << x; logs.push_back(_qa_s.str()); } while (false)
#define log_warn(x) log_info(x)
#define log_error(x) log_info(x)
#define log_debug(x) log_info(x)

enum class State { Idle, Jog, Cycle, Alarm };
struct SysMock { State value = State::Idle; State state() const { return value; } void set_state(State s) { value = s; } } sys;

// production StallRecovery block references MotorUnit::defaultStallRampMs
struct MotorUnit { static constexpr uint32_t defaultStallRampMs = 140; };

PRODUCTION_CODE

struct Axis {
    double position = 0, target = 0, current = 1110, nominalPwm = 0;
    uint32_t unloadUntilMs = 0, rampStartMs = 0, rampUntilMs = 0;
    int unloadCount = 0, finishCount = 0, stopCount = 0;

    bool stallUnloadActive(uint32_t now) const { return static_cast<int32_t>(unloadUntilMs - now) > 0; }
    void beginStallUnload(uint32_t now, uint32_t ms) {
        unloadUntilMs = now + (ms ? ms : 60);
        rampStartMs = rampUntilMs = 0;
        ++unloadCount;
    }
    void finishStallUnload(uint32_t now, uint32_t rampMs) {
        unloadUntilMs = 0;
        if (rampMs == 0) rampMs = MotorUnit::defaultStallRampMs;  // mirrors production
        rampStartMs = now; rampUntilMs = now + rampMs;
        ++finishCount;
    }
    void stop() { ++stopCount; unloadUntilMs = rampStartMs = rampUntilMs = 0; nominalPwm = 0; }
    double getMotorPower() const {
        if (stallUnloadActive(clockMs)) return 0.0;             // real de-energised rest
        if (static_cast<int32_t>(rampUntilMs - clockMs) > 0) {
            uint32_t span = rampUntilMs - rampStartMs;
            double frac = span ? static_cast<double>(clockMs - rampStartMs) / span : 1.0;
            return nominalPwm * std::clamp(frac, 0.12, 1.0);    // soft re-power ramp
        }
        return nominalPwm;
    }
    double getPosition() const { return position; }
    double getTarget() const { return target; }
    double getPositionError() const { return position - target; }
    double getMotorCurrent() const { return current; }
    double getBeltSpeed() const { return 0.0; }
    uint32_t getEncoderReadFailures() const { return 0; }
};

int estopCount = 0, stopJobCount = 0, planResetCount = 0;
std::vector<std::string> estopMessages;

void plan_reset() { ++planResetCount; }
void stopJob() { ++stopJobCount; }

struct Maslow_ {
    Axis axis[4];
    int panicCount = 0;
    void panic() { ++panicCount; }
    String axis_id_to_label(int id) {
        switch (id) {
            case TLEncoderLine: return "TL";
            case TREncoderLine: return "TR";
            case BLEncoderLine: return "BL";
            case BREncoderLine: return "BR";
        }
        return "??";
    }
    void eStop(String message);
    void safety_control();
} Maslow;

void Maslow_::eStop(String message) {
    ++estopCount; estopMessages.push_back(message); sys.set_state(State::Alarm);
}

SAFETY_BODY

// 800 mm/min = 13.333 mm/s; dt = 10 ms -> 0.13333 mm planner advance per tick.
constexpr double FEED = 0.133333;

void prepare(State st) {
    clockMs = 0;
    Maslow = Maslow_{};
    sys.set_state(st);
    logs.clear(); estopMessages.clear();
    estopCount = stopJobCount = planResetCount = 0;
    for (auto& a : Maslow.axis) a.nominalPwm = -1023.0;  // full output on all belts
}

// Advance one 10 ms control tick: planner always moves target; physical belts
// move by move[a] unless they are unloading / re-power ramping.
void step(const double move[4]) {
    clockMs += 10;
    for (int a = 0; a < 4; ++a) {
        Axis& x = Maslow.axis[a];
        x.target += FEED;
        if (x.stallUnloadActive(clockMs)) continue;
        if (static_cast<int32_t>(x.rampUntilMs - clockMs) > 0) continue;
        x.position += move[a];
    }
    Maslow.safety_control();
}

// Realistic closed-loop catch-up: a freed belt accelerates toward the planner
// target at up to `maxPerTick`, but backs off as it closes so it never overshoots
// a moving target (this is what the PID position loop actually does). Used by
// the 15 mm guard scenario so a healthy recovery is genuinely modelled.
void stepServo(double maxPerTick) {
    clockMs += 10;
    for (int a = 0; a < 4; ++a) {
        Axis& x = Maslow.axis[a];
        x.target += FEED;
        if (x.stallUnloadActive(clockMs)) continue;
        if (static_cast<int32_t>(x.rampUntilMs - clockMs) > 0) continue;
        const double err = x.target - x.position;   // +ve => belt behind planner
        double advance = FEED;                       // baseline: follow the planner
        if (err > 0) advance += std::min(maxPerTick, err);
        else if (err < 0) advance += std::max(-maxPerTick, err);
        x.position += advance;
    }
    Maslow.safety_control();
}

bool logHas(const char* needle) {
    for (const auto& l : logs) if (l.find(needle) != std::string::npos) return true;
    return false;
}

int main(int argc, char** argv) {
    assert(argc == 2);
    const std::string scenario = argv[1];

    if (scenario == "hard_jam") {
        // -------- A: physically jammed, never moves --------
        prepare(State::Jog);
        const double stuck[4] = {0, FEED, FEED, FEED};
        for (int i = 0; i < 800 && estopCount == 0; ++i) step(stuck);
        assert(estopCount == 1);
        assert(clockMs <= 3500);                       // bounded (first detect + <=2800ms window)
        assert(Maslow.axis[0].unloadCount == 2);       // two bounded retries were attempted
        assert(Maslow.axis[0].finishCount == 2);
        bool named = false, fields = false;
        for (const auto& l : logs) {
            if (l.find("卸力重试 2 次后仍卡滞") != std::string::npos) {
                named = true;
                fields = l.find("点动停止") != std::string::npos   // jog captured before eStop
                      && l.find("TL") != std::string::npos
                      && l.find("满输出 600 ms 仅位移") != std::string::npos
                      && l.find("PWM ") != std::string::npos
                      && l.find("电流 ") != std::string::npos
                      && l.find(" ADC，实测 ") != std::string::npos
                      && l.find(" / 目标 ") != std::string::npos;
            }
        }
        assert(named && fields);
        assert(estopMessages[0].find("运动堵转") != std::string::npos);
        std::cout << "HARD_JAM t=" << clockMs << " unload=" << Maslow.axis[0].unloadCount << "\n";

    } else if (scenario == "transient_recover") {
        // -------- B: stick for one window, then frees, catch-up fast --------
        prepare(State::Cycle);
        const double stuck[4] = {0, FEED, FEED, FEED};
        for (int i = 0; i < 300 && Maslow.axis[0].finishCount < 1; ++i) step(stuck);
        assert(Maslow.axis[0].unloadCount == 1 && Maslow.axis[0].finishCount == 1);
        const double moving[4] = {0.20, FEED, FEED, FEED};  // frees and slightly outruns feed
        for (int i = 0; i < 200 && !logHas("卡滞已解除"); ++i) step(moving);
        assert(logHas("卡滞已解除"));
        assert(logHas("继续执行当前 G-code 指令"));
        for (int i = 0; i < 200; ++i) step(moving);         // keep cutting a while
        assert(estopCount == 0);
        // must NOT have stopped / reset the planner / aborted the job
        assert(Maslow.axis[0].stopCount == 0);
        assert(planResetCount == 0 && stopJobCount == 0);
        std::cout << "TRANSIENT_RECOVER t=" << clockMs << " err=" << Maslow.axis[0].getPositionError() << "\n";

    } else if (scenario == "catchup_guard") {
        // -------- C: 2-retry recovery, belt frees but catch-up is bounded --------
        // This is the field case: planner ran ~1.6 s while the belt was pinned,
        // so target leads by ~21 mm when the belt finally frees.
        prepare(State::Cycle);
        const double stuck[4] = {0, FEED, FEED, FEED};
        for (int i = 0; i < 500 && Maslow.axis[0].finishCount < 2; ++i) step(stuck);
        assert(Maslow.axis[0].unloadCount == 2 && Maslow.axis[0].finishCount == 2);
        const double errAtRecovery = std::fabs(Maslow.axis[0].getPositionError());
        assert(errAtRecovery > 15.0);  // confirm the precondition: real target lead exists
        // Belt frees; it moves (that is what "recovered" means) but can only
        // close the gap gradually. Any normal movement repeatedly re-arms the
        // stall state machine's "travelled >= 0.4 mm" branch.
        // Belt frees and the PID position loop pulls it toward the planner
        // target at up to 30 mm/s of extra catch-up, never overshooting.
        const double catchUpPerTick = 0.30;
        bool recovered = false;
        uint32_t tRecover = 0;
        for (int i = 0; i < 700 && estopCount == 0; ++i) {
            stepServo(catchUpPerTick);
            if (!recovered && logHas("卡滞已解除")) { recovered = true; tRecover = clockMs; }
        }
        assert(recovered);
        std::cout << "CATCHUP err_at_recovery=" << errAtRecovery
                  << " tRecover=" << tRecover << " tEstop=" << clockMs
                  << " dt_recover_to_estop=" << (clockMs - tRecover)
                  << " estop=" << estopCount
                  << " final_err=" << std::fabs(Maslow.axis[0].getPositionError()) << "\n";
        if (estopMessages.size()) std::cout << "CATCHUP_MSG=" << estopMessages[0] << "\n";
        // SAFE expectation: a recovered belt still cutting must NOT be killed by
        // the 15 mm guard while it is legally catching up.
        if (estopCount != 0) {
            std::cout << "BUG: recovered belt killed during catch-up\n";
            return 2;
        }

    } else if (scenario == "guard_rearm") {
        // -------- C3: 复核修复不破坏 $X 后守卫重新生效 --------
        // 修复让 skipTrackGuardMs 跨恢复帧保留；但离开运动(!moving)分支
        // 必须仍能把它清零，否则 $X 后新点动会继承一个被永久停用的守卫。
        prepare(State::Jog);
        const double stuck[4] = {0, FEED, FEED, FEED};
        for (int i = 0; i < 300 && Maslow.axis[0].unloadCount < 1; ++i) step(stuck);
        assert(Maslow.axis[0].unloadCount == 1);
        // 此刻 skipTrackGuardMs 已被设为 now+3800（非零）。离开运动：
        sys.set_state(State::Idle);
        Maslow.safety_control();
        assert(!Maslow.axis[0].stallUnloadActive(clockMs));
        assert(Maslow.axis[0].unloadUntilMs == 0);
        // 重新点动：制造纯跟踪故障——belt 完全不动，target 持续推进，
        // 误差必然快速超过 15mm，且不会进入 stall 恢复（belt 位移=0 但 PWM
        // 由 mock 控制，这里直接给一个稳定高误差场景）。
        sys.set_state(State::Jog);
        // 先把 belt 拉到明显落后：直接设定 target 前移 20mm（模拟已累积偏差）
        Maslow.axis[0].target += 20.0;
        const double frozen[4] = {0, FEED, FEED, FEED};  // belt 0 静止
        int frames = 0;
        for (; frames < 60 && estopCount == 0; ++frames) step(frozen);
        assert(estopCount == 1);
        assert(estopMessages[0].find("带长偏差超过 15 mm") != std::string::npos);
        assert(frames >= 5 && frames <= 12);             // 约 6 帧计数后 eStop
        std::cout << "GUARD_REARM OK frames=" << frames << "\n";

    } else if (scenario == "x_clear") {
        // -------- D: leaving motion (eStop/$X) must clear suppression --------
        prepare(State::Jog);
        const double stuck[4] = {0, FEED, FEED, FEED};
        for (int i = 0; i < 300 && Maslow.axis[0].unloadCount < 1; ++i) step(stuck);
        assert(Maslow.axis[0].unloadCount == 1);
        assert(Maslow.axis[0].stallUnloadActive(clockMs));   // in the unload window
        sys.set_state(State::Idle);                          // eStop / $X path
        Maslow.safety_control();
        assert(!Maslow.axis[0].stallUnloadActive(clockMs));  // unload window cleared
        assert(Maslow.axis[0].unloadUntilMs == 0);
        sys.set_state(State::Jog);                           // operator jogs again
        const double moving[4] = {0.20, FEED, FEED, FEED};
        const double p0 = Maslow.axis[0].position;
        for (int i = 0; i < 40; ++i) step(moving);
        assert(Maslow.axis[0].position > p0);                // axis responds, not silent
        assert(estopCount == 0);
        std::cout << "X_CLEAR OK\n";

    } else {
        std::cerr << "unknown scenario " << scenario << "\n";
        return 3;
    }
    std::cout << "PASS " << scenario << "\n";
    return 0;
}
'''.replace('PRODUCTION_CODE', '__STALL__').replace('SAFETY_BODY', '__SAFETY__')


class StallRecoveryQATest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        machine = (ROOT / 'FluidNC/src/Maslow/Maslow.cpp').read_text(encoding='utf-8-sig')
        safety = extract_function(machine, 'void Maslow_::safety_control()')
        stall = extract_stall_block(machine)
        code = HARNESS.replace('__STALL__', stall).replace('__SAFETY__', safety)
        cls.temp = tempfile.TemporaryDirectory(prefix='maslow-stall-qa-')
        cls.addClassCleanup(cls.temp.cleanup)
        folder = Path(cls.temp.name)
        cpp = folder / 'stall.cpp'
        cls.exe = folder / ('stall.exe' if os.name == 'nt' else 'stall')
        cpp.write_text(code, encoding='utf-8')
        subprocess.run(compiler_command(ROOT) + ['-std=c++17', '-O0', str(cpp), '-o', str(cls.exe)], check=True)

        # 反向对照（不碰源文件）：在提取出的生产代码副本中撤销本轮修复——
        # 删除 `rec.skipTrackGuardMs = guardHoldOff;` 这一行，回到 Round 1 的
        # 状态。若撤销后 C 场景重新 FAIL（误杀），则证明该行正是有效修复，
        # 且当前源文件确实包含它。
        patched = safety.replace(
            '                rec.skipTrackGuardMs = guardHoldOff;\n'
            '                if (wasRetrying) rec.skipTrackGuardMs = nowMs + 1500;',
            '                if (wasRetrying) rec.skipTrackGuardMs = nowMs + 1500;')
        cls.patch_applied = (patched != safety)
        patched_code = HARNESS.replace('__STALL__', stall).replace('__SAFETY__', patched)
        pcpp = folder / 'stall_patched.cpp'
        cls.pexec = folder / ('stall_patched.exe' if os.name == 'nt' else 'stall_patched')
        pcpp.write_text(patched_code, encoding='utf-8')
        subprocess.run(compiler_command(ROOT) + ['-std=c++17', '-O0', str(pcpp), '-o', str(cls.pexec)], check=True)

    def run_scenario(self, name):
        result = subprocess.run([str(self.exe), name], capture_output=True, text=True)
        detail = (result.stdout + '\n' + result.stderr).strip()
        if result.returncode != 0:
            self.fail('场景 {} 失败(rc={}):\n{}'.format(name, result.returncode, detail))
        return detail

    def test_A_hard_jam_estops_bounded_with_named_fields(self):
        out = self.run_scenario('hard_jam')
        self.assertIn('unload=2', out)

    def test_B_transient_stall_recovers_and_continues(self):
        self.run_scenario('transient_recover')

    def test_C_recovered_belt_not_killed_by_15mm_guard(self):
        # 若失败（rc=2）= 源码 Bug：可恢复卡滞在追赶期被 15mm 守卫误杀。
        out = self.run_scenario('catchup_guard')
        self.assertIn('estop=0', out)

    def test_C2_rootcause_patch_proves_skip_guard_wipe(self):
        # 反向对照：撤销修复（删掉保留 skipTrackGuardMs 的那行，回到 Round 1）。
        # 若撤销后 C 场景重新误杀（FAIL），证明该行正是有效修复且当前源码含它。
        self.assertTrue(self.patch_applied, '反向对照补丁未匹配到生产代码，需更新替换锚点')
        result = subprocess.run([str(self.pexec), 'catchup_guard'], capture_output=True, text=True)
        detail = (result.stdout + '\n' + result.stderr).strip()
        self.assertNotEqual(result.returncode, 0,
                            '撤销修复后应复现误杀，但 C 场景仍 PASS（修复可能无效或未被提取）:\n' + detail)
        self.assertIn('带长偏差超过 15 mm', detail)
        self.assertIn('BUG: recovered belt killed', detail)

    def test_D_x_unlock_leaves_no_silent_suppression(self):
        self.run_scenario('x_clear')

    def test_D2_guard_rearms_after_x_unlock(self):
        # 复核修复副作用：跨帧保留 guard 后，$X 离开运动仍须清零它，
        # 下次点动的 15mm 守卫必须正常生效（不能被永久停用）。
        out = self.run_scenario('guard_rearm')
        self.assertIn('GUARD_REARM OK', out)


if __name__ == '__main__':
    unittest.main()
