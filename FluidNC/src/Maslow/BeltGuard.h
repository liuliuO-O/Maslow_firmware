// 参考 dev/maslow-v2 (WheelMotion.h / BeltMotionControl.h) 的失跟监督思路，适配 zzk 的位置环：
// 只监测、只协调降速/暂停，不改变位置环本身的输出，也不放松既有安全保护。
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace BeltGuard {

// 饱和失跟分级：某轴满输出仍被目标甩开时给风险等级。
// 0 = 正常；2 = 持续 320ms，交由 FeedGuard 把规划速度降到 40%；
// 3 = 持续 2s 且误差 >=10mm，或 5s 误差不下降，交由上层请求进给保持（自动暂停）。
// error 为 实测 - 目标（同 MotorUnit::getPositionError），pwm 正=放带、负=收带。
struct LoadGuard {
    uint32_t since = 0, last = 0;
    double   baseline = 0;
    int      direction = 0;

    int level(uint32_t now, double error, int pwm) {
        const int load = pwm <= -950 && error >= 4 ? -1 : pwm >= 150 && error <= -5 ? 1 : 0;
        if (load != direction || now - last > 100U) {
            since = now;
            baseline = std::abs(error);
            direction = load;
        }
        last = now;
        if (!load) return 0;
        const uint32_t held = now - since;
        if (held >= 2000U && std::abs(error) >= 10) return 3;
        if (held >= 5000U && std::abs(error) >= baseline - .5) return 3;
        return held >= 320U ? 2 : 0;
    }
};

// 只在持续失跟时限制规划速度（40%），不覆盖操作者更低的倍率；健康 3s 后每 0.5s 回升 10%。
// 由 Planner::plan_set_belt_limit 对带带运动（beltMotion）生效，仅限制当前块的有效速度上限。
struct FeedGuard {
    int      percent = 100;
    uint32_t healthySince = 0, lastChange = 0, timeoutAt = 0;
    bool     recovering = false, timedOut = false;

    void update(uint32_t now, int risk) {
        if (timedOut && now - timeoutAt >= 5000U) timedOut = false;
        if (risk >= 2 || timedOut) {
            percent = 40;
            recovering = false;
        } else if (percent < 100) {
            if (!recovering) {
                healthySince = lastChange = now;
                recovering = true;
            }
            if (now - healthySince >= 3000U && now - lastChange >= 500U) {
                percent = std::min(100, percent + 10);
                lastChange = now;
            }
        }
    }
};

// 自动暂停停稳后才观察恢复：误差在 1.2~1.8s 内不收敛才由上层 E-Stop；
// 收敛到 5mm 内则维持暂停，等待操作者检查机械后手动恢复。
struct HoldRecovery {
    uint32_t sampleTime = 0;
    float    prior = 0;
    unsigned improving = 0;
    bool     started = false;

    uint32_t deadline(uint32_t now, float peak) {
        if (!started) {
            started = true;
            sampleTime = now;
            prior = peak;
        }
        if (!std::isfinite(peak)) peak = 1e3f;
        if (now - sampleTime >= 200U) {
            if (now - sampleTime <= 300U && prior - peak >= .2f) improving = std::min(2U, improving + 1U);
            else improving = 0;
            prior = peak;
            sampleTime = now;
        }
        if (peak > prior + .15f) improving = 0;
        return improving >= 2 && peak < 8 && now - sampleTime < 200U ? 1800U : 1200U;
    }
};

}  // namespace BeltGuard
