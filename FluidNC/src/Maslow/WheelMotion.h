// Based on Maslow firmware, upstream/zzk f85995d5 and Spider motion control.
// Copyright (c) 2024 Maslow CNC. See source files for license and restrictions.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace WheelMotion {
constexpr float softRangeMm = 0.3f;
constexpr double pwmLimit = 1023.0;  // 水平运动收放带共用驱动范围，正放负收。
constexpr double pausePreload = 200.0;
constexpr double pausePayoutLimit = 200.0;

// 水平 Jog/Cycle：每轴仅处理自己的位置环输出，不读取其他轴或诊断结果。
struct Output {
    uint32_t last = 0;
    bool active = false;

    int command(uint32_t now, int previous, double raw, float gap) {
        const uint32_t dt = active ? std::min<uint32_t>(now - last, 15U) : 5U;
        last = now;
        active = true;
        if (!std::isfinite(raw) || !std::isfinite(gap)) return 0;
        const float scale = std::min(1.0f, std::abs(gap) / softRangeMm);
        const int desired = static_cast<int>(std::max(-pwmLimit, std::min(pwmLimit, raw * scale)));
        if (!desired || (previous < 0 && desired > 0) || (previous > 0 && desired < 0)) return 0;
        // 只限制增力，误差从 2 到 3 mm 时斜率从 5 增至 12 PWM/ms。
        const double blend = std::min(1.0, std::max(0.0, std::abs(double(gap)) - 2.0));
        const int step = static_cast<int>((5.0 + 7.0 * blend) * dt);
        return desired > 0 ? std::min(desired, previous + step) : std::max(desired, previous - step);
    }
};

// 仅监测异常。error 为实测减目标，放带受阻直接看持续失跟，不累计欠量。
struct LoadGuard {
    uint32_t since = 0, last = 0;
    double baseline = 0;
    int direction = 0;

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

// 低电流且持续失跟时保留超时监测。仅发出告警或停机，不产生试探 PWM。
struct SlackGuard {
    uint32_t since = 0, last = 0, lastTimeout = 0;
    bool pending = false, seen = false;

    int check(uint32_t now, double error, int pwm, double adc) {
        const bool suspect = adc < 150 && ((pwm <= -600 && error > 3) || (pwm >= 150 && error < -1.5));
        if (!pending || now - last > 100U) since = now;
        last = now;
        pending = suspect;
        if (!pending || now - since < 15000U) return 0;
        const bool repeated = seen && now - lastTimeout <= 30000U;
        seen = true;
        lastTimeout = since = now;
        return repeated ? 2 : 1;
    }
};

// 只在持续失跟时限制规划速度，原有用户倍率不变，恢复时逐档放开。
struct FeedGuard {
    int percent = 100;
    uint32_t healthySince = 0, lastChange = 0, timeoutAt = 0;
    bool recovering = false, timedOut = false;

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
}  // namespace WheelMotion
