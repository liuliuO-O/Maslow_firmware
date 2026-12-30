#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

// 仅用于 Ready To Cut 空闲保长。负 PWM 收带，正 PWM 放带。
namespace IdleHold {
constexpr double gain = 100.0;
constexpr double deadbandMm = 0.2;
constexpr double maxPWM = 100.0;
constexpr double slewPerMs = 2.5;

struct Controller {
    bool active = false;
    uint32_t last = 0;
    double drive = 0;

    void reset() { active = false; }

    bool update(uint32_t now, double error) {
        if (!std::isfinite(error)) return false;
        const uint32_t elapsed = active ? now - last : 0;
        if (elapsed > 100U) return false;
        if (!active) drive = 0;
        active = true;
        last = now;

        // 死区内立即撤力。反向先过零，增力沿用 2500 PWM/s 的斜率。
        const double magnitude = std::min(maxPWM, gain * std::max(0.0, std::abs(error) - deadbandMm));
        if (magnitude == 0 || drive * error < 0) {
            drive = 0;
        } else {
            drive = std::copysign(std::min(magnitude, std::abs(drive) + slewPerMs * elapsed), error);
        }
        return true;
    }
};

// 每个窗口统计带长峰谷及实际驱动指令换向，跨窗口保留上一非零方向。
struct Window {
    double low = 0, high = 0;
    int lastSign = 0, peak = 0;
    unsigned flips = 0;

    void begin(double position) {
        low = high = position;
        peak = flips = 0;
    }

    void observe(double position, int pwm) {
        low = std::min(low, position);
        high = std::max(high, position);
        peak = std::max(peak, std::abs(pwm));
        if (!pwm) return;
        const int sign = pwm > 0 ? 1 : -1;
        if (lastSign && sign != lastSign) ++flips;
        lastSign = sign;
    }
};
}  // namespace IdleHold
