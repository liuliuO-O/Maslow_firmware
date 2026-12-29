#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace MaslowCalibrationSamplingHold {
// Parameters for the steady-reference sampling hold: damped position feedback
// with a continuous output and a slew limit to avoid jumps around zero.
constexpr double proportionalGain = 300.0;
constexpr double velocityDamping = 8.0;
constexpr double velocityFilterSeconds = 0.020;
constexpr double maxDrivePWM = 800.0;
constexpr double maxSlewPWMPerSecond = 2500.0;
// 锁定保持阶段持续施加的收带偏置。只有位置环在零误差时输出为零会令四带变松，
// 在被动球轮底盘上导致轻微拖移和换向松带；固定偏置以约 0.33 mm 偏差维持适度张力。
constexpr double preloadPWM = 100.0;

class Controller {
public:
    Controller() = default;
    explicit Controller(double preload) : preloadDrive(preload) {}
    void reset() { initialized = false; }
    double output() const { return drive; }

    bool update(uint32_t now, double position, double target, double previousDrive) {
        if (!std::isfinite(position) || !std::isfinite(target) || !std::isfinite(previousDrive)) {
            reset();
            return false;
        }
        if (!initialized || target != reference) {
            initialized = true;
            lastTime = now;
            lastPosition = position;
            reference = target;
            speed = 0;
            drive = clamp(previousDrive, -maxDrivePWM, maxDrivePWM);
            return true;
        }
        const uint32_t elapsed = now - lastTime;
        if (elapsed == 0) return true;
        if (elapsed > 100U) {
            reset();
            return false;
        }

        const double seconds = elapsed / 1000.0;
        const double measuredSpeed = (position - lastPosition) / seconds;
        speed += (seconds / (velocityFilterSeconds + seconds)) * (measuredSpeed - speed);
        const double effort = proportionalGain * (target - position) - velocityDamping * speed;
        // Keep the previous minimum-drive compensation continuous so there is no
        // output jump near zero.
        const double boost = clamp(effort / 150.0, -1.0, 1.0) * 75.0;
        const double desired = clamp(effort * (948.0 / 1023.0) + boost - preloadDrive, -maxDrivePWM, maxDrivePWM);
        const double change = maxSlewPWMPerSecond * seconds;
        drive = clamp(desired, drive - change, drive + change);
        lastTime = now;
        lastPosition = position;
        return true;
    }

private:
    static double clamp(double value, double low, double high) {
        return std::max(low, std::min(value, high));
    }
    bool initialized = false;
    uint32_t lastTime = 0;
    double lastPosition = 0, reference = 0, speed = 0, drive = 0;
    double preloadDrive = preloadPWM;
};
}  // namespace MaslowCalibrationSamplingHold
