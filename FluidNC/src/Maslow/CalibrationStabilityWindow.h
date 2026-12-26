#pragma once

#include <cmath>
#include <cstdint>

namespace MaslowCalibrationStability {
constexpr uint32_t stableDurationMs = 750;
constexpr uint32_t maxObservationGapMs = 100;
constexpr float maxSpanMm = 0.5f;

// Requires all four belt positions to stay within a small span for a continuous
// window before a measurement snapshot is accepted.
class Window {
public:
    void reset() { active = false; }

    bool update(uint32_t now, const float position[4], bool held) {
        for (int arm = 0; arm < 4; ++arm) {
            if (!std::isfinite(position[arm])) {
                reset();
                return false;
            }
        }
        if (!held) {
            reset();
            return false;
        }
        if (!active || now - last > maxObservationGapMs) {
            start(now, position);
            return false;
        }
        last = now;
        for (int arm = 0; arm < 4; ++arm) {
            if (position[arm] < minimum[arm]) minimum[arm] = position[arm];
            if (position[arm] > maximum[arm]) maximum[arm] = position[arm];
            if (maximum[arm] - minimum[arm] > maxSpanMm) {
                start(now, position);
                return false;
            }
        }
        return now - since >= stableDurationMs;
    }

private:
    void start(uint32_t now, const float position[4]) {
        active = true;
        since = last = now;
        for (int arm = 0; arm < 4; ++arm) minimum[arm] = maximum[arm] = position[arm];
    }

    bool active = false;
    uint32_t since = 0, last = 0;
    float minimum[4] = {}, maximum[4] = {};
};
}  // namespace MaslowCalibrationStability
