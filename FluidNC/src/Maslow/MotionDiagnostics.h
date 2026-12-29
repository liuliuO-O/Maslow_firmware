#pragma once

#include "MaslowEnums.h"
#include <cmath>
#include <cstdint>

// Keep the first six frames and a rolling tail. The last control update is
// also retained when it falls between the 50 ms samples.
struct JogHistory {
    struct Frame {
        uint32_t elapsed;
        float target[ARM_COUNT], position[ARM_COUNT], pwm[ARM_COUNT];
    };
    struct EventFrame {
        Frame motion;
        float speed[ARM_COUNT], adc[ARM_COUNT];
        uint32_t failures[ARM_COUNT];
        unsigned fresh = 0;
    };
    struct Event {
        static constexpr unsigned size = 11;
        EventFrame frames[size]{};
        unsigned count = 0, next = 0, axis = 0;
        uint32_t trigger = 0, saturatedSince[ARM_COUNT]{};
        bool saturated[ARM_COUNT]{};
        const char* reason = nullptr;

        bool wantsFrame(const Frame& frame) {
            if (reason && frame.elapsed - trigger > 250) return false;
            bool triggered = false;
            for (int arm = _TL; arm < ARM_COUNT && !reason; ++arm) {
                if (std::abs(frame.pwm[arm]) < 1000) saturated[arm] = false;
                else if (!saturated[arm]) {
                    saturated[arm] = true;
                    saturatedSince[arm] = frame.elapsed;
                }
                if (std::abs(frame.target[arm] - frame.position[arm]) > 5) reason = "error";
                else if (saturated[arm] && frame.elapsed - saturatedSince[arm] >= 100) reason = "saturation";
                if (reason) {
                    axis = arm;
                    trigger = frame.elapsed;
                    triggered = true;
                }
            }
            return triggered || !count || frame.elapsed - frames[(count - 1) % size].motion.elapsed >= 50;
        }
    } event;
    uint32_t id = 0, lastId = 0, started = 0, stoppedAt = 0;
    const char* reason = "idle";
    Frame settled{};
    bool hasSettled = false;
    static constexpr unsigned window = 6;
    Frame first[window]{}, tail[window]{}, last{}, stopped{};
    unsigned count = 0, next = 0;
    bool hasStop = false, stopPending = false;
    uint32_t lastSample = 0, lastPrint = 0;

    void capture(const Frame& frame) {
        last = frame;
        if (count && frame.elapsed - lastSample < 50) return;
        lastSample = frame.elapsed;
        if (count < window) first[count] = frame;
        else tail[(count - window) % window] = frame;
        ++count;
    }

    // Return retained frames in chronological order, without duplicating
    // the last sample or overlapping the two windows on short moves.
    const Frame* pop(const char*& phase) {
        if (next < count && next < window) {
            phase = "start";
            return &first[next++];
        }
        if (next == window && count > 2 * window) next = count - window;
        if (next < count) {
            phase = "end";
            return &tail[(next++ - window) % window];
        }
        if (next == count) {
            ++next;
            if (last.elapsed != lastSample) {
                phase = "end";
                return &last;
            }
        }
        if (stopPending) {
            stopPending = false;
            phase = "stop";
            return &stopped;
        }
        return nullptr;
    }
};

// Fixed-size, read-only summaries. No motor commands or log writes during sampling.
struct MotionDiagnostics {
    enum class Mode { Jog, Move, Hold, Cycle };

    struct Axis {
        double startPosition = 0, startTarget = 0;
        double position = 0, target = 0, pwm = 0;
        double peakError = 0, peakStep = 0, peakPWM = 0;
        uint32_t peakErrorMs = 0, saturatedMs = 0, reversals = 0;
        int lastSign = 0, loadedSign = 0;
        uint32_t loadedFlips = 0, atLimitMs = 0;

        void sample(double pos, double tgt, double output, uint32_t elapsed, uint32_t dt, bool movingToPoint = false) {
            if (elapsed == 0) {
                startPosition = pos;
                startTarget = tgt;
            } else {
                const double step = std::abs(tgt - target);
                if (step > peakStep) peakStep = step;
                if (std::abs(pwm) >= 1000 && dt <= 100) saturatedMs += dt;
                if (dt <= 100 && (pwm >= 600 || pwm <= (movingToPoint ? -800 : -1023))) atLimitMs += dt;
            }
            position = pos;
            target = tgt;
            pwm = output;
            const double error = std::abs(tgt - pos);
            if (error > peakError) {
                peakError = error;
                peakErrorMs = elapsed;
            }
            if (std::abs(output) > peakPWM) peakPWM = std::abs(output);
            const int sign = (output > 0) - (output < 0);
            if (std::abs(output) >= 80) {
                if (loadedSign && sign != loadedSign) ++loadedFlips;
                loadedSign = sign;
            }
            if (sign != 0) {
                if (lastSign != 0 && lastSign != sign) ++reversals;
                lastSign = sign;
            }
        }
    };

    Mode mode = Mode::Jog;
    int waypoint = -1;
    unsigned mask = 0;
    uint32_t start = 0, last = 0, samples = 0;
    Axis axes[ARM_COUNT];

    bool beginSample(uint32_t now) {
        if (samples && now - last < 5) return false;
        if (!samples) start = last = now;
        ++samples;
        return true;
    }
};
