#pragma once

#include <cmath>
#include <cstdint>
#include <cstdio>

// 四轴预紧和两根下带复紧分别保留窗口，避免同一轴的第二次判紧覆盖第一次。
class TightTrace {
    static constexpr unsigned preCount = 50;
    static constexpr unsigned windowMs = 500;
    static constexpr unsigned intervalMs = 10;
    static constexpr unsigned slotCount = 6;

    struct Frame {
        int32_t position, target;
        int16_t command, drive;
        uint16_t adc;
        int16_t offset;
    };

    struct Window {
        Frame frames[preCount * 2 + 1];
        uint32_t last = 0, event = 0;
        int waypoint = 0, run = 0;
        unsigned before = 0, next = 0, after = 0, sent = 0;
        bool triggered = false, finished = false, skipped = false;
    };

    Window windows[slotCount];
    uint32_t lastPrint = 0;
    unsigned lost = 0;
    bool recording = false, pending = false;

    static unsigned slot(unsigned arm, bool bottom) {
        return bottom ? arm + 2 : arm;
    }

    template<class Axis>
    static Frame sample(Axis& axis, int16_t offset) {
        return {int32_t(std::lround(axis.getPosition() * 1000)),
                int32_t(std::lround(axis.getTarget() * 1000)),
                int16_t(axis.getMotorPower()), axis.getDrivePWM(), axis.getCachedADC(), offset};
    }

    static unsigned index(const Window& w, unsigned n) {
        if (n < w.before) return (w.next + preCount - w.before + n) % preCount;
        return preCount + n - w.before;
    }

    static void clear(Window& w) {
        w.before = w.next = w.after = w.sent = 0;
        w.triggered = w.finished = w.skipped = false;
    }

public:
#ifdef MASLOW_VERBOSE_TIGHT_TRACE
    static constexpr bool verbose = true;
#else
    static constexpr bool verbose = false;
#endif
    bool active() const { return pending || lost; }

    void reset() {
        for (auto& w : windows) clear(w);
        lost = 0;
        recording = pending = false;
    }

    template<class Axis>
    void observe(Axis* axes, uint32_t now, int waypoint, int run, bool bottom) {
        recording = true;
        for (unsigned arm = bottom ? 2 : 0; arm < 4; ++arm) {
            auto& w = windows[slot(arm, bottom)];
            if (w.triggered || w.skipped) continue;
            if (w.before && now - w.last < intervalMs) continue;
            w.waypoint = waypoint;
            w.run = run;
            w.last = now;
            w.frames[w.next] = sample(axes[arm], int16_t(now));
            w.next = (w.next + 1) % preCount;
            if (w.before < preCount) ++w.before;
        }
    }

    template<class Axis>
    void trigger(Axis& axis, unsigned arm, uint32_t now, bool bottom) {
        auto& w = windows[slot(arm, bottom)];
        if (w.triggered || w.skipped) {
            ++lost;
            w.skipped = true;
            return;
        }
        // 以判紧后第一次位置环输出为零点，保留实际采样间隔。
        while (w.before) {
            auto& first = w.frames[index(w, 0)];
            if (uint16_t(now - uint16_t(first.offset)) <= windowMs) break;
            --w.before;
        }
        for (unsigned n = 0; n < w.before; ++n) {
            auto& f = w.frames[index(w, n)];
            f.offset = int16_t(uint16_t(f.offset) - uint16_t(now));
        }
        w.frames[preCount] = sample(axis, 0);
        w.event = w.last = now;
        w.triggered = pending = true;
    }

    void finishRound() {
        if (!recording) return;
        recording = false;
        for (auto& w : windows) {
            if (w.triggered) w.finished = true;
            else clear(w);
            w.skipped = false;
        }
    }

    template<class Axis>
    bool service(Axis* axes, uint32_t now, char* line, unsigned capacity) {
        static const char* const names[] = {"TL", "TR", "BL", "BR", "BL", "BR"};
        pending = false;
        for (unsigned i = 0; i < slotCount; ++i) {
            auto& w = windows[i];
            if (!w.triggered) continue;
            pending = true;
            const uint32_t elapsed = now - w.event;
            if (elapsed <= windowMs && now - w.last >= intervalMs && w.after < preCount) {
                w.last = now;
                w.frames[preCount + 1 + w.after++] = sample(axes[i < 4 ? i : i - 2], int16_t(elapsed));
            }
        }
        if (now - lastPrint < 20) return false;
        if (lost) {
            std::snprintf(line, capacity, "TIGHTTRACE lost=%u", lost);
            lost = 0;
            lastPrint = now;
            return true;
        }
        for (unsigned i = 0; i < slotCount; ++i) {
            auto& w = windows[i];
            if (!w.triggered || !w.finished || now - w.event < windowMs) continue;
            const unsigned total = w.before + 1 + w.after;
            int used = std::snprintf(line, capacity, "TIGHTTRACE wp=%d run=%d %s/%s t=%lu n=%u/%u",
                                     w.waypoint, w.run, i < 4 ? "pre" : "bottom", names[i],
                                     static_cast<unsigned long>(w.event), w.sent, total);
            for (unsigned j = 0; j < 4 && w.sent < total; ++j) {
                const auto& f = w.frames[index(w, w.sent)];
                if (used < 0 || unsigned(used) >= capacity) break;
                int len = std::snprintf(line + used, capacity - used, " %d,%ld,%ld,%d,%d,%u",
                                        f.offset, long(f.position), long(f.target), f.command, f.drive, unsigned(f.adc));
                if (len < 0 || unsigned(len) >= capacity - used) {
                    line[used] = 0;
                    break;
                }
                used += len;
                ++w.sent;
            }
            if (w.sent == total) clear(w);
            lastPrint = now;
            return true;
        }
        return false;
    }
};

// 默认构建不为六组 101 帧窗口预留静态内存。需要回放判紧时启用详细追踪。
#ifdef MASLOW_VERBOSE_TIGHT_TRACE
using CalibrationTrace = TightTrace;
#else
struct CalibrationTrace {
    void reset() {}
    void finishRound() {}
    bool active() const { return false; }
    template<class... Args> void observe(Args&&...) {}
    template<class... Args> void trigger(Args&&...) {}
    template<class... Args> bool service(Args&&...) { return false; }
};
#endif
