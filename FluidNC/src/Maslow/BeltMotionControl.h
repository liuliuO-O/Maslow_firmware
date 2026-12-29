#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

// Spider 水平滚轮底盘。正值放带，负值收带。只消费已有编码器和 ADC 缓存。
namespace BeltMotion {
constexpr float coreRadius = 25.0f;
constexpr float cutLength = 10000.0f / 4;  // 四条等长裁切
constexpr float knotLength = 11.0f;        // 每条一个结，估算占用
constexpr float netLength = cutLength - knotLength;  // 未扣盘内固定段和内部带路
constexpr float layer = 1.4f;          // 暂用含齿厚度，待测等效层厚
constexpr float reduction = 36.0f / 24.0f;
constexpr float ratedRPM = 75.0f;     // 减速箱输出，已含 60:1
constexpr float pi = 3.14159265f;
// 持续收带预紧：不用弹簧，由四轴共同维持适度张力，避免远端或近端掉进零张力死区。
// 校准转点、锁定保持和空闲保持使用较低的偏置，避免拖动万向球底盘。
constexpr float motionPreloadBase = 120.0f;       // Jog/Cycle 基础收带偏置 PWM
constexpr float motionPreloadFar = 40.0f;         // 相对最短带继续加力的上限
constexpr float calibMovePreloadBase = 90.0f;     // 水平校准转点基础收带偏置 PWM
constexpr float calibMovePreloadFar = 30.0f;
constexpr float idlePreloadPWM = 60.0f;           // Ready To Cut 空闲保持偏置 PWM
constexpr float preloadMaxPWM = 200.0f;
// 水平运动跟随误差检查上限：与 zzk 的 50 mm 保护一致，低于该值不做分级降速或暂停。
constexpr float motionErrorLimit = 50.0f;

inline float limit(float x, float low, float high) {
    return std::max(low, std::min(x, high));
}

// 卷径仅修正小幅速度前馈，不改变独立 AS5600 的长度标定。
inline float estimatedRadius(float length) {
    return std::sqrt(coreRadius * coreRadius + layer * limit(netLength - length, 0, netLength) / pi);
}

// 按相对最短带长度、估算卷径和当前电流估计所需收带偏置。电流只限制已明显吃力的轴，
// 低电流（疑似松带）时保持较大预紧，不能把 ADC 当作张力闭环。
inline float tensionBias(float shortest, float length, float adc, float base, float farExtra) {
    const float far = limit((length - shortest) / 250.0f, 0.0f, 1.0f);
    const float radiusScale = limit(estimatedRadius(length) / 38.5f, 0.65f, 1.0f);
    const float currentScale = limit((450.0f - adc) / 300.0f, 0.35f, 1.0f);
    return limit((base + farExtra * far) * radiusScale * currentScale, 0.0f, preloadMaxPWM);
}

// 两种水平运动共用。微小反向指令先退到零，避免测长量化触发反复换向。
// 放带已跟上且电流低时减小主动送带，欠放 1.5 mm 以上恢复原辅助能力。
inline float releaseDemand(float desired, float gap, float requested, float measured,
                           float adc, float lengthDelta) {
    if (desired <= 0 || requested < .5f || gap >= 1.5f || !std::isfinite(adc)) return desired;
    const float far = limit(lengthDelta / 300, 0, 1);
    const float light = limit((180 - adc) / 140, 0, 1);
    const float following = limit((measured - .55f * requested) / std::max(1.0f, .45f * requested), 0, 1);
    return desired * (1 - (.25f + .40f * far) * light * following * limit((1.5f - gap) / .8f, 0, 1));
}

inline float smoothDrive(float prior, float desired, float gap, float change) {
    if (!std::isfinite(desired)) return 0;
    if (std::abs(gap) < 1.5f && std::abs(desired) < (prior * desired > 0 ? 8.f : 32.f))
        desired = 0;
    // 需要反向时先沿斜坡回零。
    if (prior * desired < 0) desired = 0;
    return prior + limit(desired - prior, -change, change);
}

// 跟随误差检查：与 zzk 一致，仅在 50 mm 以上持续 350 ms 才判定严重失跟。
// 50 mm 以下不再按 3/5/8/12 mm 分级降速或暂停，避免正常负载波动切碎运动。
// 位置硬保护另由 safety_control 的 50 mm / 10 次计数执行。
struct FollowGuard {
    uint32_t start = 0, last = 0;
    bool tracking = false;
    int level(uint32_t now, float error, int pwm) {
        (void)pwm;
        const float gap = std::abs(error);
        if (now - last > 100U) { last = now; tracking = false; return 0; }
        last = now;
        if (gap < motionErrorLimit) { tracking = false; return 0; }
        if (!tracking) { tracking = true; start = now; }
        return now - start >= 350U ? 3 : 0;
    }
};

// 自动暂停停稳后才观察恢复。原 1200 ms 期限只在健康、限力且连续收敛时延长一次。
struct HoldRecovery {
    uint32_t sampleTime = 0;
    float prior = 0;
    unsigned improving = 0;
    bool started = false, unsafe = false;
    uint32_t deadline(uint32_t now, float peak, bool healthy) {
        if (!started) {
            started = true;
            sampleTime = now;
            prior = peak;
        }
        unsafe |= !healthy || !std::isfinite(peak);
        if (now - sampleTime >= 200U) {
            if (now - sampleTime <= 300U && prior - peak >= .2f) improving = std::min(2U, improving + 1U);
            else improving = 0;
            prior = peak;
            sampleTime = now;
        }
        if (peak > prior + .15f) improving = 0;
        return !unsafe && improving >= 2 && peak < 8 && now - sampleTime < 200U ? 1800U : 1200U;
    }
};

// 水平校准按时间沿线段推进；循环停顿不追赶，接近端点按制动距离降速。
struct Traverse {
    uint32_t last = 0;
    double distance = 0, speed = 0, length = 0;
    void begin(uint32_t now, double dx, double dy) {
        last = now;
        speed = distance = 0;
        length = std::sqrt(dx * dx + dy * dy);
    }
    double advance(uint32_t now, double peakError) {
        const double dt = std::min<uint32_t>(now - last, 12U) * .001;
        last = now;
        const double left = length - distance;
        if (left <= .001) return 1;
        const double cap = peakError >= 5 ? 7 : (peakError >= 3 ? 15 : 24);
        const double target = std::min(cap, std::sqrt(2 * 90 * left));
        const double old = speed;
        speed += std::max(-90 * dt, std::min(90 * dt, target - speed));
        distance = std::min(length, distance + (speed + old) * .5 * dt);
        return distance / length;
    }
};

// 32 个 100 ms 帧。长度 mm，速度 0.1 mm/s，保留带符号驱动与 ADC 均值。
struct History {
    struct Axis {
        float pos, target;
        int16_t speed10, demand10, pwm, adc;
    };
    struct Frame {
        uint32_t time;
        int32_t line;
        int16_t feed, rapid;
        Axis axes[4];
    };
    static constexpr unsigned capacity = 32;
    Frame frames[capacity] = {};
    unsigned next = 0, count = 0;
    uint32_t last = 0, printed = 0;
    bool frozen = false;

    void clear() { count = next = 0; frozen = false; }
    Frame* capture(uint32_t now, bool force) {
        if (frozen || (!force && count && now - last < 100U)) return nullptr;
        last = now;
        Frame& f = frames[next];
        f.time = now;
        next = (next + 1) % capacity;
        if (count < capacity) ++count;
        return &f;
    }
    const Frame* pop(uint32_t now) {
        frozen = true;
        if (!count || now - printed < 120U) return nullptr;
        printed = now;
        const unsigned index = (next + capacity - count) % capacity;
        --count;
        return &frames[index];
    }
};
static_assert(sizeof(History) < 2600, "belt recorder RAM budget");

struct Tracker {
    bool active = false, slow = false, paying = false, yielding = false;
    uint32_t targetTime = 0, feedbackTime = 0, windowTime = 0;
    float lastTarget = 0, lastPosition = 0, windowTarget = 0, windowPosition = 0;
    float requested = 0, measured = 0, rpm = 0, efficiency = -1, debt = 0;
    unsigned bad = 0, good = 0;
    int role = 0;
    uint32_t outputTime = 0;
    bool outputActive = false;
    int lastDirection = 0;
    uint32_t lastDriven = 0;
    float opposed = 0;
    bool coasting = false;
    // 放带方向稳定时参考 zzk 的小助力。按四轴中最吃力的收带轴逐渐减小助力，
    // 同时保留欠放恢复区。只削减原有指令，不产生新的放带或反向指令。
    float payoutLoad = 0;
    uint32_t lastAssist = 0;
    bool assisted = false;
    float smoothPayout(uint32_t now, float drive, float gap, float delta, float load) {
        const uint32_t dt = outputActive ? std::min<uint32_t>(now - outputTime, 15U) : 0U;
        payoutLoad += limit(load - payoutLoad, -.004f * dt, .012f * dt);
        if (now - lastAssist >= 120U || requested <= .5f) assisted = false;
        if (requested <= .5f || now - feedbackTime > 30U) return drive;
        const float weight = limit((requested - .5f) / 3.f, 0, 1);
        if (drive < 0) {
            // 刚主动送带后的 120 ms 内逐渐恢复正常预紧，不削弱持续预紧。
            if (!assisted) return drive;
            const float fade = limit((120.f - (now - lastAssist)) / 60.f, 0, 1);
            const float brake = 45.f + 978.f * limit((-gap - .5f) / 1.f, 0, 1);
            return drive + weight * fade * (std::max(drive, -brake) - drive);
        }
        const float far = limit((delta - 100.f) / 200.f, 0, 1);
        const float margin = limit((3.f - gap) / 1.5f, 0, 1);
        const float cap = 210.f - 50.f * far - 60.f * payoutLoad;
        return drive + weight * margin * (std::min(drive, cap) - drive);
    }

    float peakError = 0;
    unsigned reversals = 0;
    int loggedDirection = 0;
    void recordDrive(float error, int pwm) {
        peakError = std::max(peakError, std::abs(error));
        const int dir = (pwm >= 32) - (pwm <= -32);
        if (dir && dir * loggedDirection < 0) ++reversals;
        if (dir) loggedDirection = dir;
    }
    // 只削减已有输出，绝不凭低 ADC 判定松带或产生反向驱动。
    float coordinate(uint32_t now, float desired, float gap, float adc, float delta, float diagonalLoad) {
        const uint32_t dt = outputActive ? std::min<uint32_t>(now - outputTime, 15U) : 0U;
        opposed += limit(diagonalLoad - opposed, -.008f * dt, .016f * dt);
        // 已在外放时只按超出目标的相对速度预估未来 40 ms，不把正常放带量算成超放。
        // 只撤正驱动；明显欠放、采样过旧或实际落后时立即交还控制。
        const bool predicting = requested >= .5f && measured > requested + 1.f &&
                                gap > 0 && gap < 1.5f && now - feedbackTime <= 30U;
        const float remaining = gap - .040f * (measured - requested);
        coasting = predicting && remaining <= (coasting ? .15f : 0.f);
        if (desired > 0 && predicting)
            desired *= coasting ? 0.f : limit(remaining / .35f, 0, 1);
        if (requested < .5f || gap <= 0 || !std::isfinite(adc)) return desired;
        if (desired < 0) {
            // 对角处于高负荷收带且本轴正在欠放，只减反拉，不主动多送。
            const float ease = limit(gap / .5f, 0, 1) * limit((requested - measured + 2) / 2, 0, 1);
            return desired * (1 - .8f * opposed * ease);
        }
        // 慢速长带：采用窗口放带效率，避开低速单帧速度噪声。
        if (!paying || slow || efficiency < .8f || gap >= 1.6f || adc < 0) return desired;
        const float far = limit((delta - 120) / 180, 0, 1);
        const float light = limit((100 - adc) / 70, 0, 1);
        const float following = limit((efficiency - .8f) / .16f, 0, 1);
        const float margin = limit((1.6f - gap) / .6f, 0, 1);
        return desired * (1 - .85f * far * light * following * margin);
    }
    float shape(uint32_t now, int previous, float desired, float gap, float adc, float lengthDelta, bool yielding) {
        const uint32_t dt = outputActive ? std::min<uint32_t>(now - outputTime, 15U) : 5U;
        outputTime = now;
        outputActive = true;
        desired = releaseDemand(desired, gap, requested, measured, adc, lengthDelta);
        const int direction = (desired > 0) - (desired < 0);
        if (direction * lastDirection < 0 && std::abs(gap) < 1.5f &&
            std::abs(desired) < 180 && now - lastDriven < 30U) return 0;
        const float change = (std::abs(gap) >= 2 ? 12.f : 5.f) * dt;
        float out = smoothDrive(previous, desired, gap, change);
        // 运动中禁止以旧方向追赶新目标。欠放让力和放带限幅优先。
        if (out * desired <= 0) return 0;
        if (yielding && requested < -.5f) out = std::max(-600.f, out);
        // 收紧原有放带上限时立即生效。
        if (out > 0) {
            out = std::min(out, desired);
            if (out >= 32 && requested > .5f) { assisted = true; lastAssist = now; }
        }
        if (std::abs(out) >= .5f) {
            lastDriven = now;
            lastDirection = direction;
        }
        return out;
    }
    float trim = 0;
    uint32_t trimTime = 0, stressTime = 0;
    bool stressed = false;

    // 持续收带预紧。预紧不因跟踪误差增大或电流低于旧门槛而消失，否则放带轴在远端
    // 容易进入零输出并松带；仅在让力、反馈中断或未启用时退出。error 仅保留接口兼容。
    void preload(uint32_t now, float shortest, float length, float error, float adc, bool enabled) {
        (void)error;
        const uint32_t dt = now - trimTime;
        trimTime = now;
        if (!enabled || !std::isfinite(adc) || adc < 0 || adc >= 1500 || dt > 100U || !active) {
            trim = 0;
            return;
        }
        const float goal = tensionBias(shortest, length, adc, motionPreloadBase, motionPreloadFar);
        trim += limit(goal - trim, -1.6f * dt, .6f * dt);
    }

    bool overloaded(uint32_t now, float excess, int pwm) {
        if (requested > -.5f || pwm > -980 || excess < 5) {
            stressed = false;
            return false;
        }
        if (!stressed) { stressed = true; stressTime = now; }
        return now - stressTime >= 250U;
    }

    void reset() { *this = {}; }

    static void speed(uint32_t now, float value, uint32_t& last, float& previous, float& filtered) {
        const uint32_t dt = now - last;
        if (dt < 10) return;
        const float instant = (value - previous) * 1000.0f / dt;
        filtered += dt / (30.0f + dt) * (instant - filtered);
        previous = value;
        last = now;
    }

    void observe(uint32_t now, uint32_t sample, float target, float position) {
        const float delta = target - lastTarget;
        const bool reversed = std::abs(delta) > 0.02f && delta * role < 0;
        if (!active || reversed || now - targetTime > 100U || sample - feedbackTime > 100U) {
            const bool continuous = active && reversed && now - targetTime <= 100U && sample - feedbackTime <= 100U;
            const float priorTrim = trim;
            const uint32_t priorOutput = outputTime;
            const bool shaped = outputActive;
            const float oldPeak = peakError;
            const unsigned oldReversals = reversals;
            const int oldLoggedDirection = loggedDirection;
            const int direction = lastDirection;
            const uint32_t driven = lastDriven;
            reset();
            if (continuous) {
                peakError = oldPeak;
                reversals = oldReversals;
                loggedDirection = oldLoggedDirection;
                trim = priorTrim;
                trimTime = now;
                outputTime = priorOutput;
                outputActive = shaped;
                lastDirection = direction;
                lastDriven = driven;
            }
            active = true;
            targetTime = windowTime = now;
            feedbackTime = sample;
            windowTarget = lastTarget = target;
            windowPosition = lastPosition = position;
            return;
        }
        if (std::abs(delta) > 0.02f) role = delta > 0 ? 1 : -1;
        const bool newTarget = now - targetTime >= 10U;
        speed(now, target, targetTime, lastTarget, requested);
        speed(sample, position, feedbackTime, lastPosition, measured);
        if (newTarget) rpm = requested * (60.0f * reduction) / (2.0f * pi * estimatedRadius(position));

        const float demand = target - windowTarget;
        const uint32_t elapsed = now - windowTime;
        if (elapsed >= 80U && (std::abs(demand) >= 0.6f || elapsed >= 250U)) {
            // 低速累积至 250 ms，近零需求不做除法。欠放只看当前误差，不跨段追补。
            paying = demand >= 0.2f;
            efficiency = paying ? std::max(0.0f, (position - windowPosition) / demand) : -1.0f;
            if (!paying || efficiency >= 0.90f) {
                bad = 0;
                if (!paying || ++good >= 2) slow = false;
            } else if (efficiency < 0.80f) {
                good = 0;
                if (++bad >= 3) slow = true;
            } else {
                good = bad = 0;
            }
            windowTime = now;
            windowPosition = position;
            windowTarget = target;
        }
        debt = paying ? std::max(0.0f, target - position) : 0.0f;
        // 避免欠放误差在 3 mm 附近波动导致四轴收带限幅反复切换。
        yielding = debt > (yielding ? 2.4f : 3.f);
    }

    float command(float pid, float error, float adc, bool yieldTakeup) const {
        // 仅给 20% 名义速度前馈，阻尼和前馈合计不超过 120 PWM。
        const float assist = limit(0.20f * 1023.0f * rpm / ratedRPM + 2.0f * (requested - measured), -120, 120);
        float base = pid + assist;
        // 速度项不能单独反向越过目标。
        if (error * base <= 0) base = 0;
        // 持续预紧可让轴在误差较小时保持收带取向；欠放让力只限制收带侧最大值，
        // 不撤掉预紧，否则放带轴会因零输出丢张力、远端更难出带。
        float drive = base;
        if (trim > 0) drive -= trim;
        if (drive > 0) {
            float cap = 600;
            // 低 ADC 只作为可能空转的辅助信息，不能据此判定带张力。
            if (paying && adc < 150 && slow) cap = debt > 5 ? 160 : 200;
            drive = std::min(drive, cap * limit(error / 0.5f, 0, 1));
        } else if (yieldTakeup && requested < -0.5f) {
            drive = std::max(drive, -600.0f);
        }
        return limit(drive, -1023, 1023);
    }
};

// 水平校准转点单轴控制器。目标已按相对起点连续化，控制器使用速度前馈、速度阻尼、
// 收带预紧及输出斜率限制，避免理论起点跳变、满输出冲击和松带。
struct MoveAxis {
    bool active = false;
    uint32_t lastTime = 0, lastFeedback = 0;
    float lastTarget = 0, lastPosition = 0, targetSpeed = 0, measuredSpeed = 0, drive = 0, trim = 0;

    void reset() {
        active = false;
        lastTime = 0;
        lastTarget = lastPosition = targetSpeed = measuredSpeed = drive = trim = 0;
    }

    float update(uint32_t now, float target, float position, float adc, float shortest, uint32_t age = 0) {
        if (!std::isfinite(target) || !std::isfinite(position)) {
            reset();
            return 0;
        }
        if (!active) {
            active = true;
            lastTime = now;
            lastFeedback = now - age;
            lastTarget = target;
            lastPosition = position;
            targetSpeed = measuredSpeed = 0;
            drive = 0;
            trim = 0;
            return 0;
        }
        if (now - lastTime > 100U) {
            reset();
            return 0;
        }
        const uint32_t dt = now - lastTime;
        if (dt == 0) return drive;
        const float alpha = dt / (30.0f + dt);
        targetSpeed += alpha * ((target - lastTarget) * 1000.0f / dt - targetSpeed);
        // 四轴轮询，同一位置缓存只消费一次，避免中间帧把速度估成零。
        const uint32_t sample = now - age;
        const uint32_t sampleDt = sample - lastFeedback;
        if (sampleDt) {
            if (sampleDt > 100U) measuredSpeed = 0;
            else measuredSpeed += sampleDt / (30.0f + sampleDt) *
                                  ((position - lastPosition) * 1000.0f / sampleDt - measuredSpeed);
            lastFeedback = sample;
            lastPosition = position;
        }
        lastTarget = target;
        lastTime = now;

        const float goal = tensionBias(shortest, position, std::isfinite(adc) ? adc : 0.0f,
                                       calibMovePreloadBase, calibMovePreloadFar);
        trim += limit(goal - trim, -1.6f * dt, 0.6f * dt);
        const float error = target - position;
        const float pid = 200.0f * error;
        const float ff = limit(1.5f * targetSpeed + 6.0f * (targetSpeed - measuredSpeed), -150.0f, 150.0f);
        float desired = pid + ff - trim;
        // 放带仍限幅 600，收带限幅 800，避免修正或预紧时满功率对拉。
        if (desired > 0) desired = std::min(desired, 600.0f);
        desired = limit(desired, -800.0f, 1023.0f);
        const float change = 2500.0f * dt / 1000.0f;
        desired = releaseDemand(desired, error, targetSpeed, measuredSpeed, adc, position - shortest);
        drive = smoothDrive(drive, desired, error, change);
        return drive;
    }
};
}  // namespace BeltMotion
