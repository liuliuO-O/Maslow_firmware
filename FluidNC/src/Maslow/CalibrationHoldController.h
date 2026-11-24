#pragma once
#include <cmath>
#include <algorithm>
#include <cstdint>

// Fixed-reference position hold. Motion uses the separate position controller.
namespace MaslowCalibrationHold {
constexpr double proportionalGain = 300.0;
constexpr double velocityDamping = 8.0;          // PWM / (mm/s), derivative on measurement.
constexpr double velocityFilterSeconds = 0.020;
// Effective bridge duty, after compensation.  Preload may legally reach 1023 to
// establish the reference tension, so a 600 cap left the hold loop unable to
// maintain what preload had just built: on 2026-11-13 16:2x the four belts hit
// 762 ADC at 640/724/630/452 PWM, and TR (724) plus TL (640) were already over
// 600 before sampling began.  The hold saturated at 599, which is also the
// sampling gate, so every 750 ms window reset and 12 s elapsed with only 3
// snapshots.  Positions never moved (position_error_mask=0, span <0.02 mm), so
// this is an authority mismatch, not a mechanical stall.  800 clears the worst
// measured axis with margin while staying under the 900-923 ADC current seen
// during real tightening.
constexpr double maxDrivePWM = 800.0;
constexpr double maxSlewPWMPerSecond = 2500.0;
constexpr uint32_t maxFeedbackGapMs = 100;

// A pure proportional position hold settles at drive = kp * error, so an axis
// that needs a large standing duty (the belt with the most friction or stretch)
// parks at a permanent offset: measured 0.58/0.61/0.89/1.15 mm against
// 236/245/323/395 PWM on 2026-11-13 wp=1, which is exactly the P curve.  With
// no integral action the loop never closes that offset, and BR crossed the 1 mm
// sampling gate.  The fix is a bounded breakaway assist: while an axis is off
// target and NOT moving, ramp extra duty until it breaks static friction, then
// release it as soon as motion appears so the P+D loop can settle normally.
// The assist is capped, so a genuinely jammed belt saturates the cap and the
// stuck timer reports it instead of silently burning current forever.
constexpr double breakawayErrorMm = 0.25;          // only for a real position error
constexpr double breakawaySpeedMmPerSecond = 0.15;  // "not moving" threshold
constexpr double breakawayRampPwmPerSecond = 400.0;
constexpr double breakawayLimitPwm = 380.0;
constexpr double breakawayDecayPwmPerSecond = 1200.0;
constexpr double breakawayJamErrorMm = 1.0;       // still outside the sampling gate
constexpr uint32_t breakawayStuckLimitMs = 2000;  // at the cap this long = jam

// 2026-11-17 HOLD_TRACE field evidence: TL/TR errors frozen at 0.894/1.251 mm,
// assist ramped to its 380 cap on all four belts, duty -676/-775 PWM and NOT
// decaying.  That is saturation with no progress, but the duty never reaches
// maxDrivePWM=800, so the existing output-limit jam guard stays silent until a
// jog pushes the same belts to 1023 and alarms.  Detect it here instead: a
// near-limit command with the assist saturated and an error that does not
// shrink over a bounded window.  Gated by savedAnchorHoldActive so preload and
// sampling (where holding against friction is legal) are untouched.
constexpr double   holdNearLimitFraction = 0.80;   // 640 of 800 PWM
constexpr double   holdMinErrorMm        = 0.60;   // > 2x the assist band
constexpr double   holdProgressMm        = 0.15;   // less shrink than this = stuck
constexpr uint32_t holdSaturationWindowMs = 1200;

// 2026-11-17 现场：张紧按用户配置 limit_mm=5mm 放行，RESTORE fit 反算后机器
// 固有几何残差约 x +2mm / y +0.5mm，单带误差恒定 1.2~1.7mm，assist 爬到 380
// 封顶、PWM 到 -800、电流 840~1129 ADC。这是有界的几何/高张力对抗，保持环
// 不得据此停机；重标定后残差应 <0.2mm，届时这些常量只会降低误保护概率。
// 2mm 刻意小于张紧 limit 5mm：放宽到 5mm 会把真卡死也吞掉。
constexpr double   holdTolerableResidualMm      = 2.0;    // 固有残差上限，非标定放行限
constexpr double   holdTolerableCurrentMinAdc   = 700.0;  // 现场最小 840ADC，留 140 裕量；更低视为无出力
constexpr double   holdTolerableCurrentMaxAdc   = 1250.0; // 现场最大 1129ADC，堵转样本 1300+ADC，留 50 裕量
constexpr double   holdResidualDriftMm          = 0.30;   // 一个观察窗内允许的误差游走，超出即发散
constexpr uint32_t holdResidualLogIntervalMs    = 5000;   // 容忍日志节流，每轴 5s 一行
// A detected jam stops the machine; it must NOT unload a held belt (that slid
// the sled +/-5..8 mm in the field).  No unload duration/retry constants here.

// One loop, two jobs: the low-duty Ready hold and the post-jog settle.  They
// differ only in how much authority each may use, so the differences live in a
// profile instead of in a second copy of this controller.
struct Profile {
    double   assistLimitPwm    = breakawayLimitPwm;
    double   driveLimitPwm     = maxDrivePWM;
    double   jamErrorMm        = breakawayJamErrorMm;
    double   rampPwmPerSecond  = breakawayRampPwmPerSecond;
    double   decayPwmPerSecond = breakawayDecayPwmPerSecond;
    // Release the assist as soon as the belt is moving.  The hold profile must
    // NOT do this (decaying while moving made the axis creep one sample at a
    // time, see below), but the settle profile must: a multi-millimetre residual
    // traversed on a saturated drive plus a standing assist overshoots, and the
    // settle only needs the assist long enough to break static friction.
    bool     releaseOnMotion   = false;
    bool     movingReference   = false;  // Keep filter and slew history across trajectory samples.
    // Loop gains are per-profile: the fixed-reference 300 PWM/mm setting
    // saturated the old 800 PWM cap at only 2.67 mm of error, which on the moving
    // bootstrap trajectory produced a +/-800 PWM bang-bang limit cycle.  Other
    // profiles keep the historical gains through these defaults.
    double   kp                = proportionalGain;
    double   kd                = velocityDamping;
};

// Fixed-reference sampling used by the November 10 horizontal bootstrap build.
constexpr Profile bootstrapSampleProfile{0.0, 600.0};
constexpr Profile bootstrapTravelProfile = [] {
    Profile p = bootstrapSampleProfile;
    // The 2026-11-23 point-7 run held 800 PWM for 21 trace samples and ended at
    // 1137 ADC while the transfer was already within the loose calibration
    // tolerance.  Bound travel effort below the preload hold cap; sampling still
    // uses its separate full-tension profile.
    p.driveLimitPwm = 700.0;
    p.movingReference = true;
    // 2026-11-20 wp=9 field log: with kp=300 an error of only 2.67 mm saturates
    // the old 800 PWM cap, and the measured belt oscillated +/-20..30 mm with a
    // period near one second while the planner target was frozen by the pace
    // gate.  Halve-and-then-some the stiffness and double the measured-speed
    // damping for moving-reference travel only.  Fixed-reference hold, settle
    // and Ready motion keep kp=300/kd=8 through Profile defaults.
    p.kp = 80.0;
    p.kd = 16.0;
    return p;
}();
constexpr Profile holdProfile{};
// Settle profile.  2026-11-17 11:15 field session A: the post-jog settle ran
// the pure-P motion controller (P 300, I 0, D 0, no assist, 1023 cap) and BL
// parked at 3.398 mm with longest_in_tolerance_ms=0 for the whole 4 s window -
// it never once entered the 2.5 mm gate, i.e. zero progress.  The same session's
// HOLD_TRACE proved the breakaway assist pulls BL 1.239 -> 0.659 mm.  So the
// settle gets the hold's assist, but with the full 1023 bridge range and with
// the assist released the moment the belt breaks away.
constexpr Profile settleProfile{maxDrivePWM, 1023.0, breakawayJamErrorMm,
                                breakawayRampPwmPerSecond, breakawayDecayPwmPerSecond, true};

class Controller {
public:
    void reset() { initialized = false; drive = speed = assist = 0; stuckMs_ = 0; }
    bool active() const { return initialized; }
    double output() const { return drive; }
    double velocity() const { return speed; }
    double assistOutput() const { return assist; }
    // Milliseconds spent at the assist cap without moving: a jam, not friction.
    uint32_t stuckMs() const { return stuckMs_; }
    bool atLimit() const { return std::fabs(drive) >= driveLimit - 1.0; }

    // Fade the old 75-PWM static-friction boost through zero. This is odd and
    // continuous, unlike adding +/-75 for arbitrarily small signed commands.
    // The boost is switchable because 2026-11-17 13:35 (real machine, after
    // 114fc7a) reported whole-machine vibration: near zero effort the boost
    // multiplies the effective gain by ~1.5x, which is a classic limit-cycle
    // source, and the field needs to isolate it without a rebuild.  Callers that
    // do not pass `boost` keep the historical +75 term bit for bit.
    static double driveForEffort(double effort, double limit = maxDrivePWM, bool boost = true) {
        const double boostPwm = clamp(effort / 150.0, -1.0, 1.0) * 75.0;
        return clamp(effort * (948.0 / 1023.0) + (boost ? boostPwm : 0.0), -limit, limit);
    }
    bool update(uint32_t now, double position, double target) {
        return update(now, position, target, holdProfile);
    }
    bool update(uint32_t now, double position, double target, const Profile& profile) {
        if (!std::isfinite(position) || !std::isfinite(target)) { reset(); return false; }
        if (!initialized || (!profile.movingReference && target != reference)) {
            initialized = true;
            reference = target;
            lastPosition = position;
            lastTime = now;
            drive = speed = assist = 0;
            stuckMs_ = 0;
            driveLimit = profile.driveLimitPwm;
            return true;
        }
        const uint32_t elapsed = now - lastTime;
        if (elapsed == 0) return true;
        if (elapsed > maxFeedbackGapMs) { reset(); return false; }
        const double seconds = elapsed / 1000.0;
        const double measuredSpeed = (position - lastPosition) / seconds;
        const double alpha = seconds / (velocityFilterSeconds + seconds);
        speed += alpha * (measuredSpeed - speed);
        const double error = target - position;
        // Off target and stationary: ramp the breakaway assist.  Any real motion
        // (or getting back inside the error band) releases it immediately, so it
        // cannot keep pushing after the belt has started to move.
        const bool stuck = std::fabs(error) > breakawayErrorMm
                        && std::fabs(speed) < breakawaySpeedMmPerSecond;
        if (stuck) {
            assist = std::min(assist + profile.rampPwmPerSecond * seconds, profile.assistLimitPwm);
        } else if (std::fabs(error) <= breakawayErrorMm || profile.releaseOnMotion) {
            // Back inside the window, or (settle profile) the belt has broken
            // away: release the extra force so the P+D loop owns the hold again
            // and no standing push remains.
            assist = std::max(assist - profile.decayPwmPerSecond * seconds, 0.0);
        }
        // Otherwise the belt is moving but still outside the window: hold the
        // assist.  Decaying it here made the axis creep one sample at a time,
        // because every small step looked like "motion" and cancelled the ramp.
        // Only a belt that is still outside the 1 mm sampling gate counts as
        // jammed: resting at the edge of the assist band is a normal hold.
        const bool jammed = std::fabs(error) > profile.jamErrorMm
                        && std::fabs(speed) < breakawaySpeedMmPerSecond;
        // With no breakaway assist, only time at the actual drive limit counts.
        const bool saturated = profile.assistLimitPwm > 0.0 ? assist >= profile.assistLimitPwm - 1.0 : atLimit();
        stuckMs_ = (jammed && saturated) ? stuckMs_ + elapsed : 0;
        const double direction = error < 0.0 ? -1.0 : 1.0;
        const double effort = profile.kp * error - profile.kd * speed + direction * assist;
        const double desired = driveForEffort(effort, profile.driveLimitPwm);
        const double change = maxSlewPWMPerSecond * seconds;
        drive = clamp(desired, drive - change, drive + change);
        lastPosition = position;
        lastTime = now;
        return true;
    }
private:
    static double clamp(double x, double low, double high) { return x < low ? low : x > high ? high : x; }
    bool initialized = false;
    uint32_t lastTime = 0;
    uint32_t stuckMs_ = 0;
    double lastPosition = 0, reference = 0, drive = 0, speed = 0, assist = 0;
    double driveLimit = maxDrivePWM;  // authority of the profile currently in use
};
} // namespace MaslowCalibrationHold
