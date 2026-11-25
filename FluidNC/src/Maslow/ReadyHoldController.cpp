// Copyright (c) 2024 Maslow CNC. All rights reserved.
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file with
// following exception: it may not be used for any reason by MakerMade or anyone with a business or personal connection to MakerMade

#include "ReadyHoldController.h"

#include "Maslow.h"

#include <algorithm>

namespace {
constexpr uint32_t kSettleWindowMs   = 100;   // Consecutive in-tolerance time that ends a settle.
constexpr double   kHoldConflictMm   = 5.0;   // Large error at the output limit.
constexpr double   kHoldConflictMs   = 1500.0;
constexpr uint32_t kTraceIntervalMs  = 250;   // 4 Hz post-handoff trace.
constexpr uint8_t  kTraceSampleCount = 12;
const char* const  kAxisLabels[ARM_COUNT] = { "TL", "TR", "BL", "BR" };
}  // namespace

void ReadyHoldController::tick(uint32_t now) {
    const uint32_t current = stampOf(now);
    (void)current;  // Time is not needed to observe a state transition.
    const int    state = Maslow.calibration.getCurrentState();
    const bool   alarm = sys.state() == State::Alarm || Maslow.error;

    if (state != READY_TO_CUT || alarm) {
        if (active_) {
            disarm(alarm ? "alarm or emergency stop" : "left READY_TO_CUT");
        }
        lastState_ = state;
        return;
    }

    // Polled replacement for Calibration's arm flag: entering READY_TO_CUT
    // starts a fresh hold.  TAKING_SLACK resets the axes (and only TL/TR
    // targets), so rebase every planner target on the measured belt length.
    if (!active_ && lastState_ != READY_TO_CUT) {
        arm(current);
    }
    lastState_ = state;
}

void ReadyHoldController::arm(uint32_t now) {
    active_                      = true;
    motionSettling_              = false;
    motionWithinTolerance_       = false;
    motionWithinToleranceSince_  = 0;
    longestMotionWithinToleranceMs_ = 0;
    holdConflict_                = false;
    holdConflictStarted_         = 0;
    failStreak_                  = 0;
    lastDisarmReason_            = nullptr;
    outsideMask_                 = 0;

    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis               = Maslow.axis[arm];
        const double position    = axis.getPosition();
        startLength_[arm]        = static_cast<float>(position);
        motionStartLength_[arm]  = position;
        readFailureBaseline_[arm] = axis.getEncoderReadFailures();
        // The hold loop must start from the physical belt length, not from a
        // stale planner target left over from the previous jog/tension cycle.
        axis.setTarget(position);
        axis.resetCalibrationHold();
        axis.resetSettleHold();
    }
    resetMotionStallTracking();
    log_info("READY_HOLD armed at READY_TO_CUT; belt targets synchronized to measured positions");
}

void ReadyHoldController::cancel() {
    // Idempotent: called by Maslow_::stopMotors() from every stop path.
    active_         = false;
    motionSettling_ = false;
    holdConflict_   = false;
    resetMotionStallTracking();
}

bool ReadyHoldController::disarm(const char* reason, bool referenceInvalid, bool mechanicalStall) {
    if (!active_) return false;

    const uint32_t now         = stampOf(0);
    const unsigned outsideMask = outsideMask_;
    if (motionSettling_) logSavedAnchorSettling("stopped", now);
    if (!referenceInvalid && !mechanicalStall) ++failStreak_;

    if (referenceInvalid) {
        log_error("READY_HOLD disarmed: " << reason << "; belt_reference_valid=0"
                  << " error_mm TL=" << Maslow.axis[_TL].getPositionError()
                  << " TR=" << Maslow.axis[_TR].getPositionError()
                  << " BL=" << Maslow.axis[_BL].getPositionError()
                  << " BR=" << Maslow.axis[_BR].getPositionError()
                  << " outside_mask=" << outsideMask
                  << "; local hold stopped only - calibration state and NVS untouched");
    } else if (mechanicalStall) {
        log_error("READY_HOLD disarmed: " << reason << "; belt_reference_valid=1"
                  << " error_mm TL=" << Maslow.axis[_TL].getPositionError()
                  << " TR=" << Maslow.axis[_TR].getPositionError()
                  << " BL=" << Maslow.axis[_BL].getPositionError()
                  << " BR=" << Maslow.axis[_BR].getPositionError()
                  << " outside_mask=" << outsideMask
                  << "; 卷轴/带路径卡死：排除机械阻挡后重新张紧；本地保位已停止");
    } else {
        log_warn("READY_HOLD disarmed: " << reason << "; belt_reference_valid=1"
                 << " error_mm TL=" << Maslow.axis[_TL].getPositionError()
                 << " TR=" << Maslow.axis[_TR].getPositionError()
                 << " BL=" << Maslow.axis[_BL].getPositionError()
                 << " BR=" << Maslow.axis[_BR].getPositionError()
                 << " outside_mask=" << outsideMask << " fail_streak=" << static_cast<unsigned>(failStreak_)
                 << "; local hold stopped only - jogging remains available");
    }

    lastDisarmReason_ = reason;
    active_           = false;
    motionSettling_   = false;
    holdConflict_     = false;
    resetMotionStallTracking();

    // Local stop only; Maslow_::stopMotors() calls back into cancel(), which is
    // idempotent and never writes calibration/NVS/system state.
    Maslow.stopMotors();
    return true;
}

bool ReadyHoldController::feedbackHealthy(uint32_t now) const {
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto&        axis     = Maslow.axis[arm];
        const double position = axis.getPosition();
        // 11/18 used getEncoderLargeSteps() as a discontinuity check.  This
        // baseline has no such counter: fresh-sample status plus the incremental
        // I2C read-failure count is the equivalent available guard.
        if (!axis.hasFreshEncoderPosition(now) || !std::isfinite(position)) return false;
        const uint32_t failures = axis.getEncoderReadFailures();
        if (failures < readFailureBaseline_[arm]) return false;
        if (failures - readFailureBaseline_[arm] >
            MaslowCalibrationStability::maxTransientEncoderReadFailures) {
            return false;
        }
    }
    return true;
}

bool ReadyHoldController::holdSettled() const {
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis = Maslow.axis[arm];
        if (!(std::fabs(axis.getPositionError()) <= MaslowCalibrationStability::maxSettleErrorMm)) return false;
    }
    return true;
}

bool ReadyHoldController::beginSettling(uint32_t now) {
    if (!active_ || Maslow.calibration.getCurrentState() != READY_TO_CUT) return false;

    const uint32_t current = stampOf(now);
    holdConflict_                    = false;
    motionSettling_                  = true;
    motionWithinTolerance_           = false;
    motionWithinToleranceSince_      = 0;
    longestMotionWithinToleranceMs_  = 0;
    outsideMask_                     = 0;
    std::fill_n(motionPeakError_, ARM_COUNT, 0.0);
    motionSettlingStarted_ = current;

    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis              = Maslow.axis[arm];
        motionStartLength_[arm] = axis.getPosition();
        startLength_[arm]       = static_cast<float>(motionStartLength_[arm]);
        // Fresh controller per attempt: a repeated jog can land on the same
        // targets, and a stale velocity estimate would corrupt the new settle.
        axis.resetSettleHold();
    }
    resetMotionStallTracking();
    return true;
}

void ReadyHoldController::resetMotionStallTracking() {
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        motionStallSince_[arm]  = 0;
        motionStallAnchor_[arm] = 0.0;
        holdSaturatedSince_[arm] = 0;
        holdSaturatedError_[arm] = 0.0;
        holdResidualSince_[arm]  = 0;
        holdResidualError_[arm]  = 0.0;
        holdResidualLogAt_[arm]  = 0;
    }
}

unsigned ReadyHoldController::detectMotionStall(uint32_t now, double fullDuty) {
    unsigned mask = 0;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis = Maslow.axis[arm];
        if (std::fabs(axis.getMotorPower()) >= fullDuty - 1.0) {
            if (motionStallSince_[arm] == 0) {
                motionStallSince_[arm]  = now == 0 ? 1 : now;   // 0 = not armed.
                motionStallAnchor_[arm] = axis.getPosition();
            } else if (now - motionStallSince_[arm] >= MaslowCalibrationStability::stallWindowMs &&
                       std::fabs(axis.getPosition() - motionStallAnchor_[arm]) <
                           MaslowCalibrationStability::stallMinMotionMm) {
                mask |= 1u << arm;
            }
        } else {
            motionStallSince_[arm] = 0;
        }
    }
    return mask;
}

void ReadyHoldController::logSavedAnchorSettling(const char* result, uint32_t now) const {
    log_info("MOTION_SETTLE result=" << result
             << " elapsed_ms=" << static_cast<unsigned>(now - motionSettlingStarted_)
             << " longest_in_tolerance_ms=" << static_cast<unsigned>(longestMotionWithinToleranceMs_)
             << " required_ms=" << kSettleWindowMs
             << " limit_mm=" << MaslowCalibrationStability::maxSettleErrorMm
             << " outside_mask=" << outsideMask_
             << " peak_error_mm TL=" << motionPeakError_[_TL] << " TR=" << motionPeakError_[_TR]
             << " BL=" << motionPeakError_[_BL] << " BR=" << motionPeakError_[_BR]
             << " pwm=" << Maslow.axis[_TL].getMotorPower() << '/' << Maslow.axis[_TR].getMotorPower() << '/'
             << Maslow.axis[_BL].getMotorPower() << '/' << Maslow.axis[_BR].getMotorPower()
             << " adc=" << Maslow.axis[_TL].getMotorCurrent() << '/' << Maslow.axis[_TR].getMotorCurrent() << '/'
             << Maslow.axis[_BL].getMotorCurrent() << '/' << Maslow.axis[_BR].getMotorCurrent()
             << " travel_mm=" << (Maslow.axis[_TL].getPosition() - motionStartLength_[_TL]) << '/'
             << (Maslow.axis[_TR].getPosition() - motionStartLength_[_TR]) << '/'
             << (Maslow.axis[_BL].getPosition() - motionStartLength_[_BL]) << '/'
             << (Maslow.axis[_BR].getPosition() - motionStartLength_[_BR]));
}

void ReadyHoldController::logStalledAxes(unsigned mask) const {
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (!(mask & (1u << arm))) continue;
        auto& axis = Maslow.axis[arm];
        log_error("MOTION_STALL axis=" << kAxisLabels[arm] << " pwm=" << axis.getMotorPower()
                  << " adc=" << axis.getMotorCurrent()
                  << " moved_mm=" << (axis.getPosition() - motionStallAnchor_[arm])
                  << " in " << MaslowCalibrationStability::stallWindowMs << "ms pos=" << axis.getPosition()
                  << " target=" << axis.getTarget()
                  << " | 满输出不转 = 卷轴叠层/脱槽/带路径卡死；本地保位已停止");
    }
}

void ReadyHoldController::logUnsettledAxes(unsigned mask) const {
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (!(mask & (1u << arm))) continue;
        auto& axis = Maslow.axis[arm];
        log_warn("MOTION_UNSETTLED axis=" << kAxisLabels[arm] << " error_mm=" << axis.getPositionError()
                 << " pwm=" << axis.getMotorPower() << " adc=" << axis.getMotorCurrent()
                 << " moved_mm=" << (axis.getPosition() - motionStartLength_[arm])
                 << " pos=" << axis.getPosition() << " target=" << axis.getTarget()
                 << " | 满输出+有电流+几乎不动=卡死；无输出/无电流=控制器没出力");
    }
}

bool ReadyHoldController::updateHold(uint32_t now) {
    if (!active_) return false;

    bool conflict = false;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto& axis = Maslow.axis[arm];
        if (!axis.recomputeCalibrationHold()) {
            disarm("hold feedback unavailable", true);
            return false;
        }
        conflict = conflict ||
            (std::fabs(axis.getPosition() - axis.getTarget()) > kHoldConflictMm &&
             std::fabs(axis.getMotorPower()) >= MaslowCalibrationHold::maxDrivePWM - 1.0);
    }

    // Bounded geometric residual tolerance.  A 1-2 mm standing offset can be
    // legitimate after Apply Tension; a growing error at the same offset is a
    // jam and must still stop the hold.  The Ready hold never unloads a belt.
    const auto tolerableResidual = [&](int arm) -> bool {
        auto&        axis  = Maslow.axis[arm];
        const double error = std::fabs(axis.getPositionError());
        const double adc   = std::fabs(axis.getMotorCurrent());
        if (!std::isfinite(error) || !std::isfinite(adc) ||
            error > MaslowCalibrationHold::holdTolerableResidualMm ||
            adc < MaslowCalibrationHold::holdTolerableCurrentMinAdc ||
            adc > MaslowCalibrationHold::holdTolerableCurrentMaxAdc) {
            holdResidualSince_[arm] = 0;
            holdResidualError_[arm] = 0.0;
            return false;
        }
        if (holdResidualSince_[arm] == 0) {
            holdResidualSince_[arm] = now == 0 ? 1 : now;
            holdResidualError_[arm] = error;
        } else {
            if (error > holdResidualError_[arm] + MaslowCalibrationHold::holdResidualDriftMm) {
                return false;
            }
            const bool elapsed = now - holdResidualSince_[arm] >=
                                 MaslowCalibrationHold::holdSaturationWindowMs;
            const bool improved = error < holdResidualError_[arm] -
                                  MaslowCalibrationHold::holdResidualDriftMm;
            if (elapsed || improved) {
                holdResidualSince_[arm] = now == 0 ? 1 : now;
                holdResidualError_[arm] = error;
            }
        }
        if (holdResidualLogAt_[arm] == 0 ||
            now - holdResidualLogAt_[arm] >= MaslowCalibrationHold::holdResidualLogIntervalMs) {
            holdResidualLogAt_[arm] = now == 0 ? 1 : now;
            log_info("HOLD_RESIDUAL_TOLERATED axis=" << kAxisLabels[arm]
                     << " err_mm=" << axis.getPositionError()
                     << " adc=" << axis.getMotorCurrent()
                     << " pwm=" << axis.getMotorPower()
                     << " | 有界几何残差，保持环不停机；重标定后应 <0.2mm");
        }
        return true;
    };

    unsigned tolerated = 0;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        if (tolerableResidual(arm)) tolerated |= 1u << arm;
    }

    const unsigned stalled = detectMotionStall(now, MaslowCalibrationHold::maxDrivePWM) & ~tolerated;
    if (stalled) {
        logStalledAxes(stalled);
        disarm("position hold stalled at output limit", false, true);
        return false;
    }

    unsigned saturated = 0;
    for (int arm = _TL; arm < ARM_COUNT; ++arm) {
        auto&        axis      = Maslow.axis[arm];
        const double duty      = std::fabs(axis.getMotorPower());
        const double error     = std::fabs(axis.getPositionError());
        const bool   nearLimit = duty >= MaslowCalibrationHold::holdProfile.driveLimitPwm *
                                           MaslowCalibrationHold::holdNearLimitFraction - 1.0;
        const bool   assistCapped =
            axis.getCalibrationHoldAssist() >= MaslowCalibrationHold::breakawayLimitPwm - 1.0;
        if (nearLimit && assistCapped && error > MaslowCalibrationHold::holdMinErrorMm) {
            if (holdSaturatedSince_[arm] == 0) {
                holdSaturatedSince_[arm] = now == 0 ? 1 : now;
                holdSaturatedError_[arm] = error;
            } else if (now - holdSaturatedSince_[arm] >= MaslowCalibrationHold::holdSaturationWindowMs &&
                       error >= holdSaturatedError_[arm] - MaslowCalibrationHold::holdProgressMm) {
                saturated |= 1u << arm;
            }
        } else {
            holdSaturatedSince_[arm] = 0;
            holdSaturatedError_[arm] = 0.0;
        }
    }
    saturated &= ~tolerated;
    if (saturated) {
        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            if (!(saturated & (1u << arm))) continue;
            auto& axis = Maslow.axis[arm];
            log_error("HOLD_STALL axis=" << kAxisLabels[arm] << " pwm=" << axis.getMotorPower()
                      << " adc=" << axis.getMotorCurrent() << " err_mm=" << axis.getPositionError()
                      << " assist=" << axis.getCalibrationHoldAssist() << " pos=" << axis.getPosition()
                      << " target=" << axis.getTarget()
                      << " | assist 饱和且误差不衰减，本地保位停止；卷轴/带路径需检查");
        }
        disarm("position hold saturated without progress", false, true);
        return false;
    }

    if (!conflict) {
        holdConflict_ = false;
    } else if (!holdConflict_) {
        holdConflict_         = true;
        holdConflictStarted_ = now;
    } else if (now - holdConflictStarted_ >= kHoldConflictMs) {
        disarm("position hold conflict at output limit");
        return false;
    }
    return true;
}

bool ReadyHoldController::maintain(uint32_t now) {
    // Re-observe state so a disarm that happened between ticks cannot leave
    // the belts driven.
    tick(now);
    if (!active_) return false;

    const uint32_t current = stampOf(now);
    if (!feedbackHealthy(current)) {
        disarm("encoder feedback lost while holding Ready position", true);
        return false;
    }

    if (motionSettling_) {
        const bool withinTolerance = holdSettled();
        if (withinTolerance && !motionWithinTolerance_) motionWithinToleranceSince_ = current;
        motionWithinTolerance_ = withinTolerance;

        for (int arm = _TL; arm < ARM_COUNT; ++arm) {
            const double error = Maslow.axis[arm].getPositionError();
            if (std::fabs(error) > std::fabs(motionPeakError_[arm])) motionPeakError_[arm] = error;
            if (!(std::fabs(error) <= MaslowCalibrationStability::maxSettleErrorMm)) {
                outsideMask_ |= 1u << arm;
            }
        }
        if (withinTolerance) {
            longestMotionWithinToleranceMs_ =
                std::max(longestMotionWithinToleranceMs_, current - motionWithinToleranceSince_);
        }

        if (withinTolerance && current - motionWithinToleranceSince_ >= kSettleWindowMs) {
            motionSettling_ = false;
            failStreak_     = 0;
            traceStart_     = current;
            traceNext_      = current + kTraceIntervalMs;
            traceSamples_   = kTraceSampleCount;
            resetMotionStallTracking();
            Maslow.saveZPos();
            Maslow.saveBeltPositions();
            logSavedAnchorSettling("settled", current);
        } else if (current - motionSettlingStarted_ >= MaslowCalibrationStability::motionSettleTimeoutMs) {
            logUnsettledAxes(outsideMask_);
            disarm("motion endpoint did not settle");
            return false;
        } else {
            if (!Maslow.recomputeSavedAnchorSettle()) {
                disarm("settle drive unavailable (stale encoder feedback)", true);
                return false;
            }
            const unsigned stalled =
                detectMotionStall(current, MaslowCalibrationHold::settleProfile.driveLimitPwm);
            if (stalled) {
                logStalledAxes(stalled);
                disarm("motion stalled at full output", false, true);
                return false;
            }
            return true;
        }
    }

    if (!updateHold(current)) return false;

    if (traceSamples_ > 0 && current >= traceNext_) {
        --traceSamples_;
        traceNext_ = current + kTraceIntervalMs;
        log_info("HOLD_TRACE ms=" << static_cast<unsigned>(current - traceStart_) << " err="
                 << Maslow.axis[_TL].getPositionError() << '/' << Maslow.axis[_TR].getPositionError() << '/'
                 << Maslow.axis[_BL].getPositionError() << '/' << Maslow.axis[_BR].getPositionError() << " pwm="
                 << Maslow.axis[_TL].getMotorPower() << '/' << Maslow.axis[_TR].getMotorPower() << '/'
                 << Maslow.axis[_BL].getMotorPower() << '/' << Maslow.axis[_BR].getMotorPower() << " assist="
                 << Maslow.axis[_TL].getCalibrationHoldAssist() << '/'
                 << Maslow.axis[_TR].getCalibrationHoldAssist() << '/'
                 << Maslow.axis[_BL].getCalibrationHoldAssist() << '/'
                 << Maslow.axis[_BR].getCalibrationHoldAssist());
    }
    return true;
}
