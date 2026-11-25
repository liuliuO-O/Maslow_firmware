// Copyright (c) 2024 Maslow CNC. All rights reserved.
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file with
// following exception: it may not be used for any reason by MakerMade or anyone with a business or personal connection to MakerMade

#pragma once

#include <Arduino.h>
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "CalibrationHoldController.h"
#include "CalibrationStabilityWindow.h"
#include "MaslowEnums.h"

/**
 * Independent READY_TO_CUT settle / idle position hold.
 *
 * The proven 11/18 behaviour lived inside Calibration.cpp's
 * ApplyTensionRecoveryState.  This module owns a private copy of the motion
 * pieces (settle window, stall/saturation/residual guards, hold trace) and
 * never writes calibration state, NVS, system state, homing flags or slack flags.
 * It only reads Calibration::getCurrentState() through the Maslow singleton.
 *
 * Arming is a state transition observed by tick(): entering READY_TO_CUT arms,
 * leaving it (or an alarm) disarms.  On any detected fault this module only
 * disarms locally and stops the motors; it never voids the belt reference.
 */
class ReadyHoldController {
public:
    /** Observe calibration/system state; arms on entry to READY_TO_CUT. */
    void tick(uint32_t now = 0);

    /** Start the post-jog settle to the final planned belt lengths. */
    bool beginSettling(uint32_t now = 0);

    /** Advance settle or idle hold. Returns false when the hold is not driving. */
    bool maintain(uint32_t now = 0);

    /** Local disarm used by Maslow_::stopMotors(); never touches calibration. */
    void cancel();

    bool isArmed() const { return active_; }
    bool isSettling() const { return active_ && motionSettling_; }
    const char* lastDisarmReason() const { return lastDisarmReason_; }
    uint8_t failStreak() const { return failStreak_; }

private:
    void arm(uint32_t now);
    bool disarm(const char* reason, bool referenceInvalid = false, bool mechanicalStall = false);

    bool feedbackHealthy(uint32_t now) const;
    bool holdSettled() const;
    bool updateHold(uint32_t now);
    unsigned detectMotionStall(uint32_t now, double fullDuty);
    void resetMotionStallTracking();

    void logSavedAnchorSettling(const char* result, uint32_t now) const;
    void logStalledAxes(unsigned mask) const;
    void logUnsettledAxes(unsigned mask) const;

    static uint32_t stampOf(uint32_t now) { return now == 0 ? static_cast<uint32_t>(millis()) : now; }

    // Arm / diagnostics state (private copy of the 11/18 recovery fields).
    bool     active_                = false;
    bool     motionSettling_        = false;
    bool     motionWithinTolerance_ = false;
    uint32_t motionSettlingStarted_ = 0;
    uint32_t motionWithinToleranceSince_ = 0;
    uint32_t longestMotionWithinToleranceMs_ = 0;
    double   motionPeakError_[ARM_COUNT]     = {};
    double   motionStartLength_[ARM_COUNT]   = {};
    double   startLength_[ARM_COUNT]         = {};
    uint32_t readFailureBaseline_[ARM_COUNT] = {};
    unsigned outsideMask_                    = 0;

    // Full-output / no-travel jam guard.
    uint32_t motionStallSince_[ARM_COUNT]  = {};
    double   motionStallAnchor_[ARM_COUNT] = {};

    // Ready-hold saturation without progress, and bounded residual tolerance.
    uint32_t holdSaturatedSince_[ARM_COUNT] = {};
    double   holdSaturatedError_[ARM_COUNT] = {};
    uint32_t holdResidualSince_[ARM_COUNT]  = {};
    double   holdResidualError_[ARM_COUNT]  = {};
    uint32_t holdResidualLogAt_[ARM_COUNT]  = {};

    bool     holdConflict_         = false;
    uint32_t holdConflictStarted_  = 0;

    // Local diagnostic-only counters; they never invalidate a belt reference.
    uint8_t     failStreak_   = 0;
    uint32_t    traceStart_   = 0;
    uint32_t    traceNext_    = 0;
    uint8_t     traceSamples_ = 0;
    int         lastState_    = UNKNOWN;
    const char* lastDisarmReason_ = nullptr;
};
