// Copyright (c) 2024 Maslow CNC. All rights reserved.
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file with
// following exception: it may not be used for any reason by MakerMade or anyone with a business or personal connection to MakerMade

#ifndef MotorUnit_h
#define MotorUnit_h

#include "Arduino.h"
#include "Wire.h"
#include "AS5600.h"
#include "CalibrationHoldController.h"
#include <cmath>
#include <cstdlib>
#include <cstring>

/*!
 * Runtime tuning for the motion (jog/cut) position loop, $MTUNE.
 *
 * The defaults reproduce the historical loop exactly: kp=300 with MiniPID's
 * P-only path, no damping, no deadband, no slew limit and the +75 static-friction
 * boost enabled.  While every field is at its default,
 * MotorUnit::recomputeMotionPID() executes the original computation verbatim, so
 * flashing this firmware and never sending $MTUNE behaves identically to the
 * previous build (see test_motion_tune.py).  Nothing here is persisted: a reboot
 * returns to these defaults.
 */
struct MotionTune {
    double kp = 300.0;
    double kd = 0.0;    // PWM per mm/s, damping on the measured belt speed
    double deadbandMm = 0.0;
    double slewPwmPerSecond = 0.0;  // 0 = unlimited
    // Reserved feed-forward gain (PWM per mm/s of commanded belt speed).  Off by
    // default: the 2026-11-17 field report has to be measured with $MTRACE before
    // lag compensation is worth enabling, so this only exists as a knob.
    double kff = 0.0;
    bool boost = true;

    bool isDefault() const {
        return kp == 300.0 && kd == 0.0 && deadbandMm == 0.0 && slewPwmPerSecond == 0.0 && kff == 0.0 && boost;
    }
};

extern MotionTune motionTune;

// Why a $MTUNE value string was rejected.  Parsing lives here, not in the
// command handler, so the "validate everything, then apply everything" rule is
// testable on the host (see test_motion_tune.py) instead of only on the machine.
enum class MotionTuneParse : uint8_t {
    Ok,
    BadFormat,
    KpRange,
    KdRange,
    DeadbandRange,
    SlewRange,
    KffRange,
};

// Parses "$MTUNE=<kp>,<kd>,<deadband>,<slew>[,<kff>]", "boost,<0|1>" or "default".
// `target` is only written when the result is Ok, so a rejected value can never
// leave the loop half-tuned.
inline MotionTuneParse parseMotionTune(const char* value, MotionTune& target) {
    if (!value || !*value) return MotionTuneParse::BadFormat;

    char buffer[64];
    const size_t length = strlen(value);
    if (length == 0 || length >= sizeof(buffer)) return MotionTuneParse::BadFormat;
    memcpy(buffer, value, length + 1);

    if (strcmp(buffer, "default") == 0) {
        target = MotionTune{};
        return MotionTuneParse::Ok;
    }

    char* tokens[6] = {};
    int   count     = 0;
    char* cursor    = buffer;
    while (cursor && count < 6) {
        tokens[count++] = cursor;
        char* comma     = strchr(cursor, ',');
        if (comma) {
            *comma = '\0';
            cursor = comma + 1;
        } else {
            cursor = nullptr;
        }
    }
    if (cursor) return MotionTuneParse::BadFormat;  // more than 6 fields

    const auto number = [](const char* text, double& out) {
        if (!text || !*text) return false;
        char*        endptr = nullptr;
        const double parsed = strtod(text, &endptr);
        if (endptr == text || !endptr || *endptr != '\0' || !std::isfinite(parsed)) return false;
        out = parsed;
        return true;
    };

    if (strcmp(tokens[0], "boost") == 0) {
        if (count != 2) return MotionTuneParse::BadFormat;
        if (strcmp(tokens[1], "0") == 0) {
            target.boost = false;
            return MotionTuneParse::Ok;
        }
        if (strcmp(tokens[1], "1") == 0) {
            target.boost = true;
            return MotionTuneParse::Ok;
        }
        return MotionTuneParse::BadFormat;
    }

    if (count != 4 && count != 5) return MotionTuneParse::BadFormat;

    double kp = target.kp, kd = target.kd, deadband = target.deadbandMm, slew = target.slewPwmPerSecond,
           kff = target.kff;
    if (!number(tokens[0], kp) || !number(tokens[1], kd) || !number(tokens[2], deadband) || !number(tokens[3], slew)
        || (count == 5 && !number(tokens[4], kff))) {
        return MotionTuneParse::BadFormat;
    }
    // kp >= 20: a zero or near-zero gain produces no motor force at all while the
    // axis keeps reporting a position error, i.e. "the jog does nothing and says
    // nothing".  Anything that means "stop driving" is $ESTOP / $MDI, not a gain.
    // 2026-11-17 team-lead review of ce082d5.
    if (kp < 20.0 || kp > 1000.0) return MotionTuneParse::KpRange;
    if (kd < 0.0 || kd > 200.0) return MotionTuneParse::KdRange;
    if (deadband < 0.0 || deadband > 2.0) return MotionTuneParse::DeadbandRange;
    if (slew < 0.0 || slew > 20000.0) return MotionTuneParse::SlewRange;
    if (kff < 0.0 || kff > 2000.0) return MotionTuneParse::KffRange;

    target.kp               = kp;
    target.kd               = kd;
    target.deadbandMm       = deadband;
    target.slewPwmPerSecond = slew;
    target.kff              = kff;
    return MotionTuneParse::Ok;
}
#include "MiniPID.h"  //https://github.com/tekdemo/MiniPID
#include "DCMotor.h"
#include "memory"
#include "SparkFun_I2C_Mux_Arduino_Library.h"

class MotorUnit {
public:
    // Result of the most recent pull_tight() attempt.  Tightening used to be a
    // single bool, so a jam and a successful pull were indistinguishable and the
    // caller kept requesting more force.
    enum TightOutcome : uint8_t {
        TIGHT_PULLING = 0,  // still taking up slack
        TIGHT_OK,           // reached the tension threshold
        TIGHT_STALLED,      // belt does not move while carrying load
        TIGHT_NO_DRIVE      // commanded force produces no current at all
    };

    void     begin(int forwardPin, int backwardPin, int readbackPin, int encoderAddress, int channel1, int channel2,
                   bool reverseEncoder = false);
    void     zero();
    void     setTarget(double newTarget);
    double   getTarget();
    double   getPosition();
    void     setPosition(double position);  // Set encoder position from saved value
    uint16_t getRawEncoderAngle();          // Get current raw encoder angle (0-4095)
    // Set belt geometry used for encoder counts <-> mm conversion.
    void     setEncoderGeometry(double beltToothSpacing, double encoderTeeth);
    // Returns the configured belt movement in mm per full encoder revolution.
    double   getMmPerRevolution() const;
    double   getCurrent();
    double   getPositionError();
    void     stop();
    void     driveIn(int pwm);
    bool     updateEncoderPosition();
    uint32_t getEncoderReadFailures() const { return encoderReadFailures; }
    // Lifetime counter; observing it does not filter or modify cumulative position.
    uint32_t getEncoderLargeSteps() const { return encoderLargeSteps; }
    bool hasFreshEncoderFeedback(uint32_t now) const {
        return encoderSampleSequence != 0 && now - encoderSampleMillis <= MaslowCalibrationHold::maxFeedbackGapMs;
    }
    double   recomputePID();
    bool     recomputeMotionPID();
    bool     recomputeCalibrationHold(const MaslowCalibrationHold::Profile& profile = MaslowCalibrationHold::holdProfile);
    // Post-jog settle to the final planned belt lengths.  Uses the breakaway
    // assist with the full bridge range instead of the pure-P motion loop, so a
    // millimetre-scale static-friction residual still has authority to move.
    bool     recomputeSettlePID();
    void     resetSettleHold();
    double   getSettleAssist() const { return settleHold.assistOutput(); }
    // Belt speed measured between two consecutive encoder samples (mm/s).
    // MotorUnit::update()'s beltSpeed is a 50 ms average, which is far too coarse
    // to see a limit cycle in MOTION_TRACE; this one is per sample.
    double   getMotionVelocity() const { return motionVelocity; }
    double   getCalibrationHoldVelocity() const { return calibrationHold.velocity(); }
    // ms the hold loop has spent at the breakaway assist cap without moving.
    // Non-zero for ~2 s means the belt cannot follow even at full hold authority
    // (jam / over-tension), which is a different fault from a slow settle.
    uint32_t getCalibrationHoldStuckMs() const { return calibrationHold.stuckMs(); }
    double   getCalibrationHoldAssist() const { return calibrationHold.assistOutput(); }
    void     decompressBelt();
    void     driveOut(int speed);  // Drive motor outward at specified PWM speed (0-1023)
    bool     comply();
    bool     retract();
    bool     extend(double targetLength);
    bool     pull_tight(int currentThreshold, bool holdAfterTight = true, uint16_t takeUpRampMs = 0, bool confirmTension = false);
    // Latching diagnostics for the tensioning path.  A latched fault suppresses
    // all further pull_tight output until reset()/stop(), so a jam cannot turn
    // into a sustained full-duty command that trips the driver protection.
    TightOutcome tightOutcome() const { return tightOutcome_; }
    bool         tightFault() const { return tightOutcome_ == TIGHT_STALLED || tightOutcome_ == TIGHT_NO_DRIVE; }
    bool     motor_test();
    void     fullOut();
    void     fullIn();
    bool     test();
    void     reset();     //resetting variables here, because of non-blocking, maybe there's a better way to do this
    void     resetPID();  // Reset PID state (clears integral accumulator) to prevent I-term residual motion after stop

    double getMotorCurrent();  //averaged value of the last 10 measurements
    double getBeltSpeed();
    double getMotorPower();
    void   update();
    bool   onTarget(double precision);

    // 2026-11-17 field session: a belt pinned at 1110+ ADC with no travel came
    // back to life after $X + a fresh jog.  $X only clears the error latch; the
    // real recovery was the duty restarting from zero, i.e. "ease off, then
    // pull again" broke the static-friction bite.  These three calls reproduce
    // that sequence without touching `setpoint` or the encoder count, so the
    // planner target and the belt reference stay valid and the current G-code
    // block simply carries on after the rest.
    //   beginStallUnload(): equal-low bridge outputs, current decays to ~0.
    //   finishStallUnload(): hand drive back with a short duty ramp.
    void     beginStallUnload(uint32_t now, uint32_t durationMs);
    bool     stallUnloadActive(uint32_t now) const { return static_cast<int32_t>(unloadUntilMs - now) > 0; }
    void     finishStallUnload(uint32_t now, uint32_t rampMs = defaultStallRampMs);
    static constexpr uint32_t defaultStallRampMs = 140;
    // Lifetime count of latched "commanded but no current and no motion" events.
    // Diagnostic only: never alters motor output or calibration state.
    uint32_t getDriveLossEvents() const { return driveLossEvents; }
    bool     isDriveLossActive() const { return driveLossActive; }

private:
    MaslowCalibrationHold::Controller calibrationHold;
    MaslowCalibrationHold::Controller settleHold;
    uint32_t encoderSampleSequence = 0;
    uint32_t encoderSampleMillis = 0;
    uint32_t calibrationHoldSequence = 0;
    uint32_t settleHoldSequence = 0;
    uint32_t motionPIDSequence = 0;
    // One-sample-back history for the $MTUNE damping / feed-forward terms.
    // Recorded on every sample so the tuned and default paths see the same data;
    // neither term is used while motionTune is at its defaults.
    bool     motionSampleValid = false;
    uint32_t motionSampleMillis = 0;
    double   motionSamplePosition = 0;
    double   motionSampleSetpoint = 0;
    double   motionVelocity = 0;  // mm/s, filtered from the position difference
    double   motionSetpointVelocity = 0;  // mm/s, commanded belt speed (feed-forward)
    uint32_t encoderLargeSteps = 0;
    uint32_t encoderReadFailures = 0;  // Cumulative since boot, including mux selection failures.
    bool     encoderDiagnosticInitialized = false;
    int32_t  encoderDiagnosticLastCounts = 0;
    unsigned long encoderDiagnosticLastTime = 0;
    unsigned long encoderDiagnosticLastPrintTime = 0;
    uint32_t encoderDiagnosticSuppressed = 0;
    int     _encoderAddress;
    AS5600  encoder;
    MiniPID positionPID;  //These are the P,I,D values for the servo motors
    DCMotor motor;
    double  setpoint                           = 0.0;
    double  _mmPerRevolution                   = 43.975;  //If the amount of belt extended is too long, this number needs to be bigger
    int     _stallThreshold                    = 25;      //The number of times in a row needed to trigger a warning
    int     _stallCurrent                      = 27;      //The current threshold needed to count
    int     _stallCount                        = 0;
    int     _numPosErrors                      = 0;  //Keeps track of the number of position errors in a row to detect a stall
    double  _lastPosition                      = 0.0;
    double  _commandPWM                        = 0;  //The last PWM duty cycle sent to the motor
    // Bounded stall-recovery window (see beginStallUnload above).  All times in
    // millis(); wrap-safe comparisons are used at every read site.
    uint32_t unloadUntilMs = 0, rampStartMs = 0, rampUntilMs = 0;

    double  mostRecentCumulativeEncoderReading = 0;
    double  encoderReadFailurePrintTime        = millis();
    //unsigned long lastCallGetPos = millis();

    //variables to keep track of the motor current and belt speed
    double        beltSpeed             = 0;
    unsigned long beltSpeedTimer        = millis();
    double        beltSpeedLastPosition = 0;
    double        motorCurrentBuffer[10];
    unsigned long motorCurrentTimer = millis();

    //These are used when retracting the belts for storage
    int      absoluteCurrentThreshold = 1300;
    int      incrementalThreshold     = 125;
    int      incrementalThresholdHits = 0;
    float    alpha                    = .2;
    uint16_t retract_speed            = 0;
    float    retract_baseline         = 700;

    // Tensioning outcome latch and stall guard state (see pull_tight()).
    TightOutcome tightOutcome_  = TIGHT_PULLING;
    uint16_t     tightHoldPwm   = 0;  // duty held after TIGHT_OK, never re-ramped
    unsigned long stallCheckMs  = 0;
    double        stallCheckPos = 0;
    uint32_t      stallMs       = 0;
    unsigned long tensionConfirmStartedMs = 0;
    double        tensionConfirmPosition = 0;
    static constexpr uint16_t stallMinPwm      = 1000;  // only judge a jam near full duty
    static constexpr double   stallMinMotionMm = 0.4;  // movement that proves the belt is still travelling
    static constexpr uint32_t stallWindowMs    = 600;  // frozen at full duty this long => jam, not tension
    static constexpr uint16_t tightHoldPwmCap  = 700;  // hold force cap after TIGHT_OK

    //comply variables
    unsigned long lastCallToComply  = millis();
    unsigned long takeUpStartedMs = 0;
    unsigned long lastCallToRetract = millis();
    double        lastPosition      = getPosition();
    double        amtToMove         = 0.1;

    int beltSpeedCounter = 0;

    // Drive-loss capture state (DRV8873 protection / supply dropout signature:
    // PWM commanded, current reads ~0, belt does not move).  Latches the event
    // and logs a snapshot so the failure can be inspected BEFORE any power
    // swap clears the driver fault.  No control authority.
    unsigned long driveLossCheckMs  = 0;
    unsigned long driveLossRunMs    = 0;
    double        driveLossLastPos  = 0;
    uint32_t      driveLossEvents   = 0;
    bool          driveLossActive   = false;
    bool          driveLossPosInit  = false;
    // Short rolling history (100 ms per entry) dumped when drive_loss latches,
    // so the next occurrence shows whether current fell abruptly or decayed.
    struct DriveSample {
        int16_t  pwm;
        uint16_t cur;
    };
    static constexpr int driveHistLen = 12;  // 1.2 s
    DriveSample driveHist[driveHistLen] = {};
    int         driveHistPos            = 0;
    int         driveHistFill           = 0;
    double      driveLossIdleCurrent    = -1.0;  // last average current seen with |pwm| < 50
};

#endif
