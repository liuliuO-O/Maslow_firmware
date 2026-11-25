// Copyright (c) 2024 Maslow CNC. All rights reserved.
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file with
// following exception: it may not be used for any reason by MakerMade or anyone with a business or personal connection to MakerMade

#ifndef MotorUnit_h
#define MotorUnit_h

#include "Arduino.h"
#include "Wire.h"
#include "AS5600.h"
#include "CalibrationHoldController.h"
#include "MiniPID.h"  //https://github.com/tekdemo/MiniPID
#include "DCMotor.h"
#include "memory"
#include "SparkFun_I2C_Mux_Arduino_Library.h"

// Ready-only motion tuning. The defaults keep the base control law identical to
// the legacy pure-P loop (kp=300, no deadband, no slew limit). Breakaway assist
// and stall self-recovery are independent safety mechanisms layered on top and
// are active only in READY_TO_CUT; nothing in this struct is used by calibration.
struct ReadyMotionTune {
    double kp                  = 300.0;  // Base PWM per mm of belt error.
    double deadbandMm          = 0.0;    // 0 = chase every encoder count, as before.
    double slewPwmPerSecond    = 0.0;    // 0 = unlimited duty change.
    double breakawayErrorMm    = 0.30;   // Error above static friction threshold.
    double breakawayKpScale    = 1.60;   // Extra gain while breaking static friction.
    double stallPwm            = 950.0;  // Duty considered "full output".
    double stallWindowMs       = 600.0;  // Full output with no motion before unload.
    double stallMotionMm       = 0.40;   // Displacement that clears a stall window.
    int    maxRecoveryAttempts = 2;      // Unload/ramp retries per window.
    unsigned long recoveryWindowMs = 2800;  // Total bounded recovery window.

    bool isDefault() const {
        return kp == 300.0 && deadbandMm == 0.0 && slewPwmPerSecond == 0.0 && breakawayErrorMm == 0.30 &&
               breakawayKpScale == 1.60 && stallPwm == 950.0 && stallWindowMs == 600.0 && stallMotionMm == 0.40 &&
               maxRecoveryAttempts == 2 && recoveryWindowMs == 2800;
    }
};

class MotorUnit {
public:
    void     begin(int backwardPin, int forwardPin, int readbackPin, int encoderAddress, int channel1, int channel2,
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
    bool     updateEncoderPosition();
    uint32_t getEncoderReadFailures() const { return encoderReadFailures; }
    bool hasFreshEncoderPosition(unsigned long now) const {
        return encoderDiagnosticInitialized && (now - encoderDiagnosticLastTime) <= 100;
    }
    // Independent READY_TO_CUT hold/settle loops. They use their own
    // controllers and are never entered from the calibration path.
    void     resetCalibrationHold() { calibrationHoldSequence = 0; calibrationHold.reset(); }
    bool     recomputeCalibrationHold(const MaslowCalibrationHold::Profile& profile = MaslowCalibrationHold::holdProfile);
    bool     recomputeSettlePID();
    void     resetSettleHold() { settleHoldSequence = 0; settleHold.reset(); }
    double   getCalibrationHoldVelocity() const { return calibrationHold.velocity(); }
    double   getCalibrationHoldAssist() const { return calibrationHold.assistOutput(); }
    double   recomputePID();
    // --- READY_TO_CUT-only motion loop (restored 11/18 breakaway + recovery) ---
    bool     recomputeReadyPID();
    void     beginReadyUnload(unsigned long now, unsigned long durationMs = 60);
    void     finishReadyUnload(unsigned long now, unsigned long rampMs = 140);
    bool     readyUnloadActive(unsigned long now) const;
    void     decompressBelt();
    void     driveOut(int speed);  // Drive motor outward at specified PWM speed (0-1023)
    bool     comply();
    bool     retract();
    bool     extend(double targetLength);
    bool     pull_tight(int currentThreshold);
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

private:
    // Fixed-reference hold and post-jog settle controllers. Separate from
    // positionPID/readyPositionPID so neither calibration nor Ready motion is
    // perturbed by the idle hold.
    MaslowCalibrationHold::Controller calibrationHold;
    MaslowCalibrationHold::Controller settleHold;
    uint32_t calibrationHoldSequence = 0;
    uint32_t settleHoldSequence = 0;

    uint32_t encoderReadFailures = 0;  // Cumulative since boot, including mux selection failures.
    bool     encoderDiagnosticInitialized = false;
    int32_t  encoderDiagnosticLastCounts = 0;
    unsigned long encoderDiagnosticLastTime = 0;
    unsigned long encoderDiagnosticLastPrintTime = 0;
    uint32_t encoderDiagnosticSuppressed = 0;
    int     _encoderAddress;
    AS5600  encoder;
    MiniPID positionPID;  //These are the P,I,D values for the servo motors (shared with calibration - DO NOT TOUCH)
    DCMotor motor;

    // Ready-only position loop state. Kept separate from positionPID so that
    // unloading/resetting ready motion can never perturb an in-flight calibration.
    MiniPID       readyPositionPID;
    ReadyMotionTune readyTune;
    unsigned long readyLastSampleTime    = 0;    // Encoder timestamp used for sample de-duplication.
    unsigned long readyLastCommandMs     = 0;    // For the optional duty slew limit.
    unsigned long readyUnloadUntilMs     = 0;    // Non-zero while the bridge is fully unloaded.
    unsigned long readyRampStartMs       = 0;
    unsigned long readyRampUntilMs       = 0;    // Short re-power ramp after an unload.
    unsigned long readyStallWindowMs     = 0;    // Start of the full-output/no-motion window.
    double        readyStallStartPos     = 0.0;
    int           readyRecoveryAttempts  = 0;
    unsigned long readyRecoveryWindowMs  = 0;    // Start of the bounded overall recovery window.

    double  setpoint                           = 0.0;
    double  _mmPerRevolution                   = 43.975;  //If the amount of belt extended is too long, this number needs to be bigger
    int     _stallThreshold                    = 25;      //The number of times in a row needed to trigger a warning
    int     _stallCurrent                      = 27;      //The current threshold needed to count
    int     _stallCount                        = 0;
    int     _numPosErrors                      = 0;  //Keeps track of the number of position errors in a row to detect a stall
    double  _lastPosition                      = 0.0;
    double  _commandPWM                        = 0;  //The last PWM duty cycle sent to the motor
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

    //comply variables
    unsigned long lastCallToComply  = millis();
    unsigned long lastCallToRetract = millis();
    double        lastPosition      = getPosition();
    double        amtToMove         = 0.1;

    int beltSpeedCounter = 0;
};

#endif
