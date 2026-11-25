// Copyright (c) 2024 Maslow CNC. All rights reserved.
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file with
// following exception: it may not be used for any reason by MakerMade or anyone with a business or personal connection to MakerMade

#include "MotorUnit.h"
#include "../Report.h"
#include "Maslow.h"
#include <algorithm>
#include <cmath>

// PID controller tuning
#define P 300
#define I 0
#define D 0

//------------------------------------------------------
//------------------------------------------------------ Core utility functions
//------------------------------------------------------

void MotorUnit::begin(int forwardPin, int backwardPin, int readbackPin, int encoderAddress, int channel1, int channel2,
                      bool reverseEncoder) {
    _encoderAddress = encoderAddress;

    String encAddrLabel = Maslow.axis_id_to_label(_encoderAddress);

    Maslow.I2CMux.setPort(_encoderAddress);
    if (!encoder.begin()) {
        log_error("Encoder not found on " << encAddrLabel.c_str());
        Maslow.error        = true;
        Maslow.errorMessage = "Encoder not found on " + encAddrLabel;
    } else {
        log_info("Encoder connected on " << encAddrLabel.c_str());
    }
    // Apply software direction before zeroing so cumulative counts use the same angle convention.
    encoder.setDirection(reverseEncoder ? AS5600_COUNTERCLOCK_WISE : AS5600_CLOCK_WISE);
    if (reverseEncoder) {
        log_info(encAddrLabel.c_str() << " encoder software reversal enabled");
    }
    zero();

    //motor.begin(forwardPin, backwardPin, readbackPin, channel1, channel2);
    motor.begin(backwardPin, forwardPin, readbackPin, channel1, channel2);

    positionPID.setPID(P, I, D);
    positionPID.setOutputLimits(-1023, 1023);

    // Independent ready-loop PID with the same proven pure-P baseline.
    // It is never reset by calibration's resetPID() path.
    readyPositionPID.setPID(P, I, D);
    readyPositionPID.setOutputLimits(-1023, 1023);

    if (!motor_test()) {
        log_error("Motor not found on " << encAddrLabel.c_str());
        Maslow.error        = true;
        Maslow.errorMessage = "Motor not found on " + encAddrLabel;
    } else {
        log_info("Motor detected on " << encAddrLabel.c_str());
    }
}

//Test the motor unit by testing the motor and checking the encoder
bool MotorUnit::test() {
    bool allTestsPassed = true;

    String encAddrLabel = Maslow.axis_id_to_label(_encoderAddress);

    //Check if the motor / motor driver are connected
    if (!motor_test()) {
        log_warn("Motor not found on " << encAddrLabel.c_str());
        Maslow.error        = true;
        Maslow.errorMessage = "Motor not found on " + encAddrLabel;
        allTestsPassed      = false;
    }

    //Check if the encoder is connected
    if (!updateEncoderPosition()) {
        log_warn("Encoder not found on " << encAddrLabel.c_str());
        Maslow.error        = true;
        Maslow.errorMessage = "Encoder not found on " + encAddrLabel;
        allTestsPassed      = false;
    }

    //Check for the presence of the magnet
    if (!encoder.detectMagnet()) {
        log_warn("Magnet not detected on " << encAddrLabel.c_str());
        allTestsPassed = false;
    }

    if (allTestsPassed) {
        log_info("All tests passed on " << encAddrLabel.c_str());
    }

    return !Maslow.error;
}

bool MotorUnit::motor_test() {
    //run motor for 100ms and check if the current gets above zero
    unsigned long time        = millis();
    unsigned long elapsedTime = millis() - time;
    while (elapsedTime < 100) {
        elapsedTime = millis() - time;
        motor.forward(1023);
        if (motor.readCurrent() > 30) {
            motor.stop();
            return true;
        }
    }
    motor.stop();
    return false;
}
// update the motor current buffer and belts speed every >5 ms
void MotorUnit::update() {
    //updating belt speed and motor cutrrent
    //update belt speed every 50ms or so:
    if (millis() - beltSpeedTimer > 50) {
        beltSpeed             = (getPosition() - beltSpeedLastPosition) / ((millis() - beltSpeedTimer) / 1000.0);  // mm/s
        beltSpeedTimer        = millis();
        beltSpeedLastPosition = getPosition();
    }

    if (millis() - motorCurrentTimer > 5) {
        motorCurrentTimer = millis();
        for (int i = 0; i < 9; i++) {
            motorCurrentBuffer[i] = motorCurrentBuffer[i + 1];
        }
        motorCurrentBuffer[9] = motor.readCurrent();
    }
}

// Reads the encoder value and updates it's position
bool MotorUnit::updateEncoderPosition() {
    if (!Maslow.I2CMux.setPort(_encoderAddress)) {
        ++encoderReadFailures;
        return false;
    }

    String encAddrLabel = Maslow.axis_id_to_label(_encoderAddress);

    const int32_t cumulativeCounts = encoder.getCumulativePosition();

    // Check the angle transaction directly.  A separate isConnected() probe on
    // every sample doubled I2C traffic and reduced the effective sample rate.
    int error = encoder.lastError();
    if (error != 0) {  // AS5600_OK = 0
        ++encoderReadFailures;
        if (millis() - encoderReadFailurePrintTime > 5000) {
            encoderReadFailurePrintTime = millis();
            log_warn("Encoder I2C error " << error << " on " << encAddrLabel.c_str());
        }
        return false;
    }

    mostRecentCumulativeEncoderReading = cumulativeCounts;
    const unsigned long now = millis();
    if (encoderDiagnosticInitialized) {
        const int32_t countDelta = cumulativeCounts - encoderDiagnosticLastCounts;
        if (abs(countDelta) > 1536) {
            ++encoderDiagnosticSuppressed;
            if (now - encoderDiagnosticLastPrintTime >= 250) {
                // These extra I2C reads are diagnostic only.  Keep them out of
                // the normal sampling path so they cannot reduce encoder rate.
                const uint8_t magnetStatus = encoder.readStatus();
                int diagnosticI2CError     = encoder.lastError();
                int agc                    = -1;
                int magnitude              = -1;
                if (diagnosticI2CError == AS5600_OK) {
                    agc                = encoder.readAGC();
                    diagnosticI2CError = encoder.lastError();
                }
                if (diagnosticI2CError == AS5600_OK) {
                    magnitude          = encoder.readMagnitude();
                    diagnosticI2CError = encoder.lastError();
                }

                log_warn("CALDIAG encoder_step axis=" << encAddrLabel.c_str()
                         << " sensor_raw=" << encoder.getLastSensorAngle()
                         << " directed=" << encoder.getLastReadAngle()
                         << " direction=" << static_cast<unsigned int>(encoder.getDirection())
                         << " mux_expected=" << _encoderAddress
                         << " delta_counts=" << countDelta
                         << " cumulative_counts=" << cumulativeCounts
                         << " dt_ms=" << static_cast<unsigned int>(now - encoderDiagnosticLastTime)
                         << " pwm=" << _commandPWM
                         << " magnet_status=" << static_cast<unsigned int>(magnetStatus)
                         << " magnet_detected=" << static_cast<unsigned int>((magnetStatus & 0x20) != 0)
                         << " magnet_high=" << static_cast<unsigned int>((magnetStatus & 0x08) != 0)
                         << " magnet_low=" << static_cast<unsigned int>((magnetStatus & 0x10) != 0)
                         << " agc=" << agc
                         << " magnitude=" << magnitude
                         << " diag_i2c_error=" << diagnosticI2CError
                         << " suppressed=" << encoderDiagnosticSuppressed);
                encoderDiagnosticLastPrintTime = now;
                encoderDiagnosticSuppressed = 0;
            }
        }
    }
    encoderDiagnosticInitialized = true;
    encoderDiagnosticLastCounts  = cumulativeCounts;
    encoderDiagnosticLastTime    = now;
    return true;
}

/*!
 *  @brief  Gets the current error in the axis position
 */
double MotorUnit::getPositionError() {
    return getPosition() - setpoint;
}

// Recomputes the PID and drives the output
double MotorUnit::recomputePID() {
    _commandPWM = positionPID.getOutput(getPosition(), setpoint);

    motor.runAtPWM(_commandPWM);

    return _commandPWM;
}

//------------------------------------------------------
//------------------------------------------------------ READY-only motion loop
//------------------------------------------------------
// These helpers restore the proven 11/18 breakaway-assist and stall-recovery
// behaviour without touching MotorUnit::recomputePID(), positionPID or any
// calibration asset. Only Maslow_::recomputePID() dispatches here when the
// machine is in READY_TO_CUT.

void MotorUnit::beginReadyUnload(unsigned long now, unsigned long durationMs) {
    if (durationMs == 0) durationMs = 60;
    readyUnloadUntilMs  = now + durationMs;
    readyRampStartMs    = 0;
    readyRampUntilMs    = 0;
    readyLastSampleTime = 0;  // Force a fresh evaluation when the rest ends.
    readyPositionPID.reset();  // Ready's own PID only; positionPID is untouched.
    motor.highZ();             // Equal-low bridge: let stall current decay.
    _commandPWM = 0.0;
}

void MotorUnit::finishReadyUnload(unsigned long now, unsigned long rampMs) {
    readyUnloadUntilMs = 0;
    if (rampMs == 0) rampMs = 140;
    readyRampStartMs    = now;
    readyRampUntilMs    = now + rampMs;
    readyLastSampleTime = 0;
}

bool MotorUnit::readyUnloadActive(unsigned long now) const {
    return static_cast<long>(readyUnloadUntilMs - now) > 0;
}

bool MotorUnit::recomputeReadyPID() {
    const unsigned long nowMs = millis();

    // The unloaded window belongs to the recovery state machine. No eStop is
    // issued here: a recoverable static-friction stall must be allowed to clear.
    if (readyUnloadActive(nowMs)) {
        _commandPWM = 0.0;
        return true;
    }
    if (readyUnloadUntilMs != 0) {
        finishReadyUnload(nowMs);
    }

    const double position = getPosition();
    if (!hasFreshEncoderPosition(nowMs) || !std::isfinite(position) || !std::isfinite(setpoint)) {
        stop();
        return false;
    }

    // Encoder-paced de-duplication. The scheduler calls this loop at ~250 Hz
    // but a new encoder sample only exists when its timestamp changes.
    if (readyLastSampleTime != 0 && readyLastSampleTime == encoderDiagnosticLastTime) {
        return true;
    }
    readyLastSampleTime = encoderDiagnosticLastTime;

    const double error = setpoint - position;
    if (readyTune.deadbandMm > 0.0 && std::fabs(error) <= readyTune.deadbandMm) {
        return true;  // Hold the previously computed duty inside the band.
    }

    double effort = 0.0;
    if (readyTune.isDefault()) {
        // Identical pure-P maths to the legacy loop, on an isolated PID instance.
        effort = readyPositionPID.getOutput(position, setpoint);
    } else {
        effort = std::clamp(readyTune.kp * error, -1023.0, 1023.0);
    }

    // Breakaway assist: once the error exceeds the static-friction threshold
    // and the belt has essentially stopped, add extra gain so the bridge can
    // break it free instead of sitting at a duty that only produces heat.
    if (std::fabs(error) > readyTune.breakawayErrorMm && std::fabs(getBeltSpeed()) < 0.2) {
        effort = std::clamp(effort * readyTune.breakawayKpScale, -1023.0, 1023.0);
    }

    // Reproduce the historical runAtPWM() duty map (75 PWM minimum-speed
    // threshold) but drive through runAtPWMDirect(), so zero duty is equal-high
    // dynamic braking as in the proven 11/18 ready path.
    double duty = 0.0;
    if (effort != 0.0) {
        duty = std::copysign(75.0 + std::fabs(effort) * (948.0 / 1023.0), effort);
    }
    duty = std::clamp(duty, -1023.0, 1023.0);

    if (readyTune.slewPwmPerSecond > 0.0 && readyLastCommandMs != 0) {
        const unsigned long elapsedMs = nowMs - readyLastCommandMs;
        const double seconds = (elapsedMs > 0 && elapsedMs <= 100) ? elapsedMs / 1000.0 : 0.004;
        const double maxChange = readyTune.slewPwmPerSecond * seconds;
        duty = std::clamp(duty, _commandPWM - maxChange, _commandPWM + maxChange);
    }
    readyLastCommandMs = nowMs;

    // After an unload, let the current climb back instead of slamming full duty
    // onto a belt that was just stuck.
    if (static_cast<long>(readyRampUntilMs - nowMs) > 0) {
        const unsigned long span = readyRampUntilMs - readyRampStartMs;
        const double fraction = span == 0 ? 1.0
                                          : std::min(1.0, static_cast<double>(nowMs - readyRampStartMs) / span);
        const double cap = 1023.0 * std::max(0.12, fraction);
        duty = std::clamp(duty, -cap, cap);
    }

    _commandPWM = std::lround(duty);
    motor.runAtPWMDirect(static_cast<long>(_commandPWM));

    // ---- Stall self-recovery -------------------------------------------------
    // Full output for 600 ms with < 0.4 mm travel is a recoverable static
    // friction stall: brief unload then a short re-power ramp. At most two
    // attempts inside a bounded 2.8 s window; a real jam is left to the
    // unchanged Cycle-only position-error guard in safety_control().
    if (readyRecoveryWindowMs != 0 && nowMs - readyRecoveryWindowMs > readyTune.recoveryWindowMs) {
        readyRecoveryAttempts = 0;
        readyRecoveryWindowMs = 0;
    }
    if (std::fabs(error) < 0.5) {
        readyRecoveryAttempts = 0;
        readyRecoveryWindowMs = 0;
        readyStallWindowMs    = 0;
    }

    if (std::fabs(duty) >= readyTune.stallPwm) {
        if (readyStallWindowMs == 0) {
            readyStallWindowMs = nowMs;
            readyStallStartPos = position;
        } else if (nowMs - readyStallWindowMs >= static_cast<unsigned long>(readyTune.stallWindowMs)) {
            const double moved = std::fabs(position - readyStallStartPos);
            if (moved < readyTune.stallMotionMm && readyRecoveryAttempts < readyTune.maxRecoveryAttempts) {
                if (readyRecoveryWindowMs == 0) readyRecoveryWindowMs = nowMs;
                ++readyRecoveryAttempts;
                beginReadyUnload(nowMs, 60);
            }
            readyStallWindowMs = nowMs;
            readyStallStartPos = position;
        }
    } else {
        readyStallWindowMs = 0;
    }

    return true;
}

//------------------------------------------------------
//------------------------------------------------------ Fixed-reference hold / settle
//------------------------------------------------------
// These two loops belong to ReadyHoldController (READY_TO_CUT idle hold and
// post-jog settle).  They drive through runAtPWMDirect() but use their own
// controller instances, so Calibration.cpp's positionPID and the Ready motion
// loop are untouched.  Encoder-paced de-duplication keeps the 250 Hz scheduler
// from advancing either controller twice on one encoder sample.

bool MotorUnit::recomputeCalibrationHold(const MaslowCalibrationHold::Profile& profile) {
    const unsigned long nowMs = millis();
    if (!hasFreshEncoderPosition(nowMs)) {
        stop();
        return false;
    }
    if (calibrationHold.active() && calibrationHoldSequence == encoderDiagnosticLastTime) return true;

    if (!calibrationHold.update(static_cast<uint32_t>(nowMs), getPosition(), setpoint, profile)) {
        stop();
        return false;
    }
    calibrationHoldSequence = encoderDiagnosticLastTime;
    _commandPWM             = std::lround(calibrationHold.output());
    motor.runAtPWMDirect(static_cast<long>(_commandPWM));
    return true;
}

// Settle the belts to the final planned lengths with breakaway assist and the
// full bridge range.  A fresh controller per attempt is required because a
// repeated jog can land on the same targets as the previous attempt.
bool MotorUnit::recomputeSettlePID() {
    const unsigned long nowMs     = millis();
    const double        position  = getPosition();
    if (!hasFreshEncoderPosition(nowMs) || !std::isfinite(position) || !std::isfinite(setpoint)) {
        stop();
        return false;
    }
    if (settleHold.active() && settleHoldSequence == encoderDiagnosticLastTime) return true;

    if (!settleHold.update(static_cast<uint32_t>(nowMs), position, setpoint,
                           MaslowCalibrationHold::settleProfile)) {
        stop();
        return false;
    }
    settleHoldSequence = encoderDiagnosticLastTime;
    _commandPWM        = std::lround(settleHold.output());
    motor.runAtPWMDirect(static_cast<long>(_commandPWM));
    return true;
}

//------------------------------------------------------
//------------------------------------------------------ Homing/calibration functions
//------------------------------------------------------

// Sets the motor to comply with how it is being pulled, non-blocking.
bool MotorUnit::comply() {
    //Call it every 25 ms
    if (millis() - lastCallToComply < 25) {
        return true;
    }

    //If we've moved any, then drive the motor outwards to extend the belt
    float positionNow = getPosition();
    float distMoved   = positionNow - lastPosition;

    //If the belt is moving out, let's keep it moving out
    if (distMoved > .1) {  //EXPERIMENTAL

        motor.forward(amtToMove);

        if (amtToMove < 100)
            amtToMove = 100;
        amtToMove = amtToMove * 1.4;

        amtToMove = min(amtToMove, 1023.0);
    }

    //Finally if the belt is not moving we want to spool things down
    else {
        amtToMove = amtToMove / 1.25;
        motor.forward(amtToMove);
    }

    _commandPWM  = amtToMove;  //update actual motor power, so the get motor power isn't lying to us
    lastPosition = positionNow;

    lastCallToComply = millis();
    return true;
}

// Pulls_tight and zeros axis; returns true when done
bool MotorUnit::retract() {
    if (!pull_tight(Maslow.calibration.retractCurrentThreshold))
        return false;

    String encAddrLabel = Maslow.axis_id_to_label(_encoderAddress);
    log_info(encAddrLabel.c_str() << " pulled tight with offset " << getPosition());
    zero();

    return true;
}

// Pulls the belt until we hit a current treshold; returns true when done
bool MotorUnit::pull_tight(int currentThreshold) {
    //call at most every 5ms
    if (millis() - lastCallToRetract < 4) {
        return false;
    }
    lastCallToRetract = millis();

    //Gradually increase the pulling speed
    if (random(0, 2) == 1) {
        retract_speed = min(retract_speed + 1, 1023);
    }

    motor.backward(retract_speed);
    _commandPWM = -retract_speed;  //This is only used for the getPWM function. There's got to be a tidier way to do this.

    //When taught
    int currentMeasurement = motor.readCurrent();

    retract_baseline = alpha * float(currentMeasurement) + (1 - alpha) * retract_baseline;

    if (currentMeasurement - retract_baseline > incrementalThreshold) {
        incrementalThresholdHits = incrementalThresholdHits + 1;
    } else {
        incrementalThresholdHits = 0;
    }

    if (retract_speed > 15) {  //20 is not the actual speed, it is the amount of time so we don't trigger immediately
        if (currentMeasurement > currentThreshold || incrementalThresholdHits > 2) {
            // Capture the values used by the original decision before stop/reset.
            // Report only after stopping; do not add ADC reads or change the condition.
            const double diagnosticPWM = _commandPWM;
            const float diagnosticBaseline = retract_baseline;
            const int diagnosticHits = incrementalThresholdHits;
            const bool diagnosticAbsolute = currentMeasurement > currentThreshold;
            const bool diagnosticIncrement = incrementalThresholdHits > 2;
            //stop motor, reset variables
            stop();
            retract_speed    = 0;
            retract_baseline = 700;
            log_info("CALDIAG tight_success axis=" << Maslow.axis_id_to_label(_encoderAddress).c_str()
                     << " reason=" << (diagnosticAbsolute ? (diagnosticIncrement ? "both" : "absolute") : "increment")
                     << " adc=" << currentMeasurement << " threshold=" << currentThreshold
                     << " baseline=" << diagnosticBaseline
                     << " delta=" << (currentMeasurement - diagnosticBaseline)
                     << " delta_threshold=" << incrementalThreshold << " hits=" << diagnosticHits
                     << " pwm_before_stop=" << diagnosticPWM << " pos=" << getPosition());
            return true;
        } else {
            return false;
        }
    }
    return false;
}

// extends the belt to the target length until it hits the target length, returns true when target length is reached
bool MotorUnit::extend(double targetLength) {
    //unsigned long timeLastMoved = millis();

    if (getPosition() < targetLength) {
        comply();  //Comply does the actual moving
        return false;
    }
    //If reached target position, Stop and return
    setTarget(getPosition());
    stop();

    //log_info("Belt positon after extend: ");
    //log_info(getPosition());
    return true;
}

//------------------------------------------------------
//------------------------------------------------------ Utility functions
//------------------------------------------------------

// Sets the target location in mm
void MotorUnit::setTarget(double newTarget) {
    setpoint = newTarget;
}

// Gets the target location in mm
double MotorUnit::getTarget() {
    return setpoint;
}

// Returns the current position of the axis in mm
double MotorUnit::getPosition() {
    double positionNow = (mostRecentCumulativeEncoderReading / 4096.0) * _mmPerRevolution * -1;
    return positionNow;
}

// Returns the current motor power draw
double MotorUnit::getCurrent() {
    return motor.readCurrent();
}

// Stops the motor
void MotorUnit::stop() {
    motor.stop();
    _commandPWM = 0;
}

// Returns the PWM values set to the motor
double MotorUnit::getMotorPower() {
    return _commandPWM;
}

// Returns current belts speed, remove? (TODO)
double MotorUnit::getBeltSpeed() {
    return beltSpeed;
}

// Returns average motor current over last 10 reads
double MotorUnit::getMotorCurrent() {
    //return average motor current of the last 10 readings:
    double sum = 0;
    for (int i = 0; i < 10; i++) {
        sum += motorCurrentBuffer[i];
    }
    return sum / 10.0;
}

// Checking if we are at the target position within certain precision:
bool MotorUnit::onTarget(double precision) {
    if (abs(getTarget() - getPosition()) < precision)
        return true;
    else
        return false;
}

//Runs the motor to extend at full speed
void MotorUnit::decompressBelt() {
    int decompressSpeed = 800;
    motor.forward(decompressSpeed);
    _commandPWM = decompressSpeed;
}

//Drives the motor outward at a specified PWM speed
void MotorUnit::driveOut(int speed) {
    motor.forward(speed);
    _commandPWM = speed;
}

//Runs the motor at full speed out
void MotorUnit::fullOut() {
    motor.fullOut();
    _commandPWM = 1023;
}
//Runs the motor at full speed in
void MotorUnit::fullIn() {
    motor.fullIn();
    _commandPWM = 1023;
}

// Reset all the axis variables
void MotorUnit::reset() {
    retract_speed            = 0;
    retract_baseline         = 700;
    incrementalThresholdHits = 0;
    amtToMove                = 0;
    lastPosition             = getPosition();
    beltSpeedTimer           = millis();
}

// Resets PID state to clear any accumulated integral term.
// Call this after a hard stop to prevent residual I-term motion.
void MotorUnit::resetPID() {
    positionPID.reset();
}

//sets the encoder position to 0
void MotorUnit::zero() {
    Maslow.I2CMux.setPort(_encoderAddress);
    encoder.resetCumulativePosition();
    // Update our cached value to match the reset position
    mostRecentCumulativeEncoderReading = 0;
    encoderDiagnosticInitialized       = false;
}

//sets the encoder position to a specific value (for restoring from NVS)
void MotorUnit::setPosition(double position) {
    // Convert position in mm to encoder counts
    // Formula: encoderCounts = -(position_mm * 4096.0) / _mmPerRevolution
    int32_t encoderCounts = (int32_t)(-(position * 4096.0) / _mmPerRevolution);

    Maslow.I2CMux.setPort(_encoderAddress);
    encoder.resetCumulativePosition(encoderCounts);

    // Update our cached value
    mostRecentCumulativeEncoderReading = encoderCounts;
    encoderDiagnosticInitialized = false;
}

//Gets the current raw encoder angle (0-4095)
uint16_t MotorUnit::getRawEncoderAngle() {
    Maslow.I2CMux.setPort(_encoderAddress);
    return encoder.readAngle();
}

void MotorUnit::setEncoderGeometry(double beltToothSpacing, double encoderTeeth) {
    if (!std::isfinite(beltToothSpacing) || !std::isfinite(encoderTeeth) || beltToothSpacing <= 0.0 || encoderTeeth <= 0.0) {
        log_warn("Ignoring invalid encoder geometry: beltToothSpacing=" << beltToothSpacing << ", encoderTeeth=" << encoderTeeth);
        return;
    }
    _mmPerRevolution = beltToothSpacing * encoderTeeth;
}

double MotorUnit::getMmPerRevolution() const {
    return _mmPerRevolution;
}
