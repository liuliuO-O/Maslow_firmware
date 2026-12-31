// Copyright (c) 2024 Maslow CNC. All rights reserved.
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file with
// following exception: it may not be used for any reason by MakerMade or anyone with a business or personal connection to MakerMade

#include "MotorUnit.h"
#include <limits>
#include <algorithm>
#include "../Report.h"
#include "Maslow.h"
#include <cmath>

constexpr double MAX_TRACKED_VELOCITY = 60;  // mm/s, target jumps above this are not motion

MotorUnit::Control MotorUnit::control;

//------------------------------------------------------
//------------------------------------------------------ Core utility functions
//------------------------------------------------------

void MotorUnit::begin(int forwardPin, int backwardPin, int readbackPin, int encoderAddress, int channel1, int channel2,
                      bool reverseEncoder) {
    _encoderAddress = encoderAddress;

    String encAddrLabel = Maslow.axis_id_to_label(_encoderAddress);

    // 先将电机输出置为安全停止状态。
    motor.begin(forwardPin, backwardPin, readbackPin, channel1, channel2);

    const bool encoderConnected = Maslow.I2CMux.setPort(_encoderAddress) && encoder.begin();
    if (!encoderConnected) {
        log_error("Encoder not found on " << encAddrLabel.c_str());
        Maslow.error        = true;
        Maslow.errorMessage = "Encoder not found on " + encAddrLabel;
    } else {
        log_info("Encoder connected on " << encAddrLabel.c_str());
    }
    // 归零前设置编码器方向。
    encoder.setDirection(reverseEncoder ? AS5600_COUNTERCLOCK_WISE : AS5600_CLOCK_WISE);
    if (reverseEncoder) {
        log_info(encAddrLabel.c_str() << " encoder software reversal enabled");
    }
    encoderReferenceValid = false;
    if (encoderConnected && !zero()) {
        Maslow.error = true;
        Maslow.errorMessage = "Encoder reference could not be read on " + encAddrLabel;
    }

}

void MotorUnit::startupSelfTest() {
    String encAddrLabel = Maslow.axis_id_to_label(_encoderAddress);
    if (Maslow.error) {
        log_warn("Motor self-test skipped on " << encAddrLabel.c_str() << ": startup fault or invalid feedback");
    } else if (!encoderReferenceValid || !updateEncoderPosition()) {
        Maslow.error = true;
        Maslow.errorMessage = "Encoder feedback unavailable before motor self-test on " + encAddrLabel;
    } else if (!motor_test()) {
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
    if (Maslow.error || !encoderFeedbackFresh(millis())) {
        motor.stop();
        return false;
    }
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

// 每轮仅尝试一次，连续三次通信失败才判定重试耗尽。
void MotorUnit::recordEncoderI2CFailure() {
    ++encoderReadFailures;
    if (consecutiveI2CFailures < 3) {
        ++consecutiveI2CFailures;
        if (encoderRetryExhausted()) ++encoderUnrecoveredFailures;
    }
}

// Reads the encoder value and updates it's position
bool MotorUnit::updateEncoderPosition() {
    ++encoderReadAttempts;
    if (!encoderReferenceValid) {
        ++encoderReadFailures;
        ++encoderUnrecoveredFailures;
        return false;
    }

    String encAddrLabel = Maslow.axis_id_to_label(_encoderAddress);
    if (!Maslow.I2CMux.setPort(_encoderAddress)) {
        const bool previouslyExhausted = encoderRetryExhausted();
        recordEncoderI2CFailure();
        if (!previouslyExhausted && encoderRetryExhausted()) {
            log_warn("Encoder mux retries exhausted on " << encAddrLabel.c_str()
                     << " mux_expected=" << _encoderAddress);
        }
        return false;
    }

    const int32_t cumulativeCounts = encoder.getCumulativePosition();

    // 根据实际角度读取结果判断通信，减少重复 I2C 探测。
    int error = encoder.lastError();
    const unsigned long now = millis();
    if (error != 0) {  // AS5600_OK = 0
        const bool previouslyExhausted = encoderRetryExhausted();
        const bool retryable = error == AS5600_ERROR_I2C_READ_0 || error == AS5600_ERROR_I2C_READ_1 ||
                               error == AS5600_ERROR_I2C_READ_2 || error == AS5600_ERROR_I2C_READ_3;
        if (retryable) {
            recordEncoderI2CFailure();
        } else {
            // 角度跳变或其他非通信错误不计为可恢复的通信重试。
            ++encoderReadFailures;
            ++encoderUnrecoveredFailures;
            if (!previouslyExhausted) consecutiveI2CFailures = 0;
        }
        if (encoderReadFailures == 1 || (!previouslyExhausted && encoderRetryExhausted()) ||
            millis() - encoderReadFailurePrintTime > 5000) {
            encoderReadFailurePrintTime = millis();
            log_warn("Encoder read rejected, error " << error << " on " << encAddrLabel.c_str()
                     << " wire_status=" << static_cast<int>(encoder.getLastWireError())
                     << " read_bytes=" << static_cast<int>(encoder.getLastWireReadCount())
                     << " retry_attempt=" << static_cast<int>(consecutiveI2CFailures)
                     << " retry_exhausted=" << encoderRetryExhausted()
                     << " age_ms=" << getEncoderFeedbackAge(now));
        }
        if (error == AS5600_ERROR_POSITION_JUMP) {
            const int32_t countDelta = encoder.getLastPositionDelta();
            ++encoderDiagnosticSuppressed;
            if (now - encoderDiagnosticLastPrintTime >= 250) {
                // 仅在拒绝异常跳变时读取磁场诊断信息。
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

                log_warn("CALDIAG encoder_step rejected axis=" << encAddrLabel.c_str()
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
        return false;
    }
    // 仅接受有效角度后刷新带长及反馈时间。
    if (consecutiveI2CFailures > 0) ++encoderRetryRecoveries;
    consecutiveI2CFailures = 0;
    mostRecentCumulativeEncoderReading = cumulativeCounts;
    trackVelocity();
    encoderDiagnosticLastTime    = now;
    return true;
}

bool MotorUnit::encoderFeedbackFresh(uint32_t now) const {
    // 反馈有效期为 100 ms，允许单次读取失败后恢复。
    return encoderReferenceValid && static_cast<uint32_t>(now - encoderDiagnosticLastTime) <= 100U;
}

/*!
 *  @brief  Gets the current error in the axis position
 */
double MotorUnit::getPositionError() {
    return getPosition() - setpoint;
}

// Updates the filtered target and belt velocities after a good encoder read.  Each belt is read
// only every few update() calls (~2 ms), so this, not recomputePID(), is where velocities change.
void MotorUnit::trackVelocity() {
    unsigned long now      = micros();
    double        position = getPosition();
    double        dt       = (now - _velMicros) / 1e6;
    if (_velMicros != 0 && dt > 0.0002 && dt < 0.1) {
        double a          = dt / (control.tauMs / 1000.0 + dt);
        double beltVel    = std::clamp((position - _velPosition) / dt, -MAX_TRACKED_VELOCITY, MAX_TRACKED_VELOCITY);
        double targetVel  = std::clamp((setpoint - _velTarget) / dt, -MAX_TRACKED_VELOCITY, MAX_TRACKED_VELOCITY);
        _beltVelocity   += a * (beltVel - _beltVelocity);
        _targetVelocity += a * (targetVel - _targetVelocity);
    } else {
        _beltVelocity   = 0;
        _targetVelocity = 0;
    }
    _velMicros   = now;
    _velPosition = position;
    _velTarget   = setpoint;
}

// Recomputes the PID and drives the output.  Runs on every update() while the belts are under
// control, with the gains in MotorUnit::control.
double MotorUnit::recomputePID() {
    samplingHold.reset();
    unsigned long now = micros();
    double        dt  = (now - _pidMicros) / 1e6;
    _pidMicros        = now;
    if (dt > 0.05) {  // the belts were not under control until now: start the I term afresh
        _iTerm = 0;
        dt     = 0;
    }

    // preload 必须进入 I 的误差：这样 I 的稳态误差就是 -preload，位置目标被真正偏移，
    // 偏置不会被 I 吸收；若把 preload 放在 P 项或输出端，I 会把它当误差学掉。
    // preloadPay：只在放带方向额外加的预紧量（mm），随 |v|/split 渐入，放带时把带子拉得更短、
    // 张力更高，同时不碰收带方向已经接近 iMax 的 I。
    double preload = control.preload;
    if (control.preloadPay > 0 && _targetVelocity > 0) {
        preload += control.preloadPay * std::min(std::abs(_targetVelocity) / control.split, 1.0);
    }
    double error  = setpoint - getPosition() - preload;
    double output = control.p * error;
    if (control.d != 0) {
        output += control.d * (_targetVelocity - _beltVelocity);
    }
    if (control.v != 0) {
        output += control.v * _targetVelocity;
    }
    output -= control.bias;  // negative output reels in
    if (control.i != 0 && control.split > 0) {
        // One I term per belt direction, picked by the target velocity.  At a reversal the belt
        // takes up what it learned the last time it moved that way instead of unwinding the other
        // direction's.  Faded out toward standstill, where neither applies.  Kept between moves:
        // it is the drive this belt needs against its load and friction, not a leftover error.
        double& learned = _iDirection[_targetVelocity > 0 ? 0 : 1];
        double  weight  = std::min(std::abs(_targetVelocity) / control.split, 1.0);
        double  iTerm   = std::clamp(learned + control.i * error * dt * weight, -control.iMax, control.iMax);
        if (std::abs(output + weight * iTerm) < 1023 || std::abs(iTerm) < std::abs(learned)) {
            learned = iTerm;
        }
        output += weight * learned;
    } else if (control.i != 0) {
        double iTerm = std::clamp(_iTerm + control.i * error * dt, -control.iMax, control.iMax);
        // Don't wind it up while the output is saturated
        if (std::abs(output + iTerm) < 1023 || std::abs(iTerm) < std::abs(_iTerm)) {
            _iTerm = iTerm;
        }
        output += _iTerm;
    }
    _commandPWM = std::clamp(output, -1023.0, 1023.0);

    if (control.coast > 0 && std::abs(_commandPWM) < control.coast) {
        // 过零滑行：小输出不再交给 runAtPWM 的 floor 起步（0 会变成 +floor 放带推一把，-1 变成 -floor），
        // 否则输出在 0 附近来回穿越时被映射成 ±floor 的抽动。这里直接高阻滑行，让带子被几何拖着走。
        motor.stop();
    } else if (control.ramp) {
        // 零点连续映射：死区外的小输出按 1:1 斜坡给 duty（0→0 连续，不再有 ±floor 阶跃），
        // 大输出仍接到原来的上限。
        motor.runAtPWMRamp(_commandPWM, control.floor);
    } else {
        motor.runAtPWM(_commandPWM, control.floor);
    }

    return _commandPWM;
}

// 锁定参考采样保持：阻尼位置反馈，输出连续、带斜率限制、最小驱动补偿，
// 使用上一拍保持输出作为初值，避免切入时力矩跳变。
bool MotorUnit::recomputeCalibrationSamplingHold() {
    if (!encoderFeedbackFresh(millis()) ||
        !samplingHold.update(static_cast<uint32_t>(encoderDiagnosticLastTime), getPosition(), setpoint, _commandPWM)) {
        stop();
        return false;
    }
    _commandPWM = std::lround(samplingHold.output());
    // 直接使用已补偿的占空比，避免 runAtPWM 再叠加一次最小驱动量。
    motor.runAtSpeed(_commandPWM < 0 ? BACKWARD : FORWARD, static_cast<uint16_t>(std::abs(_commandPWM)));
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
    constexpr uint32_t RETRACT_MAX_READ_FAILURES = 3;
    constexpr int ZERO_MAX_ATTEMPTS = 3, ZERO_CHECK_READS = 5, ZERO_CHECK_MAX_READS = 20;
    constexpr double ZERO_TOLERANCE_MM = 0.5;
    if (_retractRefusal.length()) return false;

    if (!retractPendingZero) {
        if (!retractCounting) {
            retractCounting = true;
            retractStartFailures = encoderReadFailures;
            retractStartReads = encoderReadAttempts;
        }
        if (!pull_tight(Maslow.calibration.retractCurrentThreshold)) return false;
        retractPendingZero = true;
        const uint32_t failed = encoderReadFailures - retractStartFailures;
        if (failed >= RETRACT_MAX_READ_FAILURES) {
            stop();
            _retractRefusal = "encoder failed " + String(failed) + " of " +
                              String(encoderReadAttempts - retractStartReads) + " reads during retract";
            return false;
        }
    }

    // 官方 v1.28：判紧后停止输出，复核零位。
    stop();
    if (!zeroSet) {
        if (++zeroAttempts > ZERO_MAX_ATTEMPTS) {
            _retractRefusal = "encoder zero could not be verified after 3 attempts";
            return false;
        }
        if (!updateEncoderPosition()) return false;
        const double offset = getPosition();
        if (!zero()) {
            // Spider 的无效参考不能继续运动。
            _retractRefusal = "encoder zero read failed";
            return false;
        }
        log_info(Maslow.axis_id_to_label(_encoderAddress).c_str() << " pulled tight with offset " << offset);
        zeroSet = true;
        zeroCheckReads = zeroGoodReads = 0;
        return false;
    }
    if (++zeroCheckReads > ZERO_CHECK_MAX_READS) {
        _retractRefusal = "encoder failed too many zero verification reads";
        return false;
    }
    if (!updateEncoderPosition()) return false;
    if (std::abs(getPosition()) > ZERO_TOLERANCE_MM) {
        log_warn(Maslow.axis_id_to_label(_encoderAddress).c_str() << " zero verification failed: " << getPosition());
        zeroSet = false;
        return false;
    }
    if (++zeroGoodReads < ZERO_CHECK_READS) return false;
    retractPendingZero = retractCounting = false;
    log_info(Maslow.axis_id_to_label(_encoderAddress).c_str() << " encoder zero verified");
    return true;
}

// Pulls the belt until we hit a current treshold; returns true when done
bool MotorUnit::pull_tight(int currentThreshold, bool retainLoad) {
    if (Maslow.error) {
        stop();
        return false;
    }
    // 保力期间重复调用是幂等的：直接重新施加同一保力 PWM 并报判紧，
    // 不再重新爬坡或重新判据，避免等待其余轴时反复脉冲拖动滑座。
    if (calibrationHoldPwm > 0) {
        if (retainLoad) {
            motor.backward(calibrationHoldPwm);
            _commandPWM = -double(calibrationHoldPwm);
            return true;
        }
        // 普通拉紧请求结束保力，转入一次新的完整拉紧。
        calibrationHoldPwm = 0;
    }
    // Keep the original minimum interval for current sampling and tightening checks.
    const uint32_t callTime = millis();
    const uint32_t elapsed = callTime - static_cast<uint32_t>(lastCallToRetract);
    if (elapsed < 4U) {
        return false;
    }
    lastCallToRetract = callTime;

    if (retainLoad) {
        // Find Anchors starts each pull without counting the preceding idle time.
        if (!calibrationRampActive) {
            calibrationRampActive = true;
            calibrationRampRemainderTicks = 0;
        } else {
            // At 99 ticks/ms, each PWM step takes 330, 450 or 550 ticks
            // for 300, 220 or 180 PWM/s. Carry elapsed time across segment boundaries.
            constexpr uint32_t ticksPerMillisecond = 99;
            const uint32_t rampElapsed = std::min<uint32_t>(elapsed, 100U);
            uint32_t availableTicks = ticksPerMillisecond * rampElapsed + calibrationRampRemainderTicks;
            const uint32_t pwmLimit = std::min<uint32_t>(retract_speed + 18U, 1023U);
            while (retract_speed < pwmLimit) {
                const uint32_t ticksPerStep = retract_speed < 200U ? 330U : (retract_speed < 350U ? 450U : 550U);
                if (availableTicks < ticksPerStep) break;
                availableTicks -= ticksPerStep;
                ++retract_speed;
            }
            // Discard excess time at the cap so the next update cannot catch up in a jump.
            calibrationRampRemainderTicks = retract_speed == pwmLimit ? 0U : availableTicks;
        }
    } else {
        calibrationRampActive = false;
        // Keep the original ramp for ordinary retract and Apply Tension.
        if (random(0, 2) == 1) {
            retract_speed = min(retract_speed + 1, 1023);
        }
    }

    motor.backward(retract_speed);
    _commandPWM = -retract_speed;  //This is only used for the getPWM function. There's got to be a tidier way to do this.

    //When taught
    int currentMeasurement = motor.readCurrent();

    retract_baseline = alpha * float(currentMeasurement) + (1 - alpha) * retract_baseline;

    // 增量判据只在带子已有明显载荷时允许触发，避免轻载时 ADC 抖动造成提前判紧。
    const int incrementalFloor = (currentThreshold * 3) / 4;
    if (currentMeasurement > incrementalFloor && currentMeasurement - retract_baseline > incrementalThreshold) {
        incrementalThresholdHits = incrementalThresholdHits + 1;
    } else {
        incrementalThresholdHits = 0;
    }

    // 仅记录收带判据使用的反馈，不改变输出或判紧条件。
    const uint32_t now = millis();
    if (Maslow.calibration.currentState == RETRACTING &&
        static_cast<uint32_t>(now - lastRetractTraceMs) >= 1000U) {
        lastRetractTraceMs = now;
        log_info("RETRACT_TRACE axis=" << Maslow.axis_id_to_label(_encoderAddress).c_str()
                 << " pos_mm=" << getPosition() << " speed_mm_s=" << getBeltSpeed()
                 << " cmd_pwm=" << _commandPWM << " adc=" << currentMeasurement
                 << " threshold=" << currentThreshold << " baseline=" << retract_baseline
                 << " delta=" << (currentMeasurement - retract_baseline) << " hits=" << incrementalThresholdHits
                 << " adc_avg=" << getMotorCurrent() << " enc_fail=" << encoderReadFailures
                 << " feedback_fresh=" << encoderFeedbackFresh(now));
    }

    if (retract_speed > 15) {  //20 is not the actual speed, it is the amount of time so we don't trigger immediately
        if (currentMeasurement > currentThreshold || incrementalThresholdHits > 2) {
            // 停止前记录判紧数据，不改变判定或额外读取 ADC。
            const double diagnosticPWM = _commandPWM;
            const float diagnosticBaseline = retract_baseline;
            const int diagnosticHits = incrementalThresholdHits;
            const bool diagnosticAbsolute = currentMeasurement > currentThreshold;
            const bool diagnosticIncrement = incrementalThresholdHits > 2;
            // Find Anchors may retain the pulling output until the other belts are tight.
            // Reuse the previously tested 700 PWM calibration hold limit.
            if (retainLoad) {
                const uint16_t holdPWM = std::min<uint32_t>(retract_speed, 700U);
                calibrationHoldPwm = holdPWM;
                motor.backward(holdPWM);
                _commandPWM = -double(holdPWM);
            } else {
                calibrationHoldPwm = 0;
                stop();
            }
            retract_speed    = 0;
            calibrationRampActive = false;
            // 保力路径从当前电流重新建立基线，普通判紧沿用官方固定基线。
            retract_baseline = retainLoad ? float(currentMeasurement) : 700;
            log_info("CALDIAG tight_success axis=" << Maslow.axis_id_to_label(_encoderAddress).c_str()
                     << " reason=" << (diagnosticAbsolute ? (diagnosticIncrement ? "both" : "absolute") : "increment")
                     << " adc=" << currentMeasurement << " threshold=" << currentThreshold
                     << " baseline=" << diagnosticBaseline
                     << " delta=" << (currentMeasurement - diagnosticBaseline)
                     << " delta_threshold=" << incrementalThreshold << " inc_floor=" << incrementalFloor
                     << " hits=" << diagnosticHits
                     << " pwm_before_stop=" << diagnosticPWM << " pos=" << getPosition()
                     << " tension_hold=" << retainLoad << " hold_pwm=" << std::abs(_commandPWM));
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
    _commandPWM       = 0;
    calibrationHoldPwm = 0;
    calibrationRampActive = false;
    samplingHold.reset();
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
    retractCounting = retractPendingZero = zeroSet = false;
    zeroAttempts = zeroCheckReads = zeroGoodReads = 0;
    _retractRefusal = "";
    retract_speed            = 0;
    calibrationRampActive = false;
    retract_baseline         = 700;
    incrementalThresholdHits = 0;
    calibrationHoldPwm       = 0;
    samplingHold.reset();
    amtToMove                = 0;
    lastPosition             = getPosition();
    beltSpeedTimer           = millis();
    lastRetractTraceMs       = static_cast<uint32_t>(millis()) - 1000U;
}

// Resets PID state to clear any accumulated integral term.
// Call this after a hard stop to prevent residual I-term motion.
void MotorUnit::resetPID() {
    _iTerm         = 0;
    _iDirection[0] = 0;
    _iDirection[1] = 0;
}

// 重新建立编码器零位。
bool MotorUnit::zero() {
    return setPosition(0.0);
}

// 按保存带长重新建立编码器参考。
bool MotorUnit::setPosition(double position) {
    // 将毫米带长转换为累计编码器计数。
    const double counts = -(position * 4096.0) / _mmPerRevolution;
    if (!std::isfinite(counts) || counts < std::numeric_limits<int32_t>::min() || counts > std::numeric_limits<int32_t>::max()) {
        encoderReferenceValid = false;
        return false;
    }
    const int32_t encoderCounts = static_cast<int32_t>(counts);
    ++encoderReadAttempts;

    if (!Maslow.I2CMux.setPort(_encoderAddress)) {
        ++encoderReadFailures;
        ++encoderUnrecoveredFailures;
        encoderReferenceValid = false;
        return false;
    }
    encoder.resetCumulativePosition(encoderCounts);
    if (encoder.lastError() != AS5600_OK) {
        ++encoderReadFailures;
        ++encoderUnrecoveredFailures;
        encoderReferenceValid = false;
        return false;
    }

    // 参考建立成功后更新位置缓存。
    mostRecentCumulativeEncoderReading = encoderCounts;
    encoderDiagnosticLastTime = millis();
    encoderReferenceValid = true;
    consecutiveI2CFailures = 0;
    return true;
}

// 读取经过方向修正的单圈角度。
bool MotorUnit::getRawEncoderAngle(uint16_t& angle) {
    ++encoderReadAttempts;
    if (!Maslow.I2CMux.setPort(_encoderAddress)) {
        ++encoderReadFailures;
        ++encoderUnrecoveredFailures;
        return false;
    }
    const uint16_t value = encoder.readAngle();
    if (encoder.lastError() != AS5600_OK) {
        ++encoderReadFailures;
        ++encoderUnrecoveredFailures;
        return false;
    }
    angle = value;
    return true;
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
