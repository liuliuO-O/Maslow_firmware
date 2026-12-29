// Copyright (c) 2024 Maslow CNC. All rights reserved.
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file with
// following exception: it may not be used for any reason by MakerMade or anyone with a business or personal connection to MakerMade

#ifndef MotorUnit_h
#define MotorUnit_h

#include "Arduino.h"
#include "Wire.h"
#include "AS5600.h"
#include "MiniPID.h"  //https://github.com/tekdemo/MiniPID
#include "DCMotor.h"
#include "memory"
#include "SparkFun_I2C_Mux_Arduino_Library.h"
#include "CalibrationSamplingHold.h"
#include "BeltMotionControl.h"

class MotorUnit {
public:
    void     begin(int forwardPin, int backwardPin, int readbackPin, int encoderAddress, int channel1, int channel2,
                   bool reverseEncoder = false);
    void     startupSelfTest();  // 驱动就绪后执行启动自检。
    bool     zero();
    void     setTarget(double newTarget);
    double   getTarget();
    double   getPosition();
    bool     setPosition(double position);  // 按保存值建立位置参考。
    bool     getRawEncoderAngle(uint16_t& angle);  // 读取方向修正后的角度（0–4095）。
    uint16_t getLastEncoderAngle() const { return encoder.getLastReadAngle(); }
    // Set belt geometry used for encoder counts <-> mm conversion.
    void     setEncoderGeometry(double beltToothSpacing, double encoderTeeth);
    // Returns the configured belt movement in mm per full encoder revolution.
    double   getMmPerRevolution() const;
    double   getCurrent();
    double   getPositionError();
    void     stop();
    bool     updateEncoderPosition();
    bool     encoderFeedbackFresh(uint32_t now) const;
    uint32_t getEncoderReadAttempts() const { return encoderReadAttempts; }
    uint32_t getEncoderFeedbackAge(uint32_t now) const { return now - encoderDiagnosticLastTime; }
    const String& retractRefusal() const { return _retractRefusal; }
    uint32_t getEncoderReadFailures() const { return encoderReadFailures; }
    uint32_t getEncoderUnrecoveredFailures() const { return encoderUnrecoveredFailures; }
    uint32_t getEncoderRetryRecoveries() const { return encoderRetryRecoveries; }
    bool encoderRetryExhausted() const { return consecutiveI2CFailures >= 3; }
    double   recomputePID();
    double   positionCommand() { return positionPID.getOutput(getPosition(), setpoint); }
    void     driveLinear(double pwm);  // 只用于运动跟踪和锁定采样，不改变回收、放带和普通 PID。
    void     resetIdleHold();
    bool     holdIdleReference(uint32_t now);  // Ready To Cut 空闲时持续柔性保力。
    void     decompressBelt();
    void     driveOut(int speed);  // Drive motor outward at specified PWM speed (0-1023)
    bool     comply();
    bool     retract();
    bool     extend(double targetLength);
    // 仅用于水平校准斜坡。每 25 ms 减 12，抵消同期约 4～8 的增加。
    void easeCalibrationPull() { retract_speed = retract_speed > 12 ? retract_speed - 12 : 0; }
    bool     pull_tight(int currentThreshold, bool retainLoad = false);
    bool     motor_test();
    void     fullOut();
    void     fullIn();
    bool     test();
    void     reset();     //resetting variables here, because of non-blocking, maybe there's a better way to do this
    void     resetPID();  // Reset PID state (clears integral accumulator) to prevent I-term residual motion after stop

    double getMotorCurrent();  //averaged value of the last 10 measurements
    double getBeltSpeed();
    double getMotorPower();
    int16_t getDrivePWM() const { return motor.drivePWM(); }
    uint16_t getCachedADC() const { return motor.cachedADC(); }
    void   update();
    bool   onTarget(double precision);

private:
    uint32_t encoderReadAttempts = 0;
    uint32_t encoderReadFailures = 0;  // 实际读取失败次数，包含复用器错误。
    uint32_t encoderUnrecoveredFailures = 0, encoderRetryRecoveries = 0;
    uint8_t consecutiveI2CFailures = 0;
    void recordEncoderI2CFailure();
    bool     encoderReferenceValid = false;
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
    double  mostRecentCumulativeEncoderReading = 0;
    double  encoderReadFailurePrintTime        = millis();
    //unsigned long lastCallGetPos = millis();

    //variables to keep track of the motor current and belt speed
    double        beltSpeed             = 0;
    unsigned long beltSpeedTimer        = millis();
    double        beltSpeedLastPosition = 0;
    double        motorCurrentBuffer[10];
    unsigned long motorCurrentTimer = millis();

    // 收带判紧后的归零复核状态。
    bool retractCounting = false, retractPendingZero = false, zeroSet = false;
    uint32_t retractStartFailures = 0, retractStartReads = 0;
    int zeroAttempts = 0, zeroCheckReads = 0, zeroGoodReads = 0;
    String _retractRefusal;

    //These are used when retracting the belts for storage
    int      absoluteCurrentThreshold = 1300;
    int      incrementalThreshold     = 125;
    int      incrementalThresholdHits = 0;
    float    alpha                    = .2;
    uint16_t retract_speed            = 0;
    bool calibrationRampActive = false;
    uint16_t calibrationRampRemainderTicks = 0;
    float    retract_baseline         = 700;

    // Ready To Cut 空闲保持：以进入空闲瞬间的实测带长为参考，附加小幅收带偏置。
    MaslowCalibrationSamplingHold::Controller idleHoldController{ BeltMotion::idlePreloadPWM };
    bool idleHoldActive = false;

    //comply variables
    unsigned long lastCallToComply  = millis();
    unsigned long lastCallToRetract = millis();
    uint32_t      lastRetractTraceMs = 0;  // 收带诊断限频。
    double        lastPosition      = getPosition();
    double        amtToMove         = 0.1;

    int beltSpeedCounter = 0;
};

#endif
