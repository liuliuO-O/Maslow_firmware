// Copyright (c) 2024 Maslow CNC. All rights reserved.
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file with
// following exception: it may not be used for any reason by MakerMade or anyone with a business or personal connection to MakerMade

#ifndef MotorUnit_h
#define MotorUnit_h

#include "Arduino.h"
#include "Wire.h"
#include "AS5600.h"
#include "DCMotor.h"
#include "CalibrationSamplingHold.h"
#include "memory"
#include "SparkFun_I2C_Mux_Arduino_Library.h"

class MotorUnit {
public:
    // Belt position control, shared by all four arms.  At start-up P, I and V come from the config file
    // (Maslow_Belt_PID_*); changing one at runtime applies it at once.
    struct Control {
        double p     = 300;  // PWM per mm of error
        double i     = 0;    // PWM per mm*s of error, built up only while the belts are under control
        double d     = 0;    // PWM per mm/s of velocity error (target velocity minus belt velocity)
        double v     = 0;    // feed-forward, PWM per mm/s of target velocity
        double bias  = 0;    // constant output toward reeling in: belt tension helps paying out and resists reeling in
        double preload = 0;  // mm, the belt is held this much shorter than its geometric target: stretches the belt into tension
        double preloadPay = 0;  // mm, extra preload applied on the payout direction only (faded in with |v|/split)
        double iMax  = 300;  // limit on the I term's PWM
        int    floor = 75;   // PWM that an output of 0 maps to (runAtPWM scales 0..1023 onto floor..1023)
        int    coast = 0;    // PWM deadband: outputs below this coast (high-Z) instead of taking the floor kick; 0 = off
        int    ramp  = 0;    // 1: low outputs use the continuous map (0->0, duty=|cmd| up to floor) instead of runAtPWM's 0->floor step; 0 = off
        double tauMs = 10;   // time constant of the filters on the target and belt velocities
        double split = 2;    // > 0: a separate I term for each belt direction, fully on above this target speed (mm/s); 0: one I term
    };
    static Control control;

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
    // 校准锁定参考采样时的阻尼位置保持（使用上一拍输出作为初值）。
    bool     recomputeCalibrationSamplingHold();
    // pull_tight(..., true) 判紧后保持输出非零时返回该值。
    uint16_t getCalibrationHoldPwm() const { return calibrationHoldPwm; }
    void     decompressBelt();
    void     driveOut(int speed);  // Drive motor outward at specified PWM speed (0-1023)
    bool     comply();
    bool     retract();
    bool     extend(double targetLength);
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
    DCMotor motor;
    double  setpoint                           = 0.0;
    double  _mmPerRevolution                   = 43.975;  //If the amount of belt extended is too long, this number needs to be bigger
    int     _stallThreshold                    = 25;      //The number of times in a row needed to trigger a warning
    int     _stallCurrent                      = 27;      //The current threshold needed to count
    int     _stallCount                        = 0;
    int     _numPosErrors                      = 0;  //Keeps track of the number of position errors in a row to detect a stall
    double  _lastPosition                      = 0.0;
    double  _commandPWM                        = 0;  //The last PWM duty cycle sent to the motor
    // Position control state (see recomputePID): target and belt velocities, filtered, from
    // successive encoder reads; the I term's PWM; when the PID last ran
    unsigned long _velMicros      = 0;
    double        _velPosition    = 0;
    double        _velTarget      = 0;
    double        _beltVelocity   = 0;
    double        _targetVelocity = 0;
    double        _iTerm          = 0;
    double        _iDirection[2]  = { 0, 0 };  // split I terms (control.split): paying out, reeling in
    unsigned long _pidMicros      = 0;
    void          trackVelocity();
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
    // pull_tight(..., true) 判紧后持续施加的收带 PWM（0 表示无保力）。
    // 由 stop()/reset()/普通 pull_tight() 清除；重复调用 pull_tight(..., true) 幂等。
    uint16_t calibrationHoldPwm       = 0;
    MaslowCalibrationSamplingHold::Controller samplingHold;

    //comply variables
    unsigned long lastCallToComply  = millis();
    unsigned long lastCallToRetract = millis();
    uint32_t      lastRetractTraceMs = 0;  // 收带诊断限频。
    double        lastPosition      = getPosition();
    double        amtToMove         = 0.1;

    int beltSpeedCounter = 0;
};

#endif
