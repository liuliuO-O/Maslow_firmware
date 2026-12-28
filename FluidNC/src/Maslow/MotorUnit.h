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
#include "CalibrationSamplingHold.h"
#include "memory"
#include "SparkFun_I2C_Mux_Arduino_Library.h"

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
    // 绕线盘结构的运动控制：检测放带空转/收带松弛回收，并对放带方向限幅。
    enum class SpoolState : uint8_t {
        Normal       = 0,
        PayOutSlack  = 1,  // 放带轴：高 PWM + 低电流 + 带长不变（盘空转）
        TakeUpSlack  = 2,  // 收带轴：低电流空转，正在回收松弛
        StallHighR   = 3,  // 收带轴：高阻堵转（仅诊断，不豁免保护）
        PayOutSlow   = 4   // 放带轴：带在动但出带速率明显低于几何需求
    };
    double     recomputeMotionPID();
    SpoolState getSpoolState() const { return spoolState; }
    static const char* getSpoolStateName(SpoolState state);
    const char* getSpoolStateName() const { return getSpoolStateName(spoolState); }
    uint32_t   getSpoolStateMs() const {
        return spoolStateSinceMs == 0 ? 0 : (millis() - spoolStateSinceMs);
    }
    double     getSpoolRawPWM() const { return spoolRawPWM; }
    double     getSpoolDeltaPos() const { return spoolLastDeltaPos; }
    double     getSpoolPayoutCap() const { return spoolLastPayoutCap; }
    bool       isSpoolProbeActive() const { return spoolProbeActive; }
    int        getSpoolProbeCount() const { return spoolProbeCount; }
    int        getSpoolProbeStep() const { return spoolProbeStep; }
    double     getSpoolPayoutEff() const { return spoolPayoutEff; }
    double     getSpoolPayoutDebt() const { return spoolPayoutDebt; }
    bool       isSpoolDebtStable() const { return spoolDebtStable; }
    // 最近评估窗的几何带长需求增量（>0 放带需求 / <0 收带需求），供全局协调器判角色
    double     getSpoolDemandDelta() const { return setpoint - spoolLastEvalTarget; }
    // 收带让步限幅：全局协调器在放带轴欠账期间下发给收带轴（负值=收带方向输出上限）
    void       setSpoolTakeupLimit(double limitPwm) { spoolTakeupLimitPwm = limitPwm; }
    double     getSpoolTakeupLimit() const { return spoolTakeupLimitPwm; }
    // 让步期间累计"少收"的带长账目(mm)，限幅解除后随收带追回逐步冲抵
    double     getSpoolTakeupOffset() const { return spoolTakeupOffset; }
    bool       inSpoolSlackRecovery() const {
        return spoolState == SpoolState::PayOutSlack ||
               spoolState == SpoolState::TakeUpSlack ||
               spoolState == SpoolState::PayOutSlow;
    }
    bool       spoolRecoveryTimedOut() const { return spoolRecoveryTimedOutFlag; }
    void       clearSpoolRecoveryTimeout() { spoolRecoveryTimedOutFlag = false; }
    void       resetSpoolState();
    // 校准锁定参考采样时的阻尼位置保持（使用上一拍输出作为初值）。
    bool     recomputeCalibrationSamplingHold();
    // 空闲/暂停时的柔性带张力保持，以进入状态瞬间的实测位置为参考。
    bool     holdIdleReference(uint32_t now);
    void     resetIdleHold();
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
    // 绕线盘防松状态机：按固定窗口比较带子实际位移与输出/电流
    SpoolState spoolState                      = SpoolState::Normal;
    uint32_t   spoolStateSinceMs               = 0;
    uint32_t   spoolLastEvalMs                 = 0;
    double     spoolLastEvalPos                = 0.0;
    double     spoolLastEvalTarget             = 0.0;
    double     spoolLastDeltaPos               = 0.0;
    double     spoolRawPWM                     = 0.0;
    double     spoolPayoutEff                  = 1.0;
    bool       spoolEffValid                   = false;  // 是否已实测到有效放带窗
    double     spoolPayoutDebt                 = 0.0;    // 放带欠账(mm)：盘空转少放出的带长，反转时冻结待重建
    bool       spoolDebtStable                 = true;   // 最近评估窗欠账是否不再扩大
    int        spoolPayOutHits                 = 0;
    int        spoolTakeUpHits                 = 0;
    int        spoolStallHits                  = 0;
    int        spoolSlowHits                   = 0;
    bool       spoolRecoveryTimedOutFlag       = false;
    double     spoolLastPayoutCap              = 0.0;
    double     spoolTakeupLimitPwm             = 0.0;    // 全局协调器下发的收带方向输出上限（0=不限幅）
    double     spoolTakeupOffset               = 0.0;    // 让步期间累计少收的带长账目(mm)
    uint32_t   spoolLastProbeMs                = 0;
    int        spoolMoveOutHits                = 0;
    int        spoolProbeCount                 = 0;
    int        spoolProbeStep                  = 0;
    bool       spoolProbeActive                = false;
    void       applySpoolControl(uint32_t now, double positionError);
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
    MaslowCalibrationSamplingHold::Controller idleHoldController{180.0};
    bool     idleHoldActive           = false;

    //comply variables
    unsigned long lastCallToComply  = millis();
    unsigned long lastCallToRetract = millis();
    uint32_t      lastRetractTraceMs = 0;  // 收带诊断限频。
    double        lastPosition      = getPosition();
    double        amtToMove         = 0.1;

    int beltSpeedCounter = 0;
};

#endif
