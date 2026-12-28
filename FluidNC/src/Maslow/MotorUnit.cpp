// Copyright (c) 2024 Maslow CNC. All rights reserved.
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file with
// following exception: it may not be used for any reason by MakerMade or anyone with a business or personal connection to MakerMade

#include "MotorUnit.h"
#include <limits>
#include <algorithm>
#include "../Report.h"
#include "Maslow.h"
#include <cmath>

// 沿用官方 v1.26.0 PID 算法，Spider 首轮比例增益试调为 200。
#define P 200
#define I 0
#define D 0

// 绕线盘（spool）防松控制参数：
// 绕线盘放带必须靠外力拉出，接近极限位置且无外力时盘空转、带子堆在盘口。
// 根因是 Apply Tension 判紧后切回位置环，预紧几乎泄光（adc 700 → 35~97），
// 所以运动全周期叠加持续收带偏置保持四带张紧，同时把放带输出限制为小助力，
// 带子由其他三带的预紧张力几何拉出，禁止本轴满 PWM 主动推带堆松弛。
// 收带时若处于低电流空转（回收松弛），允许继续收带并把该轴从 50mm 位置误差保护中豁免，
// 直到电流上升（带子绷紧）或超时。
static constexpr double   MOTION_PRELOAD_PWM       = 200.0;   // 运动全周期持续收带偏置（负号=收带）
static constexpr double   SPOOL_PAYOUT_CAP_MIN     = 200.0;   // 放带效率不足时的保守上限：抑制空转堆松弛
static constexpr double   SPOOL_PAYOUT_CAP_MAX     = 600.0;   // 放带效率良好时的上限：保证高速大跨度放带能力
static constexpr double   SPOOL_PAYOUT_EFF_LOW     = 0.80;    // 放带效率低于该值压回保守上限
static constexpr double   SPOOL_PAYOUT_EFF_HIGH    = 0.95;    // 放带效率高于该值才放开到 MAX
static constexpr double   SPOOL_PWM_SAT            = 600.0;   // 收带侧判定需要大输出的阈值
static constexpr double   SPOOL_PAYOUT_DETECT_PWM  = 250.0;   // 放带空转判定的最小 PID 输出（TL 等中等助力空转也要抓到）
static constexpr double   SPOOL_ADC_SLACK          = 150.0;   // 低电流空转上限
static constexpr double   SPOOL_ADC_TIGHT          = 220.0;   // 收带绷紧滞回阈值
static constexpr double   SPOOL_ADC_STALL          = 500.0;   // 高阻堵转下限
static constexpr double   SPOOL_MIN_MOVE_MM        = 0.35;    // 评估窗口内带子几乎未动
static constexpr uint32_t SPOOL_EVAL_INTERVAL_MS   = 80;      // 评估窗最小间隔
static constexpr uint32_t SPOOL_EVAL_STALE_MS      = 250;     // 目标长时间不变时的兜底评估间隔
static constexpr double   SPOOL_EVAL_MIN_DTGT      = 0.05;    // 目标变化触发评估的门槛
static constexpr int      SPOOL_HITS_TO_ENTER      = 3;       // 连续 3 窗才进入异常态
static constexpr uint32_t SPOOL_RECOVERY_TIMEOUT_MS = 15000;  // 空转回收超时兜底（给足重建时间）
static constexpr double   SPOOL_FREEREEL_PWM       = 150.0;   // 放带空转时仅保留小助力克服盘摩擦
static constexpr double   SPOOL_PROBE_LEVELS[]     = {150.0, 250.0, 350.0, 450.0};  // 阶梯试探档位
static constexpr int      SPOOL_PROBE_LEVEL_COUNT  = 4;
static constexpr uint32_t SPOOL_PROBE_INTERVAL_MS  = 80;      // 每档一窗，逐档试探
static constexpr int      SPOOL_EXIT_MOVE_HITS     = 2;       // 退出空转需连续 2 窗带子持续被拉出
static constexpr double   SPOOL_ROLE_DTGT_MM       = 0.4;     // 评估窗内判定放/收角色的带长需求门槛
static constexpr double   SPOOL_SLOW_DTGT_MM       = 0.6;     // 判定放带能力不足的最小几何需求
static constexpr double   SPOOL_SLOW_EFF           = 0.80;    // 实际出带/几何需求低于该比值视为能力不足
static constexpr double   SPOOL_SLOW_EFF_EXIT      = 0.90;    // 恢复效率滞回门槛
static constexpr int      SPOOL_SLOW_HITS          = 3;       // 连续 3 窗才进入能力不足
static constexpr double   SPOOL_DEBT_LIMIT_MM      = 5.0;     // 放带欠账超过该值判定盘口失稳，压低助力
static constexpr double   SPOOL_DEBT_CLEAR_MM      = 3.0;     // 欠账消化到该值以内才允许退出 PayOutSlow
static constexpr double   SPOOL_DEBT_CAP_PWM       = 160.0;   // 欠账期间保留小助力维持盘口咬合，禁止完全断电
static constexpr double   SPOOL_DEBT_STABLE_MM     = 0.3;     // 连续评估窗欠账增量小于该值视为不再扩大
static constexpr double   SPOOL_TAKEUP_ERROR_MM    = 3.0;     // 收带松弛回收的误差门槛
static constexpr double   SPOOL_TAKEUP_YIELD_PWM   = 600.0;   // 让步期收带方向输出上限（绝对值，由全局协调器启用）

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

    positionPID.setPID(P, I, D);
    positionPID.setOutputLimits(-1023, 1023);
    log_info("Belt PID axis=" << encAddrLabel.c_str() << " P=" << P << " I=" << I << " D=" << D);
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

// Recomputes the PID and drives the output
double MotorUnit::recomputePID() {
    samplingHold.reset();
    resetIdleHold();
    _commandPWM = positionPID.getOutput(getPosition(), setpoint);

    motor.runAtPWM(_commandPWM);

    return _commandPWM;
}

const char* MotorUnit::getSpoolStateName(SpoolState state) {
    switch (state) {
        case SpoolState::PayOutSlack: return "PayOutSlack";
        case SpoolState::TakeUpSlack: return "TakeUpSlack";
        case SpoolState::StallHighR:  return "StallHighR";
        case SpoolState::PayOutSlow:  return "PayOutSlow";
        default:                      return "Normal";
    }
}

void MotorUnit::resetSpoolState() {
    spoolState                = SpoolState::Normal;
    spoolStateSinceMs         = 0;
    spoolLastEvalMs           = 0;
    spoolLastEvalPos          = 0.0;
    spoolLastEvalTarget       = 0.0;
    spoolLastDeltaPos         = 0.0;
    spoolRawPWM               = 0.0;
    spoolPayoutEff            = 1.0;
    spoolEffValid             = false;
    spoolPayoutDebt           = 0.0;
    spoolDebtStable           = true;
    spoolPayOutHits           = 0;
    spoolTakeUpHits           = 0;
    spoolStallHits            = 0;
    spoolSlowHits             = 0;
    spoolRecoveryTimedOutFlag = false;
    spoolLastPayoutCap        = 0.0;
    spoolTakeupLimitPwm       = 0.0;
    spoolTakeupOffset         = 0.0;
    spoolLastProbeMs          = 0;
    spoolMoveOutHits          = 0;
    spoolProbeCount           = 0;
    spoolProbeStep            = 0;
    spoolProbeActive          = false;
}

// 运动状态下的绕线盘感知控制：先算 PID，再按带子实际位移/电流判定状态并限幅。
// 仅由 Maslow_::recomputePID()（Jog/Cycle/Hold）调用；校准流程仍用普通 recomputePID()。
double MotorUnit::recomputeMotionPID() {
    samplingHold.reset();
    resetIdleHold();
    const double pos    = getPosition();
    const double err    = pos - setpoint;
    // spoolRawPWM 保留纯位置环输出，供状态机判断几何上是否要求大幅收/放带
    spoolRawPWM         = positionPID.getOutput(pos, setpoint);
    // 持续收带偏置：让四带在运动全周期都保持低而稳定的张力，避免放带侧掉进零张力死区
    _commandPWM         = spoolRawPWM - MOTION_PRELOAD_PWM;
    // 仅在 Cycle/Jog 更新绕线盘状态机；Idle/Hold 切换时立即清空状态，
    // 避免退出运动瞬间残留的 spoolRawPWM 误触发 PayOutSlack 且因不再评估而冻结。
    const bool motionRunning = (sys.state() == State::Cycle || sys.state() == State::Jog);
    if (motionRunning) {
        applySpoolControl(millis(), err);
    } else {
        resetSpoolState();
    }
    // 输出约束必须每个控制周期执行：applySpoolControl 只在评估窗更新状态，
    // 若把限幅放在窗口内，其余周期的 PID 满输出会绕过约束继续主动推带、堆松弛。
    // 1) 放带上限按实测效率闭环：效率越低越要压紧，避免误差越大越堆松弛。
    //    尚未实测到有效放带窗时保守取 MIN，确认出带顺畅才放开到 MAX。
    double payoutCap = SPOOL_PAYOUT_CAP_MIN;
    if (spoolEffValid && spoolPayoutEff >= SPOOL_PAYOUT_EFF_HIGH) {
        payoutCap = SPOOL_PAYOUT_CAP_MAX;
    } else if (spoolEffValid && spoolPayoutEff > SPOOL_PAYOUT_EFF_LOW) {
        const double ratio = (spoolPayoutEff - SPOOL_PAYOUT_EFF_LOW) /
                             (SPOOL_PAYOUT_EFF_HIGH - SPOOL_PAYOUT_EFF_LOW);
        payoutCap = SPOOL_PAYOUT_CAP_MIN + ratio * (SPOOL_PAYOUT_CAP_MAX - SPOOL_PAYOUT_CAP_MIN);
    }
    spoolLastPayoutCap = payoutCap;
    if (_commandPWM > payoutCap) {
        _commandPWM = payoutCap;
    }
    // 2) 已进入放带空转：常态小助力，试探窗内按阶梯档位短暂加力尝试把带子拉出
    //    收带侧不做电流退让：放带轴的带子靠收带侧牵引拽出，削弱收带会恶化放带能力
    if (spoolState == SpoolState::PayOutSlack) {
        const double slackCap = spoolProbeActive
                                    ? SPOOL_PROBE_LEVELS[std::min(spoolProbeStep, SPOOL_PROBE_LEVEL_COUNT - 1)]
                                    : SPOOL_FREEREEL_PWM;
        if (_commandPWM > slackCap) {
            _commandPWM = slackCap;
        }
    }
    // 3) 放带欠账保护：压低本轴推带输出以免继续堆松弛，但必须保留小助力维持盘口咬合。
    //    完全断电会让带子只能靠被动拖拽放出，出带率低于几何需求，欠账只增不减并卡死。
    if (spoolPayoutDebt > SPOOL_DEBT_LIMIT_MM && _commandPWM > SPOOL_DEBT_CAP_PWM) {
        _commandPWM = SPOOL_DEBT_CAP_PWM;
    }
    // 4) 收带让步限幅：全局协调器检测到放带轴欠账时，让收带轴允许带长暂时偏长，
    //    切断「放带欠账 → 收带满拽 → 差模拉偏工具头」的转化路径，避免四轴对峙。
    if (spoolTakeupLimitPwm < 0.0 && _commandPWM < spoolTakeupLimitPwm) {
        _commandPWM = std::max(spoolTakeupLimitPwm, -SPOOL_TAKEUP_YIELD_PWM);
    }
    motor.runAtPWM(_commandPWM);
    return _commandPWM;
}

void MotorUnit::applySpoolControl(uint32_t now, double positionError) {
    const double pos = getPosition();
    if (spoolLastEvalMs == 0) {
        spoolLastEvalMs     = now;
        spoolLastEvalPos    = pos;
        spoolLastEvalTarget = setpoint;
        return;
    }
    // 评估窗跟随 setpoint 变化触发，避免固定 80ms 时钟与约 100ms 位置更新节拍拍频错开，
    // 产生 dTgt=0 的空窗把连续异常计数清零（TL/BR 短暂空转漏判的直接原因）。
    const uint32_t elapsed       = now - spoolLastEvalMs;
    const bool     targetChanged = fabs(setpoint - spoolLastEvalTarget) > SPOOL_EVAL_MIN_DTGT;
    if (elapsed < SPOOL_EVAL_INTERVAL_MS ||
        (!targetChanged && elapsed < SPOOL_EVAL_STALE_MS)) {
        return;
    }
    spoolLastDeltaPos        = pos - spoolLastEvalPos;
    const double dTgt        = setpoint - spoolLastEvalTarget;  // 本窗几何要求的带长变化
    spoolLastEvalMs          = now;
    spoolLastEvalPos         = pos;
    spoolLastEvalTarget      = setpoint;
    const double adc         = getMotorCurrent();
    const double rawPwm      = spoolRawPWM;
    const bool   lowCurrent  = adc < SPOOL_ADC_SLACK;
    const bool   lowMove     = fabs(spoolLastDeltaPos) < SPOOL_MIN_MOVE_MM;
    // 角色由几何带长需求决定：放带轴 / 收带轴，不依赖 PWM 或 PID 参数
    const bool   wantPayout  = dTgt > SPOOL_ROLE_DTGT_MM;
    const bool   wantTakeup  = dTgt < -SPOOL_ROLE_DTGT_MM;
    // 放带效率 = 实际出带 / 几何需求；<1 表示带子被拉出的速度跟不上几何
    const bool   effUsable   = wantPayout && dTgt > SPOOL_SLOW_DTGT_MM;
    const double eff         = effUsable ? std::max(0.0, spoolLastDeltaPos / dTgt) : 1.0;
    if (effUsable) {
        spoolPayoutEff = eff;
        spoolEffValid  = true;
    }
    // 放带欠账：盘空转导致带子比几何目标少放出的量。
    // 放带阶段实时跟踪；转为收带后冻结并按实际收回量逐窗抵消，
    // 这样反转瞬间仍看得到此前的欠账，用于张力重建与全局倍率裁决。
    const double prevDebt = spoolPayoutDebt;
    if (wantPayout || (!wantTakeup && rawPwm > 0)) {
        const double instantDebt = std::max(0.0, setpoint - pos);
        // 出带效率恢复到滞回门槛以上且带子确实在动时按窗消化历史欠账。
        // 不再要求 lowCurrent：欠账期间保留小助力维持咬合，电流未必低于空转阈值。
        const double decay = (effUsable && eff >= SPOOL_SLOW_EFF_EXIT &&
                              spoolLastDeltaPos > SPOOL_MIN_MOVE_MM) ? 1.0 : 0.0;
        spoolPayoutDebt = std::max(instantDebt, spoolPayoutDebt - decay);
    } else if (wantTakeup) {
        spoolPayoutDebt = std::max(0.0, spoolPayoutDebt + std::min(0.0, spoolLastDeltaPos));
    }
    spoolDebtStable = (spoolPayoutDebt <= prevDebt + SPOOL_DEBT_STABLE_MM);

    // 收带让步记账：限幅生效期间累计"少收量"（要求收 |dTgt| 实际只收 |dpos|）；
    // 限幅解除后收带追回目标时，每窗多收的量用于冲抵账目，最终归零。
    if (spoolTakeupLimitPwm < 0.0 && wantTakeup) {
        spoolTakeupOffset += std::max(0.0, spoolLastDeltaPos - dTgt);
    } else if (spoolTakeupLimitPwm >= 0.0 && spoolTakeupOffset > 0.0 && wantTakeup &&
               spoolLastDeltaPos < dTgt) {
        spoolTakeupOffset = std::max(0.0, spoolTakeupOffset + (spoolLastDeltaPos - dTgt));
    }

    auto enterState = [&](SpoolState next) {
        spoolState                = next;
        spoolStateSinceMs         = now;
        spoolRecoveryTimedOutFlag = false;
        spoolPayOutHits           = 0;
        spoolTakeUpHits           = 0;
        spoolStallHits            = 0;
        spoolSlowHits             = 0;
        spoolMoveOutHits          = 0;
        spoolProbeCount           = 0;
        spoolProbeActive          = false;
        spoolDebtStable           = true;
        // 下一评估窗立即发第一档 150，逐档试探
        spoolProbeStep            = next == SpoolState::PayOutSlack ? SPOOL_PROBE_LEVEL_COUNT - 1 : 0;
        spoolLastProbeMs          = now - SPOOL_PROBE_INTERVAL_MS;
    };
    auto leaveState = [&]() {
        spoolState                = SpoolState::Normal;
        spoolStateSinceMs         = 0;
        spoolRecoveryTimedOutFlag = false;
        spoolPayOutHits           = 0;
        spoolTakeUpHits           = 0;
        spoolStallHits            = 0;
        spoolSlowHits             = 0;
        spoolMoveOutHits          = 0;
        spoolProbeCount           = 0;
        spoolProbeStep            = 0;
        spoolProbeActive          = false;
        spoolPayoutEff            = 1.0;
        spoolDebtStable           = true;
    };

    if (spoolState == SpoolState::Normal) {
        // 放带轴空转：几何要求放带 + 足够推带输出（含 TL 中等助力）+ 低电流 + 带长不变
        if (effUsable && rawPwm > SPOOL_PAYOUT_DETECT_PWM && lowCurrent && lowMove) {
            if (++spoolPayOutHits >= SPOOL_HITS_TO_ENTER) {
                enterState(SpoolState::PayOutSlack);
                return;
            }
        } else {
            spoolPayOutHits = 0;
        }
        // 放带轴能力不足：带在动但出带速率明显低于几何需求；或欠账已攒到阈值
        // （欠账通道只需 1 窗，避免像 B 段那样等 e 攒到 −12mm 才被动暴露）
        if (wantPayout && dTgt > SPOOL_SLOW_DTGT_MM && lowCurrent &&
            spoolLastDeltaPos > SPOOL_MIN_MOVE_MM &&
            (eff < SPOOL_SLOW_EFF || spoolPayoutDebt > SPOOL_DEBT_LIMIT_MM)) {
            if (++spoolSlowHits >= (spoolPayoutDebt > SPOOL_DEBT_LIMIT_MM ? 1 : SPOOL_SLOW_HITS)) {
                enterState(SpoolState::PayOutSlow);
                return;
            }
        } else {
            spoolSlowHits = 0;
        }
        // 收带轴松弛回收：几何要求收带 + 低电流 + 带长误差偏大
        if (wantTakeup && rawPwm < -SPOOL_PWM_SAT && lowCurrent && positionError > SPOOL_TAKEUP_ERROR_MM) {
            if (++spoolTakeUpHits >= SPOOL_HITS_TO_ENTER) {
                enterState(SpoolState::TakeUpSlack);
                return;
            }
        } else {
            spoolTakeUpHits = 0;
        }
        // 收带轴高阻堵转：高电流 + 带子不动（仅诊断，不豁免保护）
        if (wantTakeup && rawPwm < -SPOOL_PWM_SAT && adc > SPOOL_ADC_STALL && lowMove) {
            if (++spoolStallHits >= SPOOL_HITS_TO_ENTER) {
                enterState(SpoolState::StallHighR);
                return;
            }
        } else {
            spoolStallHits = 0;
        }
        return;
    }

    if (spoolState == SpoolState::PayOutSlack) {
        // 实际限幅在 recomputeMotionPID() 每周期执行；这里负责阶梯试探、滞回退出与超时标记。
        const bool movedOut = spoolLastDeltaPos > SPOOL_MIN_MOVE_MM;
        const String label  = Maslow.axis_id_to_label(_encoderAddress);
        // 上一窗口试探脉冲若已把带子拉出 → 脱困成功，立即恢复自适应闭环
        if (spoolProbeActive) {
            spoolProbeActive = false;
            if (movedOut) {
                log_info("SPOOLDIAG escape axis=" << label.c_str() << " reason=probe"
                         << " e=" << positionError << " pwm=" << _commandPWM << " adc=" << adc
                         << " dpos=" << spoolLastDeltaPos << " probes=" << spoolProbeCount
                         << " dur=" << (now - spoolStateSinceMs) << "ms");
                leaveState();
                return;
            }
        }
        // 退出滞回：连续 N 窗带子持续被拉出才退出，避免单窗毛刺造成 150/200 抖动
        if (movedOut) {
            if (++spoolMoveOutHits >= SPOOL_EXIT_MOVE_HITS) {
                log_info("SPOOLDIAG escape axis=" << label.c_str() << " reason=move"
                         << " e=" << positionError << " pwm=" << _commandPWM << " adc=" << adc
                         << " dpos=" << spoolLastDeltaPos << " probes=" << spoolProbeCount
                         << " dur=" << (now - spoolStateSinceMs) << "ms");
                leaveState();
                return;
            }
        } else {
            spoolMoveOutHits = 0;
        }
        // 几何不再要求放带，或推带输出已降到空转判定门槛以下 → 恢复正常闭环
        if (!wantPayout || rawPwm < SPOOL_PAYOUT_DETECT_PWM) {
            leaveState();
            return;
        }
        // 阶梯试探：150→250→350→450 逐档循环，每档一窗；有响应即停并退出
        if (now - spoolLastProbeMs >= SPOOL_PROBE_INTERVAL_MS) {
            spoolLastProbeMs = now;
            spoolProbeActive = true;
            spoolProbeStep   = (spoolProbeStep + 1) % SPOOL_PROBE_LEVEL_COUNT;
            ++spoolProbeCount;
            log_info("SPOOLDIAG probe axis=" << label.c_str()
                     << " step=" << spoolProbeStep
                     << " pwm=" << SPOOL_PROBE_LEVELS[spoolProbeStep]
                     << " e=" << positionError << " adc=" << adc
                     << " dpos=" << spoolLastDeltaPos << " dur=" << (now - spoolStateSinceMs) << "ms");
        }
        if (now - spoolStateSinceMs > SPOOL_RECOVERY_TIMEOUT_MS) {
            spoolRecoveryTimedOutFlag = true;
        }
        return;
    }

    if (spoolState == SpoolState::PayOutSlow) {
        const String label = Maslow.axis_id_to_label(_encoderAddress);
        // 带子彻底不动且低电流 → 升级为空转处理
        if (lowCurrent && lowMove && dTgt > SPOOL_SLOW_DTGT_MM) {
            if (++spoolPayOutHits >= SPOOL_HITS_TO_ENTER) {
                log_info("SPOOLDIAG escalate axis=" << label.c_str()
                         << " from=PayOutSlow to=PayOutSlack e=" << positionError
                         << " adc=" << adc << " t=" << now);
                enterState(SpoolState::PayOutSlack);
                return;
            }
        } else {
            spoolPayOutHits = 0;
        }
        // 出带效率恢复且欠账不再扩大，或几何不再要求放带 → 连续 2 窗后退出。
        // 长放带路径在反转前不可能把 debt 清零，不能以 debt<=阈值 作为唯一退出条件。
        const bool debtRecovering = spoolDebtStable || spoolPayoutDebt <= SPOOL_DEBT_CLEAR_MM;
        if (!wantPayout || (eff >= SPOOL_SLOW_EFF_EXIT && debtRecovering)) {
            if (++spoolMoveOutHits >= SPOOL_EXIT_MOVE_HITS) {
                log_info("SPOOLDIAG escape axis=" << label.c_str() << " reason=eff"
                         << " eff=" << eff << " e=" << positionError
                         << " dur=" << (now - spoolStateSinceMs) << "ms");
                leaveState();
                return;
            }
        } else {
            spoolMoveOutHits = 0;
        }
        if (now - spoolStateSinceMs > SPOOL_RECOVERY_TIMEOUT_MS) {
            spoolRecoveryTimedOutFlag = true;
        }
        return;
    }

    if (spoolState == SpoolState::TakeUpSlack) {
        // 允许满输出收带回收松弛；等待电流上升（带子绷紧）或误差回落
        if (adc >= SPOOL_ADC_TIGHT || fabs(positionError) < SPOOL_TAKEUP_ERROR_MM || rawPwm >= -SPOOL_PWM_SAT) {
            leaveState();
            return;
        }
        if (now - spoolStateSinceMs > SPOOL_RECOVERY_TIMEOUT_MS) {
            spoolRecoveryTimedOutFlag = true;
        }
        return;
    }

    if (spoolState == SpoolState::StallHighR) {
        // 高阻堵转只做标记，输出与保护逻辑保持原样
        if (adc < SPOOL_ADC_STALL || !lowMove) {
            leaveState();
        }
    }
}

// 锁定参考采样保持：阻尼位置反馈，输出连续、带斜率限制、最小驱动补偿，
// 使用上一拍保持输出作为初值，避免切入时力矩跳变。
bool MotorUnit::recomputeCalibrationSamplingHold() {
    resetIdleHold();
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

// 空闲/暂停时维持低幅带张力：不沿用运动时的旧目标（避免停机瞬间猛拉），
// 而是以进入该状态瞬间的实测带长为参考，用阻尼环 + 恒定微收带偏置柔性保持。
// 位置环负责抵消偏置带来的缓慢位移，偏置负责防止高阻滑行导致带子松弛。
void MotorUnit::resetIdleHold() {
    idleHoldActive = false;
    idleHoldController.reset();
}

bool MotorUnit::holdIdleReference(uint32_t now) {
    if (!encoderFeedbackFresh(now)) {
        stop();
        return false;
    }
    if (!idleHoldActive) {
        setpoint = getPosition();
        positionPID.reset();
        idleHoldController.reset();
        resetSpoolState();  // 切入空闲柔性保持时清空绕线盘状态，避免旧状态冻结
        idleHoldActive = true;
    }
    if (!idleHoldController.update(now, getPosition(), setpoint, _commandPWM)) {
        stop();
        return false;
    }
    constexpr double idlePreloadPWM = 60.0;   // 负号 = 收带方向
    constexpr double idleMaxPWM     = 200.0;
    const double     drive = std::max(-idleMaxPWM, std::min(idleMaxPWM, idleHoldController.output() - idlePreloadPWM));
    _commandPWM = std::lround(drive);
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
    resetSpoolState();
    resetIdleHold();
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
    positionPID.reset();
    resetSpoolState();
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
