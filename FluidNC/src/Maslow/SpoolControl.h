// Derived from Maslow firmware, upstream/zzk f85995d5, MotorUnit.cpp/.h and Maslow.cpp.
// Copyright (c) 2024 Maslow CNC. See source files for license and restrictions.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace BeltMotion {
namespace Spool {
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
static constexpr int      SPOOL_HITS_TO_ENTER      = 3;       // 连续 3 窗才进入异常态
static constexpr uint32_t SPOOL_RECOVERY_TIMEOUT_MS = 15000;  // 空转回收超时兜底（给足重建时间）
static constexpr double   SPOOL_FREEREEL_PWM       = 150.0;   // 放带空转时仅保留小助力克服盘摩擦
static constexpr double   SPOOL_PROBE_LEVELS[]     = {150.0, 250.0, 350.0, 450.0};  // 阶梯试探档位
static constexpr int      SPOOL_PROBE_LEVEL_COUNT  = 4;
static constexpr uint32_t SPOOL_PROBE_INTERVAL_MS  = 80;      // 每档一窗，逐档试探
static constexpr int      SPOOL_EXIT_MOVE_HITS     = 2;       // 退出空转需连续 2 窗带子持续被拉出
static constexpr double   SPOOL_ROLE_DTGT_MM       = 0.10;     // 评估窗内判定放/收角色的带长需求门槛
static constexpr double   SPOOL_SLOW_DTGT_MM       = 0.15;     // 判定放带能力不足的最小几何需求
static constexpr double   SPOOL_SLOW_EFF           = 0.80;    // 实际出带/几何需求低于该比值视为能力不足
static constexpr double   SPOOL_SLOW_EFF_EXIT      = 0.90;    // 恢复效率滞回门槛
static constexpr int      SPOOL_SLOW_HITS          = 3;       // 连续 3 窗才进入能力不足
static constexpr double   SPOOL_DEBT_LIMIT_MM      = 5.0;     // 放带欠账超过该值判定盘口失稳，压低助力
static constexpr double   SPOOL_DEBT_CLEAR_MM      = 3.0;     // 欠账消化到该值以内才允许退出 PayOutSlow
static constexpr double   SPOOL_DEBT_CAP_PWM       = 160.0;   // 欠账期间保留小助力维持盘口咬合，禁止完全断电
static constexpr double   SPOOL_DEBT_STABLE_MM     = 0.3;     // 连续评估窗欠账增量小于该值视为不再扩大
static constexpr double   SPOOL_TAKEUP_ERROR_MM    = 3.0;     // 收带松弛回收的误差门槛
static constexpr double   SPOOL_TAKEUP_YIELD_PWM   = 600.0;   // 让步期收带方向输出上限（绝对值，由全局协调器启用）

// 只读取本轮编码器、电流和位置环结果，不直接访问硬件。正放负收。
struct Axis {
    enum class SpoolState : uint8_t {
        Normal       = 0,
        PayOutSlack  = 1,  // 放带轴：高 PWM + 低电流 + 带长不变（盘空转）
        TakeUpSlack  = 2,  // 收带轴：低电流空转，正在回收松弛
        StallHighR   = 3,  // 收带轴：高阻堵转（仅诊断，不豁免保护）
        PayOutSlow   = 4   // 放带轴：带在动但出带速率明显低于几何需求
    };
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
    bool       spoolProbeActive = false;
    bool initialized = false;
    double demand = 0;  // 最近完整评估窗的目标增量，不用窗内残差判断收放角色
    double extraTrim = 0;
    uint32_t loadedSince = 0, lastLoadSample = 0;
    bool overloaded = false;
    double loadBaseline = 0;

    // 仅水平运动。饱和伴随持续失跟才降速，短时换向和单点误差不触发。
    int loadRisk(uint32_t now, double error, int pwm) {
        if (now - lastLoadSample > 100U) overloaded = false;
        lastLoadSample = now;
        const bool pulling = pwm <= -950 || (spoolTakeupLimitPwm < 0 && pwm <= -590);
        const bool blocked = error <= -5 && pwm >= 150 && spoolPayoutDebt >= SPOOL_DEBT_LIMIT_MM;
        if (!(pulling && error >= 4) && !blocked) {
            overloaded = false;
            return 0;
        }
        if (!overloaded) {
            loadedSince = now;
            loadBaseline = std::fabs(error);
            overloaded = true;
        }
        const uint32_t held = now - loadedSince;
        if (held >= 2000U && std::fabs(error) >= 10) return 3;
        if (held >= 5000U && std::fabs(error) >= loadBaseline - .5) return 3;
        return held >= 320U ? 2 : 0;
    }

    void updateTrim(uint32_t now, double distanceOverShortest, double gap, double adc, bool enabled) {
        // 目标落后、负载上升或协调让步时不能追加收带力。仅在有持续运动需求时补偿。
        if (!enabled || spoolState != SpoolState::Normal || spoolTakeupLimitPwm < 0 ||
            spoolPayoutDebt >= 2 || gap >= 1.5 || adc >= SPOOL_ADC_SLACK ||
            (demand > 0 && spoolEffValid && spoolPayoutEff < SPOOL_SLOW_EFF)) {
            extraTrim = 0;
            return;
        }
        const double far = std::max(0., std::min(60., (distanceOverShortest - 100.) * .2));
        const double light = std::max(0., std::min(1., (SPOOL_ADC_SLACK - adc) / 120.));
        const double margin = std::min(1., (1.5 - gap) / .5);
        const double goal = std::fabs(demand) > SPOOL_ROLE_DTGT_MM ? far * light * margin : 0.;
        const double step = driveActive ? .15 * std::min<uint32_t>(now - driveTime, 15U) : 0.;
        extraTrim += std::max(-2 * step, std::min(step, goal - extraTrim));
    }
    uint32_t driveTime = 0;
    bool driveActive = false;

    // 窗口限幅之后仅限制增力速度。减力立即生效，反向先回零，不能跨过新上限。
    // 复用 Tracker 既有的 5/12 PWM 每毫秒斜率与 15 ms 时间封顶。
    int pacedDrive(uint32_t now, int previous, double limited, double gap) {
        const uint32_t dt = driveActive ? std::min<uint32_t>(now - driveTime, 15U) : 5U;
        driveTime = now;
        driveActive = true;
        if (!std::isfinite(limited) || !std::isfinite(gap)) return 0;
        const int desired = static_cast<int>(std::max(-1023.0, std::min(1023.0, limited)));
        if (desired == 0 || (previous < 0 && desired > 0) || (previous > 0 && desired < 0)) return 0;
        // 跟随误差从 2 到 3 mm 时，输出增长上限从 5 逐渐升至 12 PWM/ms。
        const double blend = std::min(1.0, std::max(0.0, std::fabs(gap) - 2.0));
        const int step = static_cast<int>((5.0 + 7.0 * blend) * dt);
        return desired > 0 ? std::min(desired, previous + step) : std::max(desired, previous - step);
    }

    const char* name() const {
        switch (spoolState) {
            case SpoolState::PayOutSlack: return "PayOutSlack";
            case SpoolState::TakeUpSlack: return "TakeUpSlack";
            case SpoolState::StallHighR:  return "StallHighR";
            case SpoolState::PayOutSlow:  return "PayOutSlow";
            default:                      return "Normal";
        }
    }

    double command(uint32_t now, double pos, double setpoint, double adc, double raw,
                   double distanceOverShortest = 0, bool enableTrim = false, bool fault = false) {
        spoolRawPWM = raw;
        evaluate(now, pos - setpoint, pos, setpoint, adc);
        updateTrim(now, distanceOverShortest, setpoint - pos, adc, enableTrim);
        const double baseDrive = raw - MOTION_PRELOAD_PWM;
        // 故障线有效时只允许减少多余的正向助推，禁止追加收带力或反转。
        if (fault) extraTrim = std::min(extraTrim, std::max(0., baseDrive));
        double drive = baseDrive - extraTrim;
        double payoutCap = SPOOL_PAYOUT_CAP_MIN;
        if (spoolEffValid && spoolPayoutEff >= SPOOL_PAYOUT_EFF_HIGH) {
            payoutCap = SPOOL_PAYOUT_CAP_MAX;
        } else if (spoolEffValid && spoolPayoutEff > SPOOL_PAYOUT_EFF_LOW) {
            const double ratio = (spoolPayoutEff - SPOOL_PAYOUT_EFF_LOW) /
                                 (SPOOL_PAYOUT_EFF_HIGH - SPOOL_PAYOUT_EFF_LOW);
            payoutCap = SPOOL_PAYOUT_CAP_MIN + ratio * (SPOOL_PAYOUT_CAP_MAX - SPOOL_PAYOUT_CAP_MIN);
        }
        spoolLastPayoutCap = payoutCap;
        if (drive > payoutCap) {
            drive = payoutCap;
        }
        // 2) 已进入放带空转：常态小助力，试探窗内按阶梯档位短暂加力尝试把带子拉出
        //    收带侧仅在其他轴欠量过大时由协调器限制，不按单次电流采样让步。
        if (spoolState == SpoolState::PayOutSlack) {
            const double slackCap = spoolProbeActive
                                        ? SPOOL_PROBE_LEVELS[std::min(spoolProbeStep, SPOOL_PROBE_LEVEL_COUNT - 1)]
                                        : SPOOL_FREEREEL_PWM;
            if (drive > slackCap) {
                drive = slackCap;
            }
        }
        // 3) 放带欠账保护：压低本轴推带输出以免继续堆松弛，但必须保留小助力维持盘口咬合。
        //    完全断电会让带子只能靠被动拖拽放出，出带率低于几何需求，欠账只增不减并卡死。
        if (spoolPayoutDebt > SPOOL_DEBT_LIMIT_MM && drive > SPOOL_DEBT_CAP_PWM) {
            // 有持续位移且已跟上放带需求才允许恢复到基础上限，停转或低效仍限 160。
            const bool following = !fault && spoolState == SpoolState::Normal && spoolEffValid &&
                                   spoolPayoutEff >= SPOOL_SLOW_EFF_EXIT && spoolDebtStable &&
                                   spoolLastDeltaPos >= .9 * demand && adc < SPOOL_ADC_STALL;
            drive = std::min(drive, following ? SPOOL_PAYOUT_CAP_MIN : SPOOL_DEBT_CAP_PWM);
        }
        // 4) 收带让步限幅：全局协调器检测到放带轴欠账时，让收带轴允许带长暂时偏长，
        //    切断「放带欠账 → 收带满拽 → 差模拉偏工具头」的转化路径，避免四轴对峙。
        if (spoolTakeupLimitPwm < 0.0 && drive < spoolTakeupLimitPwm) {
            drive = std::max(spoolTakeupLimitPwm, -SPOOL_TAKEUP_YIELD_PWM);
        }
        return std::max(-1023.0, std::min(1023.0, drive));
    }

    void evaluate(uint32_t now, double positionError, double pos, double setpoint, double adc) {
        if (!initialized) {
            initialized = true;
            spoolLastEvalMs     = now;
            spoolLastEvalPos    = pos;
            spoolLastEvalTarget = setpoint;
            return;
        }
        // 累积低速小位移，方向反转后立即解除上一窗的收带让步和效率估计。
        const double partial = setpoint - spoolLastEvalTarget;
        if (partial * demand < 0 && std::fabs(partial) > SPOOL_ROLE_DTGT_MM) {
            demand = 0;
            spoolEffValid = false;
            spoolTakeupLimitPwm = 0;
            extraTrim = 0;
        }
        const uint32_t elapsed       = now - spoolLastEvalMs;
        const bool     targetChanged = std::fabs(partial) > SPOOL_SLOW_DTGT_MM;
        if (elapsed < SPOOL_EVAL_INTERVAL_MS ||
            (!targetChanged && elapsed < SPOOL_EVAL_STALE_MS)) {
            return;
        }
        spoolLastDeltaPos        = pos - spoolLastEvalPos;
        const double dTgt        = setpoint - spoolLastEvalTarget;  // 本窗几何要求的带长变化
        demand = dTgt;
        spoolLastEvalMs          = now;
        spoolLastEvalPos         = pos;
        spoolLastEvalTarget      = setpoint;

        const double rawPwm      = spoolRawPWM;
        const bool   lowCurrent  = adc < SPOOL_ADC_SLACK;
        // 低速累计到足够的目标位移，最迟 250 ms 结窗。门槛不低于约四个编码计数。
        const double moveFloor = std::max(.04, std::min(SPOOL_MIN_MOVE_MM, .30 * std::fabs(dTgt)));
        const bool   lowMove     = std::fabs(spoolLastDeltaPos) < moveFloor;
        // 角色由几何带长需求决定：放带轴 / 收带轴，不依赖 PWM 或 PID 参数
        const bool   wantPayout  = dTgt > SPOOL_ROLE_DTGT_MM;
        const bool   wantTakeup  = dTgt < -SPOOL_ROLE_DTGT_MM;
        // 放带效率 = 实际出带 / 几何需求；<1 表示带子被拉出的速度跟不上几何
        const bool   effUsable   = wantPayout && dTgt > SPOOL_SLOW_DTGT_MM;
        const double eff         = effUsable ? std::max(0.0, spoolLastDeltaPos / dTgt) : 1.0;
        // 小窗口的单次脉冲不能直接放开到 600 PWM。换向后不沿用上一段效率。
        if (effUsable) {
            const double sample = std::min(1.5, eff);
            spoolPayoutEff = spoolEffValid ? .6 * spoolPayoutEff + .4 * sample : std::min(.8, sample);
            spoolEffValid = true;
        } else {
            spoolEffValid = false;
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
                                  spoolLastDeltaPos > moveFloor) ? 1.0 : 0.0;
            spoolPayoutDebt = std::max(instantDebt, spoolPayoutDebt - decay);
        } else if (wantTakeup) {
            spoolPayoutDebt = std::max(0.0, spoolPayoutDebt + std::min(0.0, spoolLastDeltaPos));
        }
        // 误差已追平时释放历史欠量，避免低速停顿后持续限幅。
        if (std::fabs(positionError) < 1.) spoolPayoutDebt = 0.;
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
            spoolEffValid             = false;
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
            if (effUsable && lowCurrent && positionError < -1.5 &&
                spoolLastDeltaPos > moveFloor &&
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
            const bool movedOut = spoolLastDeltaPos > moveFloor;

            // 上一窗口试探脉冲若已把带子拉出 → 脱困成功，立即恢复自适应闭环
            if (spoolProbeActive) {
                spoolProbeActive = false;
                if (movedOut) {

                    leaveState();
                    return;
                }
            }
            // 退出滞回：连续 N 窗带子持续被拉出才退出，避免单窗毛刺造成 150/200 抖动
            if (movedOut) {
                if (++spoolMoveOutHits >= SPOOL_EXIT_MOVE_HITS) {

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

            }
            if (now - spoolStateSinceMs > SPOOL_RECOVERY_TIMEOUT_MS) {
                spoolRecoveryTimedOutFlag = true;
            }
            return;
        }

        if (spoolState == SpoolState::PayOutSlow) {

            // 带子彻底不动且低电流 → 升级为空转处理
            if (lowCurrent && lowMove && dTgt > SPOOL_SLOW_DTGT_MM) {
                if (++spoolPayOutHits >= SPOOL_HITS_TO_ENTER) {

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
            if (adc >= SPOOL_ADC_TIGHT || std::fabs(positionError) < SPOOL_TAKEUP_ERROR_MM || rawPwm >= -SPOOL_PWM_SAT) {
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
};

// 正常时预看 75 mm。故障信号有效时仍用原 150 mm 预看和原倍率曲线。
// 累积小位移，防止低速下每轮不足 0.05 mm 时永远不更新方向。
struct Geometry {
    double lastX = 0, lastY = 0, ratio = 0;
    bool valid = false;
    int cap = 100;
    void sample(double x, double y, const double* ax, const double* ay, bool fault = false) {
        if (!std::isfinite(x) || !std::isfinite(y)) { valid = false; cap = 40; return; }
        const double dx = x - lastX, dy = y - lastY;
        const double distance = std::hypot(dx, dy);
        if (!valid) { valid = true; lastX = x; lastY = y; return; }
        if (distance <= .05) return;
        lastX = x;
        lastY = y;
        const double ux = dx / distance, uy = dy / distance;
        ratio = 0;
        for (int k = 0; k < (fault ? 3 : 2); ++k) {
            for (int i = 0; i < 4; ++i) {
                const double vx = x + ux * (75 * k) - ax[i];
                const double vy = y + uy * (75 * k) - ay[i];
                const double len = std::hypot(vx, vy);
                if (len >= 1) ratio = std::max(ratio, (vx * ux + vy * uy) / len);
            }
        }
        const double threshold = fault ? .72 : .85;
        const int floorPct = fault ? 40 : 70;
        const double fraction = std::max(0., std::min(1., (ratio - threshold) / (1. - threshold)));
        cap = 100 - int(std::round(fraction * (100 - floorPct)));
    }
};

struct Coordinator {
    Axis axes[4];
    Geometry geometry;
    uint32_t lastChange = 0, normalSince = 0, degradedAt = 0;
    uint32_t timeoutAt[4] = {};
    bool timeoutSeen[4] = {};
    bool geoLimited = false, recovering = false, degraded = false;
    int percent = 100, source = -1;
    double worstDebt = 0;
    const char* reason = "normal";

    // 首次超时降速 5 s，同轴 30 s 内再次超时由调用方急停。
    bool timeout(int arm, uint32_t now) {
        const bool repeated = timeoutSeen[arm] && now - timeoutAt[arm] <= 30000U;
        timeoutAt[arm] = now;
        timeoutSeen[arm] = true;
        degradedAt = now;
        degraded = true;
        axes[arm].spoolRecoveryTimedOutFlag = false;
        // 给下一次恢复完整时间窗，不把一次连续故障的下一帧算作第二次。
        axes[arm].spoolStateSinceMs = now;
        return repeated;
    }

    void resetMotion() {
        for (auto& a : axes) a = {};
        geometry = {};
        recovering = geoLimited = false;
        lastChange = normalSince = 0;
        source = -1;
        worstDebt = 0;
        percent = 100;
        reason = "normal";
    }

    void update(uint32_t now, int followRisk = 0) {
        int faultCap = 100;
        const char* cause = "normal";
        source = -1;
        worstDebt = 0;
        bool pending = false;
        for (int i = 0; i < 4; ++i) {
            const Axis& a = axes[i];
            const double debt = a.spoolPayoutDebt;
            if (debt > worstDebt) { worstDebt = debt; source = i; }
            pending |= debt > 2 && !a.spoolDebtStable;
            const bool slack = a.spoolState == Axis::SpoolState::PayOutSlack;
            const bool slow = a.spoolState == Axis::SpoolState::PayOutSlow;
            const bool rebuild = debt > SPOOL_DEBT_LIMIT_MM && !a.spoolDebtStable;
            if (!slack && !slow && debt <= SPOOL_DEBT_LIMIT_MM) continue;
            int pct = slow ? int(std::round(90 * std::min(1.2, a.spoolPayoutEff))) : 60;
            if (rebuild) pct = std::min(pct, int(std::round(100 - 8 * debt)));
            pct = std::max(40, std::min(100, pct));
            if (pct < faultCap) {
                faultCap = pct;
                cause = rebuild ? "debt" : slow ? "slow" : slack ? "slack" : "debt";
            }
        }
        for (int i = 0; i < 4; ++i) {
            const bool yield = worstDebt > SPOOL_DEBT_CLEAR_MM && i != source &&
                               axes[i].demand < -SPOOL_ROLE_DTGT_MM;
            axes[i].spoolTakeupLimitPwm = yield ? -SPOOL_TAKEUP_YIELD_PWM : 0;
        }
        if (degraded && now - degradedAt >= 5000U) degraded = false;
        int target = std::min(faultCap, geometry.cap);
        if (geometry.cap < faultCap) cause = "geo";
        if (worstDebt > 10) { target = std::min(target, 45); cause = "debt"; }
        // 保留本机跟随保护，统一取较低上限，不叠乘两个控制器的倍率。
        const int guard = followRisk >= 2 ? 40 : followRisk == 1 ? 70 : 100;
        if (guard < target) { target = guard; cause = "follow"; }
        if (degraded) { target = 40; cause = "timeout"; }
        // 异常上限立即生效。几何限速按 5% 分档，避免反复重算规划器。
        const bool healthy = !degraded && guard == 100 && faultCap == 100 && !pending && worstDebt <= 3;
        if (!healthy) geoLimited = false;
        if (healthy && target >= 70) target = (target / 5) * 5;
        if (target <= percent || !healthy) {
            recovering = false;
            if (target < percent) {
                percent = target;
                geoLimited = healthy;
                lastChange = now;
                reason = cause;
            }
            return;
        }
        // 允许从 70% 恢复到 85% 等中间值，不要求几何上限先回到 100%。
        if (!recovering) { normalSince = now; recovering = true; }
        if (now - normalSince >= (geoLimited ? 500U : 3000U) && now - lastChange >= 500U) {
            percent = std::min(target, percent + 10);
            lastChange = now;
            reason = "recover";
        }
    }
};
}  // namespace Spool
}  // namespace BeltMotion
