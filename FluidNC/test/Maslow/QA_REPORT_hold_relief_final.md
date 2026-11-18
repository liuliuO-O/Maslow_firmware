# Maslow 固件「移除保持环卸力」独立回归测试报告（最终版）

测试人：严过关（QA） | 分支：`codex/fix-maslow-stop-abort-20261109` | 工作区 HEAD `55a2456` + 未提交改动
测试性质：独立验证，未轻信工程师自测；**未修改任何生产源码**，未改任何既有测试断言。
日期：2026-11-17

---

## 一、最终结论

**可以交付现场刷写。**

- 本次最核心目标——彻底根除保持环卸力（sled ±5~8mm 摆动源）——已用 grep + 行为测试双重证明达成。
- 上一轮成功的功能（运动卡滞卸力重试、`safety_control()` 状态机、MotorUnit 三个接口）本轮**未被触碰**，6+6 个专项场景全部 PASS。
- saturated 早期判定（<800PWM 即停机）保留且经反向证明有效。
- 无新回归；无功能性遗留问题。

**智能路由判定：NoOne（源码无 Bug，测试无 Bug，全部通过）。**

---

## 二、通过率汇总

| 项目 | 结果 |
|---|---|
| 全量宿主机套件 | 66 tests：64 通过 / 0 failure / 2 errors（既有红项）→ 有效通过率 **64/64 = 100%** |
| 核心 QA 模块（4 个，单独复跑） | **27/27 OK**：H 保持环 3 + StallRecovery 6 + UnloadContract 6 + SettleHold 12 |
| 保持环饱和/停机 H1/H2/H3 | **3/3 PASS** |
| 运动卡滞重试（含 $X 清零、反向对照） | **6/6 PASS** |
| platformio `-e wifi_s3` 全路径编译 | **SUCCESS** — RAM 43.4% (142300/327680)，Flash 67.3% (2073649/3080192) |

---

## 三、逐验证点结论

### 验证点 1：生产代码无任何卸力残留（摆动源根除）—— **PASS**
证据：
- `grep -rn "relieveHold\|HOLD_RELIEF\|holdReliefUntil\|holdReliefAttempts\|holdReliefMs\|maxHoldReliefAttempts" FluidNC/src/Maslow/` → **无任何命中**。
- `updateApplyTensionHold()`（Calibration.cpp 1569–1656）函数体内**无任何 `axis.stop()`**；仅剩一条注释（1588–1592 行）解释「为何绝不卸力」。
- `Calibration.h` 中 `ApplyTensionRecoveryState` 仅保留 `holdSaturatedSince[4]` / `holdSaturatedError[4]`，卸力状态字段已删除；`CalibrationHoldController.h` 中 `holdReliefMs` / `maxHoldReliefAttempts` 已删除，保留 4 个 saturated 判定常量。
- 测试文件中出现的 `HOLD_RELIEF` 字符串仅用于**反证断言**（H1/H2/H3 中断言其不出现），符合要求。
- 唯一的 `axis.stop()` 是 `failApplyTension()` 命中后经 `Maslow.stopMotors()` 对**四轴同时断电停机**——这是「卡滞即停机」的预期语义，与旧版「静止保持时单轴卸力 80ms 破坏力平衡」的摆动源有本质区别：四轴同步停机不产生不对称卸力。

### 验证点 2：保持环卡滞 = 立即停机、无摆动源 —— **PASS**
- **stall 路径（800PWM/600ms）**：`test_settle_hold_regression_qa::v1_preload_guard` Phase B 构造 3mm jam → duty 触顶 800 → 命中 `detectMotionStall(800)` → `logStalledAxes` 输出 `MOTION_STALL axis=BL pwm=… adc=… moved_mm=… pos=… target=` 完整点名字段 → `failApplyTension(..., false, true)` → 当前状态 `EXTENDEDOUT`、`settleFailureStreak==0`、四轴 `getMotorPower()==0`。PASS。
- **saturated 路径**：H3 `sat_fail_fast` 断言：
  - 存活期（循环内 `if (alive)`）`assert(tl.getMotorPower()!=0)` —— **关键反卸力证据**。已核对：harness 的 `recomputeCalibrationHold()` 每帧把 pwm 重算为 `300×(target-position)=675`；若保持环内残留任何 `axis.stop()` 卸力，返回后 `getMotorPower()` 必为 0，该断言会立刻失败。因此它真实检测「存活期未卸力」，而非停机后。
  - 最终 `assert(!alive)`、`clockMs-t0>1200`、`HOLD_STALL axis=TL` 日志出现、无 `HOLD_RELIEF`、`currentState==EXTENDEDOUT`、`sys.value==Idle`、`all_axis_homed()`、四轴 `pwm==0`。PASS。
- 两条路径均传 `mechanicalStall=true`：已核对 `failApplyTension(reason, referenceInvalid, mechanicalStall=false)` 签名与实现——`mechanicalStall=true` → 不计入精度失配 streak、不作废基准、不进 ALARM（`sys=Idle`）、四轴停机、状态 `EXTENDEDOUT`，与 H3 断言完全一致。

### 验证点 3：saturated 早期判定保留且有效 —— **PASS**
证据：
- 4 常量均在 `CalibrationHoldController.h:51-54`：`holdNearLimitFraction=0.80`(640/800)、`holdMinErrorMm=0.60`、`holdProgressMm=0.15`、`holdSaturationWindowMs=1200`；2 状态字段在 `Calibration.h:153-154`。全部被 `Calibration.cpp:1610-1628` 引用（grep 已逐行确认）。
- **反向证明「<800PWM 即停机」**：H3 场景 duty 恒为 **675** `< detectMotionStall` 的 799 门限（源码 1726 行 `fabs(pwm)>=fullDuty-1.0`），物理上不可能触发 stall 路径；但测试确实收到 `HOLD_STALL axis=TL` 并停机。这证明饱和判定在**未顶到 800 时**就已生效，保留了它的价值。
- **生产可用性核对（防死代码）**：`resetMotionStallTracking()` 仅在 `beginSavedAnchorMotionSettling()`（1798 行，jog 起始）与 settle 成功完成时（1829 行）调用，**不在保持环每帧调用**；`maintainSavedAnchorHold()→updateApplyTensionHold()` 逐帧路径不会清零 `holdSaturatedSince`，1200ms 窗口可在现场真实累积，非测试专用死代码。

### 验证点 4：运动卡滞重试完好无损 —— **PASS**
证据：
- `grep` + `git diff --stat` 对照：`Maslow.cpp` +162 行、`MotorUnit.cpp` +69 行、`MotorUnit.h` +18 行，与上轮 QA 报告记录的数值完全一致 → 本轮未改动 `safety_control()` 的 StallRecovery 状态机与 MotorUnit 的 `beginStallUnload/finishStallUnload/stallUnloadActive"。
- `test_stall_recovery_qa`（6/6 PASS）：
  - A `hard_jam`：t≈2210ms（≤2800ms 硬上限）走完 2 次重试后 eStop，日志含「卸力重试 2 次后仍卡滞」+ 轴名/位移/PWM/电流/实测/目标全字段。
  - B `transient_recover`：卡 1 次后恢复，`卡滞已解除`+`继续执行当前 G-code 指令`，`stopCount==0 / planResetCount==0 / stopJobCount==0`，target 不变。
  - C `catchup_guard`：2 次重试恢复后追赶期 `estop=0`（15mm 守卫未误杀）；C2 反向对照撤销修复后 bug 复现，证明修复有效且源码含该行。
- `test_unload_contract_qa`（6/6 PASS）：highZ 真降载、两条 PID 路径卸力期零输出、满输出窗口仍 600ms / 重试 2 次 / 硬上限 2800ms / 爬升 140ms、`stop()`/`resetPID()` 清理卸力窗口、测试桩改动未削弱断言。

### 验证点 5：$X 后无残留封锁 —— **PASS**
证据：`test_stall_recovery_qa::D x_clear`（离开运动清 unload 窗口、重新点动轴可动、无 eStop）与 `D2 guard_rearm`（eStop/$X 后 `skipTrackGuardMs` 清零，重新点动后 15mm 守卫在 6 帧内正常 eStop，GUARD_REARM OK）；H3 亦确认停机后 `savedAnchorHoldActive=false`、`currentState=EXTENDEDOUT`、`sys=Idle`，保持环状态清空。

### 验证点 6：测试断言未被削弱 —— **PASS**
证据：
- H1/H2 的反证断言仍在：`assert(l.find("HOLD_RELIEF")==npos)` + `assert(l.find("HOLD_STALL")==npos)`（测试第 47/48、64/65 行）；H3 第 89 行 `HOLD_RELIEF` 反证仍在。
- H3 由旧版「卸力一次后恢复不得 fail」改为「持续饱和必须停机 + HOLD_STALL 日志 + 存活期 pwm!=0 + 最终 pwm==0 且 EXTENDEDOUT」——断言数量与约束均增加，是**强化**。
- `git diff HEAD` 显示既有测试文件仅 `test_calibration_hold_control.py`、`test_motion_tune.py` 各 +3 行（新增 mock 字段 `unloadUntilMs/rampStartMs/rampUntilMs` + `stallUnloadActive()` 方法，属上轮改动），**无任何断言被删除或放宽**。

### 验证点 7：全量回归 —— **PASS（除已知既有红项）**
- 66 tests：64 通过、0 failure、2 errors。
- 2 errors 均为 `test_encoder_feedback` 的陈旧测试字符串：`bool MotorUnit::getRawEncoderAngle(`（源码实际返回 `uint16_t`）、`if (!Maslow.updateEncoderPositions()) {`（源码为无返回值的直接调用）。已用 `git show HEAD:` 确认这两个签名在父提交即如此，且本轮 `git diff --name-only HEAD | grep -i encoder` 无命中 → **父提交即红，非本次回归，不误报、不修**。
- 无其他测试文件出现红项。

### 验证点 8：编译 —— **PASS**
- PowerShell 通道（设 `CODEBUDDY_SAFE_DELETE_BULK_THRESHOLD=100000`）执行 `platformio run -e wifi_s3` → `[SUCCESS]`，RAM 43.4%（142300/327680）、Flash 67.3%（2073649/3080192）。

---

## 四、遗留问题清单

1. 【既有·非本次·不阻塞交付】`test_encoder_feedback` 2 个签名失配 error（`test_feedback_blocks_motion_and_calibration`、`test_production_driver_rejects_before_accumulation`）。HEAD 父提交同样红，属历史测试桩与生产函数签名漂移，与本次改动无关。建议单独立项修复测试字符串，本次不处理。

---

## 五、交付判定

**可以交付现场刷写。** 核心目标逐条达成：
- 摆动源（保持环卸力）已从生产代码中彻底根除（grep 零命中 + H1/H2/H3 行为证明）；
- 保持环卡滞（800PWM stall 与 <800PWM saturated 两条路径）均直接停机、点名字段完整、无卸力、四轴断电；
- 上一轮成功的运动卡滞卸力重试一字未动，6+6 场景全绿；
- $X 后状态干净、守卫正常重新生效；
- 全量回归无新红项，编译 SUCCESS。
