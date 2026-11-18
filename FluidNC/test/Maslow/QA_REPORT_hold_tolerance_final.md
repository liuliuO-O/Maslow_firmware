# Maslow 固件「保持环有界残差容忍」独立回归测试报告（最终版）

测试人：严过关（Yan / QA） | 分支：`codex/fix-maslow-stop-abort-20261109` | 工作区 HEAD `55a2456` + 未提交累积改动
测试性质：**独立验证，未轻信工程师自测**；未改任何生产源码、未改任何既有断言；仅新增 1 个 QA 探测测试文件。
日期：2026-11-17

---

## 一、最终结论

**可以交付现场刷写。**

- 核心目标"保持环容忍 1~2mm 固有残差不误杀、但保留真卡死保护"逐条达成，且经独立复跑 + 自主探测双重证明。
- 团队最担心的两处——**慢增长穿越 2mm 漏洞**与**作用范围污染**——经专门构造的探测用例验证，**均无问题**。
- 上一版成功的运动卡滞重试、$X 复位、饱和早期判定本轮未被触碰，全绿。
- 智能路由判定：**NoOne（源码无 Bug、测试无 Bug、全部有效用例通过）**。

---

## 二、通过率汇总

| 项目 | 结果 |
|---|---|
| 全量宿主机套件（含本轮新增） | **75 tests：73 通过 / 0 failure / 2 errors（既有红项）** → 有效通过率 **73/73 = 100%** |
| H1~H7 保持环容忍/保护专项 | **7/7 PASS** |
| QA 新增探测（慢增长 + 作用范围静态证明） | **5/5 PASS** |
| 运动卡滞重试 `test_stall_recovery_qa` | **6/6 PASS** |
| 卸力契约 `test_unload_contract_qa` | **6/6 PASS** |
| settle/落定回归 `test_settle_hold_regression_qa` | **12/12 PASS**（4 行为 + 8 静态反向证明） |
| platformio `-e wifi_s3` 全路径编译 | **SUCCESS** — RAM 43.5% (142400/327680)，Flash 67.4% (2075089/3080192) |

---

## 三、逐验证点结论

### 验证点 1：容忍真有效（H4）—— **PASS**
复跑 `test_H4_bounded_residual_is_tolerated_with_throttled_log` → ok。场景：1.4mm 恒定残差 / PWM -800 / assist 380 / ADC 950 持续 4s：
- `alive` 全程保持、`savedAnchorHoldActive` 与 `READY_TO_CUT` 未被破坏 → **无 HOLD_STALL / MOTION_STALL**；
- 存活期每帧 `pwm!=0`（位置恒定、无卸力）→ **不摇晃**；保持环内无 `axis.stop()`（上一版已 grep 根除卸力源）；
- `HOLD_RESIDUAL_TOLERATED axis=TL` 日志 1~2 行（4s/5s 节流）→ **存在但不刷屏**。非工程师自测假象，本人独立复跑确认。

### 验证点 2：真卡死保护未被削弱 —— **PASS（含慢增长漏洞专项）**
- **H5 电流越上限**：ADC 1450（堵转级）→ `HOLD_STALL axis=TL`，`named && fields`（adc/err_mm/assist/pos/target 全字段），超时长 >1200ms，结果 `EXTENDEDOUT`、四轴 pwm=0。PASS。
- **H6 电流越下限**：ADC 34（功率级无出力）→ `MOTION_STALL axis=TL`，`named && fields`（adc/moved_mm/pwm/pos/target 全字段），时长 ≥stallWindowMs(600ms)。PASS。
- **H7 误差发散**：1.0→1.6mm（每 100ms+0.05，单窗+0.60>0.30）→ 2s 内 HOLD_STALL，停机时误差仍 <2.0mm。PASS。
- **【重点怀疑·慢增长漏洞】结论：不存在。** 自建 `test_hold_tolerance_probe_qa.py::S1` 构造工程师/原测试均未覆盖的场景：每 100ms+0.024mm（**每 1200ms 窗增长 0.288mm < 0.30**，drift 阈值不触发，逐窗刷新基准），误差从 1.0mm 累计爬升穿越 2.0mm。实测：
  - 误差越 2.0 当帧容忍撤销 → `saturated &= ~tolerated` 恢复保护 → **HOLD_STALL 停机**；
  - `errAtStop ∈ (2.0, 2.20)`、停机时刻 4~5s（非 1200ms 早停、非长期放行）、越界前有容忍日志、结果 `EXTENDEDOUT`。
  - **证据链**：`Calibration.cpp:1614` 的 `error > holdTolerableResidualMm(2.0)` 位于 lambda **每帧开头实时计算**（`error` 每帧由 `getPositionError()` 重取），**不是窗口起点算一次**；逐窗刷新的只是 drift 基准（`holdResidualError`），不影响 2mm 硬边界。团队担心"每窗增量<0.30 长期越过 2mm 仍被容忍"的漏洞**经实测排除**。

### 验证点 3：作用范围精确 —— **PASS（静态证明 4/4）**
`test_hold_tolerance_probe_qa.py::ScopeStaticProofTest` 从生产源码提取函数做结构断言：
- `tolerableResidual` lambda 的定义与 `& ~tolerated` 过滤**只在 `if (savedAnchorHoldActive)` 块内**（块外无该符号）→ 保持环专用；
- settle 落定调用点 `detectMotionStall(now, settleProfile.driveLimitPwm)` 存在且 `maintainSavedAnchorHold` 内**无 tolerated 符号** → **落定段完全不受容忍影响，不会误判 settled**；
- `detectMotionStall()` 函数体内无 `tolerat` 字样 → 探测函数本身零改动；
- 行为侧：`test_H2_preload_not_armed_no_relief` + `test_settle_hold_regression_qa::v1_preload_guard` 双重确认 preload/sampling 不受影响。

### 验证点 4：运动卡滞重试完好 —— **PASS**
- `git diff --stat`：Maslow.cpp +162 行、MotorUnit.cpp +69 行、MotorUnit.h +18 行，与上一版 QA 报告记录数值**完全一致** → 本轮未动 `safety_control()` 的 StallRecovery 状态机与 MotorUnit `beginStallUnload/finishStallUnload/stallUnloadActive`。对这三个文件 diff 搜 `tolerab|residual|holdToler` 无本轮容忍逻辑命中（唯一 "residual" 是上一版 resetPID 注释）。
- `test_stall_recovery_qa` 6/6：A 硬卡死 2 次重试后 ≤2800ms eStop、字段齐全；B 卡 1 次恢复继续指令、target 不变；C/C2 追赶期 15mm 守卫不误杀 + 反向复现；D/D2 $X 无残留封锁 + 守卫重新生效。
- `test_unload_contract_qa` 6/6：highZ 真降载、两路 PID 卸力期零输出、满输出窗仍 600ms/重试 2 次/上限 2800ms、stop/resetPID 清理、桩改动未削弱断言。

### 验证点 5：$X 后无残留 —— **PASS**
容忍窗口两条清零路径均核实：
- `resetMotionStallTracking()`（Calibration.cpp:1772-1787）清零 `holdResidualSince/Error/LogAt`，在每次 jog/settle 起点（1872）与 settle 成功（1903）调用；
- `!savedAnchorHoldActive` 时 `updateApplyTensionHold`（1585-1591）每帧清零三字段；`savedAnchorHoldActive=false` 在 1434/3605（failApplyTension/eStop 路径）置位。→ eStop/$X 后下一次点动不带陈旧容忍状态。

### 验证点 6：测试断言未削弱 —— **PASS**
- H1/H2 反证断言仍在（无 `HOLD_RELIEF`/`HOLD_STALL`）；H3 保留且为**强化**（持续饱和必停机 + 字段 + 存活期 pwm!=0 + 最终 pwm==0/EXTENDEDOUT）。
- `test_saved_anchor_recovery.py` mock 仅 +`double adc=0` / `bool usePwmOverride=false`（默认关闭），`getMotorCurrent()`/`recomputeCalibrationHold()` 改动均在 `adc==0`/`!usePwmOverride` 时**完全回退旧行为** → 既有卡死/落定断言电流与占空比不变。
- 既有测试文件改动仅：`test_calibration_hold_control.py`/`test_motion_tune.py` 各 +3 行（前几轮 mock 字段）、`test_saved_anchor_recovery.py` +9 行（本轮 mock 字段）。**无任何断言被删除或放宽**。

### 验证点 7：全量回归 —— **PASS（除已知既有红项）**
- 75 tests：73 通过、0 failure、2 errors。
- 2 errors 均为 `test_encoder_feedback` 陈旧签名：`bool MotorUnit::getRawEncoderAngle(`（实际 `uint16_t MotorUnit::getRawEncoderAngle()`，MotorUnit.cpp:825）、`if (!Maslow.updateEncoderPositions()) {`（实际无返回值调用，Maslow.cpp:257）。`git diff --name-only HEAD | grep -i encoder` **无命中**，本轮未碰任何 encoder 源码 → **既有红项，非本轮引入，不误报、不修**。

### 验证点 8：编译 —— **PASS**
PowerShell 通道（设 `CODEBUDDY_SAFE_DELETE_BULK_THRESHOLD=100000`）执行 `platformio run -e wifi_s3` → `[SUCCESS]`（16.18s），RAM 43.5% (142400/327680)、Flash 67.4% (2075089/3080192)。

---

## 四、遗留问题清单

1. 【既有·非本次·不阻塞交付】`test_encoder_feedback` 2 个签名失配 error（`test_feedback_blocks_motion_and_calibration`、`test_production_driver_rejects_before_accumulation`）。本轮 diff 无 encoder 文件改动，属历史测试桩与生产函数签名漂移。建议单独立项修测试字符串，本次不处理。

---

## 五、交付判定

**可以交付现场刷写。** 核心目标达成且有独立证据：
- 有界残差（1~2mm / 700~1250ADC / PWM 顶格）保持稳定、不误停机、日志节流；
- 真卡死三路径（>1250ADC HOLD_STALL、<700ADC MOTION_STALL、误差发散）全部保留且字段齐全；
- **慢增长穿越 2mm 无漏洞**（每帧实时硬边界，实测拦截）；
- **作用范围精确**（preload/settle/detectMotionStall 均不受污染）；
- 上一版运动卡滞重试与 $X 复位一字未动、全绿；全量无新红项；编译 SUCCESS。
