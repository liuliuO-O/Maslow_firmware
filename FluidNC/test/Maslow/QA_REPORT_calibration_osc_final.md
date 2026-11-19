# QA 回归报告 — bootstrap17 粗校准减速门槛解耦 + 越界诊断日志

分支：`codex/isolate-bootstrap17-travel`（无提交）　QA：严过关（Yan）
被测改动：`FluidNC/src/Maslow/Calibration.cpp`、`FluidNC/src/Maslow/Calibration.h`

## 一、源码改动核实（git diff）

已逐项核对，工程师描述与代码**一致**：

| 核对项 | 代码位置 | 结论 |
|---|---|---|
| `decelerationStartMm = withSlack ? 3.0 : 2.0` 独立新增 | Calibration.cpp:3286 | ✅ |
| `endpointToleranceMm = withSlack ? 5.0 : 2.0` 保持不变 | Calibration.cpp:3278 | ✅ |
| pace 分母改为 `pauseToleranceMm - decelerationStartMm`，分子 `(pauseToleranceMm - maxError)` 不变 | Calibration.cpp:3417-3418 | ✅ |
| `pauseToleranceMm = withSlack ? 12.0 : 4.0` | Calibration.cpp:3287 | ✅ |
| 到点判定仍用 `maxError > endpointToleranceMm` | Calibration.cpp:3438 | ✅ |
| 越界换边新增 CALTRACK 诊断日志（log_warn + 每带 250ms 节流） | Calibration.cpp:3348-3372 | ✅ |
| `BeltExcursion::reversalLogMs = 0` 新增，仅节流用 | Calibration.h:244 | ✅ |
| travelStarted 初始化时 `excursion = {}` 整体清零含 reversalLogMs | Calibration.cpp:3313 | ✅ |

4.0mm 越界门槛（:27）、2000ms stalled（:3393）、绝对超时 `3*duration+3000`（:3394）、150ms 到点稳定（:3288/:3443）均未改动。

> 说明：`move_with_slack` 内 `releaseMs` 预存改动（约 :3130-3163）属于任务列出的无关 dirty 改动，QA 未触碰。

## 二、针对性测试（新增 `test_calibration_deceleration_qa.py`）

方法：从生产源码提取 `moveCalibratedHorizontal` 函数体与 `MeasurementState`（含 reversalLogMs），拼装受控 mock harness（可控 millis 时钟、注入各带 signedError、捕获日志），用 zig c++ 编译后跑场景断言。不修改任何生产源码。

| # | 测试 | 覆盖点 | 结果 |
|---|---|---|---|
| 1 | `test_coarse_pace_curve_early_deceleration` | 粗校准 maxError=3/4/5/8/12 的 pace 曲线、无除零 | ✅ PASS |
| 2 | `test_precision_pace_equivalent` | 精校准 decel=2/pause=4，行为等价 | ✅ PASS |
| 3 | `test_endpoint_tolerance_still_5_and_2` | 到点容差解耦（4mm 粗校准仍到点；精校准门槛=2.0） | ✅ PASS |
| 4 | `test_estop_reversal_at_4mm_two_flips` | 4mm 越界换边 2 次翻转 → eStop | ✅ PASS |
| 5 | `test_estop_stalled_after_2s` | 2s 无进展 stalled → eStop | ✅ PASS |
| 6 | `test_estop_absolute_timeout` | 绝对超时 3*duration+3000 → eStop | ✅ PASS |
| 7 | `test_settle_requires_150ms` | 到点稳定满 150ms 才完成 | ✅ PASS |
| 8 | `test_reversal_log_ms_initialized_clean` | reversalLogMs 随 travelStarted 初始化清零 | ✅ PASS |
| 9 | `test_caltrack_throttled_250ms_and_not_in_estop` | CALTRACK 250ms 节流；不参与 eStop 判据 | ✅ PASS |

**减速曲线实测（粗校准 pause=12, decel=3, 分母=9）**：

| maxError | 3 | 4 | 5 | 8 | 12 |
|---|---|---|---|---|---|
| 新版 pace | 1.000 | 0.889 | 0.778 | 0.444 | 0.000 |
| 旧版 pace（分母=12-5=7） | 1.000(截断) | 1.000(截断) | 1.000 | 0.571 | 0.000 |

关键回归断言通过：**4mm 处 pace=0.889<0.95、5mm 处 0.778<0.85**（旧版这两点均为全速 1.0），证明修复后比旧版提前减速；12mm 处归零；分母=9 无除零。精校准 3mm 处 pace=0.5（分母=2 的特征），确认与旧版等价。

针对性测试小计：**9/9 通过**。

## 三、全量回归

命令：`python -m unittest discover -s . -p "test_*.py" -v`（CXX=zig，宿主模拟 I/O，无 OTA/无设备命令）

- **总计 86 项：通过 83，错误 3，通过率 96.5%**
- 本轮新增 9 项全绿；其余既有 suite 除下列 3 项外全绿。

### 3 个错误的定性

**（A/B）`test_encoder_feedback` × 2 — 既有红项，与本次改动无关**
- `test_feedback_blocks_motion_and_calibration`：找不到签名 `if (!Maslow.updateEncoderPositions()) {`。
- `test_production_driver_rejects_before_accumulation`：找不到签名 `bool MotorUnit::encoderFeedbackValid(` 等。
- git 证据：`Maslow.cpp` 工作区干净（=HEAD=HEAD~1）；`MotorUnit.cpp` 虽 dirty 但本次未触及。所需 7 个签名中 `encoderFeedbackValid(`/`zero(`/`setPosition(`/`getRawEncoderAngle(` 在 **HEAD~1 即为 0 命中**，Maslow.cpp gate 签名 HEAD~1 亦为 0。`test_encoder_feedback.py` 本身在 HEAD/HEAD~1/工作区三方一致。→ 两项在父提交即红，非本次引入。

**（C）`test_horizontal_sampling.test_bootstrap_travel_tracks_measured_lengths_and_stops_on_faults` — 本次改动触发的测试基础设施缺陷（非源码 bug）**
- 报错：`log_warn("CALTRACK | 第 " << waypoint+1 << ...)` 处 `invalid operands to binary expression ('const char[16]' and 'int')`。
- 根因：该测试 harness（第50-52行）只定义了 `log_info/log_debug/log_error` 流式宏，**未定义 `log_warn`**；而它在第32行提取了 `moveCalibratedHorizontal`。父提交该函数内无 `log_warn`（git 证据：父提交 `moveCalibratedHorizontal` 内 0 处），本次新增 CALTRACK 的 `log_warn(...)<<...` 才触发编译失败。
- 生产代码的 `log_warn(...) << ...` 是本项目标准流式日志写法（同文件 :1536/:1838/:1961/:2003/:2831 均如此），**合法、非源码 bug**。
- 修复方案已验证：在临时副本中加一行 `#define log_warn(message) log_info(message)` 后，该测试 3/3 全通过（探针 RC=0）。**QA 未修改工作区原文件**（该文件被列为不可碰的 dirty 文件）。
- 修复后全量回归预计 84/86（仅剩 A/B 两个既有红项）。

## 四、智能路由判定

- **生产源码：NoOne（未发现源码 Bug）** — 本次 BugFix 的核心逻辑（pace 提前减速、到点解耦、4 项急停保护、日志节流与清零）全部通过针对性验证，未破坏任何既有保护。
- **测试基础设施：发现 1 处缺陷** — `test_horizontal_sampling.py` harness 缺 `log_warn` 流式宏，被新增日志暴露。修复仅需 1 行（已验证），但该文件属任务硬约束不可碰清单，**请 team-lead 决定授权 QA 修复或自行处理**。
- 两个 encoder 红项为父提交既有，判定 NoOne，不路由 Engineer。

## 五、可交付结论

**固件修复本身可交付**：核心 BugFix 与全部急停保护经独立回归验证有效，未发现源码级缺陷。

**唯一待办**：全量回归中 `test_horizontal_sampling` 因测试 harness 缺 `log_warn` 宏而红（非固件问题）。需 team-lead 授权后补一行宏即可使全量回归达到 84/86（余 2 项既有红项）。在授权前 QA 未改动该文件。

（QA 全程未做 OTA / 未刷固件 / 未发设备命令 / 未 commit-push-checkout-reset / 未触碰任何无关 dirty 文件。）
