# Maslow 固件 BugFix 独立回归测试报告（Round 1）

测试人：严过关（QA） | 分支：codex/fix-maslow-stop-abort-20261109 | 全部输出中文

## 总览
- 全量：65 tests，62 通过，1 failure（真 bug），2 errors（既有红项，非本次回归）
- 新增 3 个独立 QA 测试文件（仅测试代码，未改任何生产源码）：
  - `test_stall_recovery_qa.py`（状态机 A/B/C/C2/D 场景）
  - `test_hold_saturation_qa.py`（保持环饱和检测 H1/H2/H3）
  - `test_unload_contract_qa.py`（卸力契约 6 项）
- 路由判定：**源码 Bug → 工程师**（第 3 点，附根因与对照实验）

## 逐验证点结论

| # | 验证点 | 结论 | 证据 |
|---|--------|------|------|
| 1 | 真卡死有界 eStop + 点名字段 | **PASS** | A 场景：卡死走完 2 次重试后 eStop，t≤2900ms，日志含"卸力重试 2 次后仍卡滞"+轴名/位移/PWM/电流/实测/目标全部字段，jog 正确报"点动" |
| 2 | 瞬时卡滞恢复并继续指令 | **PASS** | B 场景：1 次卸力后位移恢复，无 stop()/plan_reset()/stopJob() 调用，target 不变，输出"卡滞已解除…继续执行当前 G-code 指令" |
| 3 | 15mm 守卫追赶窗口 | **FAIL（真 bug，详见下）** | C 场景：恢复后仅 70ms 被误杀；C2 对照：保留 skipTrackGuardMs 后转 PASS |
| 4 | 保持环早期判定不误伤 | **PASS** | H1 正常保持误差下降不触发；H2 preload/sampling 门控不触发；H3 卸力一次恢复后不 fail |
| 5 | $X 后无残留封锁 | **PASS** | D 场景：非 moving 分支清理 unload 窗口，重载后轴可动、未静默封锁 |
| 6 | 卸力真降载 + 满输出不延长 | **PASS** | beginStallUnload 走 motor.highZ()+_commandPWM=0；两条 PID 路径卸力期零输出早退；满输出窗口仍 600ms、重试 2 次、硬上限 2800ms、爬升 140ms |
| 7 | 测试桩改动未削弱断言 | **PASS** | 两个桩文件仅新增 3 个字段+stallUnloadActive 方法；assert/check 数量 >20，无删除；契约测试固化 |
| 8 | 全量回归 | **PASS（除已知）** | 62/65 通过；2 errors 为 test_encoder_feedback 签名失配，HEAD 父提交即红，非本次回归 |
| 9 | 编译 | **PASS** | platformio run -e wifi_s3 → SUCCESS；RAM 43.4%(142312/327680)，Flash 67.4%(2074853/3080192) |

## 第 3 点 FAIL 详情（核心问题，需工程师修复）

**现象**：瞬时卡滞（2 次重试量级）在卸力重试成功、皮带已恢复移动后，仍在追赶阶段被 15mm 位置守卫误杀，回到用户最初的 ALARM 问题——恰好违背本次修复的核心目标。

**复现**（`test_stall_recovery_qa.py::test_C_recovered_belt_not_killed_by_15mm_guard`）：
- 卡滞 2 次重试窗口（planner 持续推进，target 领先 ~19.6mm），皮带恢复后由 PID 位置环以 30mm/s 追赶（不冲过头）
- 实测：`tRecover=1620 → tEstop=1690`，恢复后仅 **70ms** 即 eStop，错误消息"运行中带长偏差超过 15 mm"，此时 error 仍 18.6mm（远未追平）

**根因**（Maslow.cpp safety_control()，约 1702-1712 行）：
```cpp
} else if (travelled >= kStallMinMotionMm) {
    const bool wasRetrying = rec.phase == StallPhase::Retrying;
    if (wasRetrying) log_warn("卡滞已解除 …");
    rec = StallRecovery{};                                   // ← 把 skipTrackGuardMs 清零为 0
    if (wasRetrying) rec.skipTrackGuardMs = nowMs + 1500;    // ← 仅此帧重设 1500ms
}
```
恢复成功那一帧 `wasRetrying==true`，设置了 1500ms 守卫停用窗口；但皮带恢复移动后下一帧 `travelled >= 0.4mm` 再次成立、此时 `wasRetrying==false`，又执行 `rec = StallRecovery{}` 把 1500ms 窗口清零。窗口实际只存活约 1 帧（~10ms），追赶保护形同虚设。

**对照实验（铁证）**：`test_C2_rootcause_patch_proves_skip_guard_wipe` 仅在 harness 代码副本中把恢复分支改为保留 `skipTrackGuardMs`（不改源文件），C 场景立即转 **PASS**，误杀消失。证明根因就是该清零逻辑。

**修复建议**（供工程师参考，不改由我实施）：
- 在 `travelled >= kStallMinMotionMm` 分支重置 `rec` 时，保留 `skipTrackGuardMs`（如 `auto guard=rec.skipTrackGuardMs; rec=StallRecovery{}; rec.skipTrackGuardMs=guard;`），让 1500ms 窗口完整生效；
- 或把 `skipTrackGuardMs` 从 `StallRecovery` 结构中移出为独立的、不随 phase 重置的守护字段；
- 建议修复后同时确认：追赶窗口时长（1500ms）对 800mm/min 下 ~29mm 超前是否足够——本 QA 用真实闭环模型验证，保留窗口后 30mm/s 追赶可在 ~800ms 内追平，1500ms 足够。

## 遗留问题清单
1. 【必修·源码 Bug】第 3 点：恢复分支的 StallRecovery 清零导致 15mm 追赶守卫窗口失效。位置 Maslow.cpp safety_control() ~1708 行。
2. 【既有·非本次】test_encoder_feedback 2 个签名失配 error，HEAD 父提交同样红。
