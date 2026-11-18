# Maslow 固件 BugFix 独立回归测试报告（最终版 / Round 2）

测试人：严过关（QA） | 分支：codex/fix-maslow-stop-abort-20261109 | 全部输出中文
测试性质：独立验证，未轻信工程师自测；未修改任何生产源码，仅新增/调整测试代码。

## 最终结论
**全绿，可以交付现场刷写。**
- Round 1 发现的唯一真 bug（15mm 守卫追赶窗口跨帧丢失）已被工程师正确修复，Round 2 回归确认消除。
- 无新回归；无遗留功能性问题。
- 唯一存量红项为 test_encoder_feedback 2 个签名失配 error，HEAD 父提交即红，与本次改动无关。

## 通过率
- 全量套件：66 tests，64 通过，0 failure，2 errors（既有红项）→ 有效通过率 64/64 = 100%
- 新增 QA 状态机测试：6/6 场景 PASS
- 保持环饱和测试：3/3 PASS
- 卸力契约测试：6/6 PASS
- 编译：SUCCESS

## 逐验证点结论（Round 2 复核）

| # | 验证点 | 结论 | 证据 |
|---|--------|------|------|
| 1 | 真卡死有界 eStop + 点名字段 | **PASS** | A 场景：t=2210ms（≤2800ms 上限）走完 2 次重试后 eStop；日志含"卸力重试 2 次后仍卡滞"+轴名/位移/PWM/电流/实测/目标全部字段，jog 正确报"点动" |
| 2 | 瞬时卡滞恢复并继续指令 | **PASS** | B 场景：1 次卸力后位移恢复，无 stop()/plan_reset()/stopJob() 调用，target 不变，输出"继续执行当前 G-code 指令" |
| 3 | 15mm 守卫追赶窗口（Round 1 bug） | **PASS（已修复）** | C 场景：恢复后皮带完整追赶，estop=0，误差 19.6mm→0.13mm，dt_recover_to_estop=6850ms（全程无误杀）；C2 反向对照：撤销修复后 bug 复现（误杀），证明该行是有效修复且当前源码包含它 |
| 4 | 保持环早期判定不误伤 | **PASS** | H1 正常保持误差下降不触发；H2 preload/sampling 门控不触发；H3 卸力一次恢复后不 fail |
| 5 | $X 后无残留守卫停用（本轮重点复核） | **PASS** | D 场景：非 moving 分支清理 unload 窗口、轴可动；D2 新增：eStop/$X 后 skipTrackGuardMs 被清零，重新点动后 15mm 守卫在 6 帧内正常 eStop（GUARD_REARM OK frames=6），证明修复未留下"永久停用守卫"副作用 |
| 6 | 卸力真降载 + 满输出不延长 | **PASS** | beginStallUnload 走 motor.highZ()+_commandPWM=0；两条 PID 路径卸力期零输出早退；满输出窗口仍 600ms、重试 2 次、硬上限 2800ms、爬升 140ms |
| 7 | 测试桩改动未削弱断言 | **PASS** | 两个桩文件仅新增 3 字段+stallUnloadActive 方法，assert/check 数量未减；契约测试固化 |
| 8 | 全量回归 | **PASS（除已知）** | 64/64 有效通过；2 errors 为 test_encoder_feedback 签名失配，已用 git show 确认 HEAD 父提交即红，非本次引入 |
| 9 | 编译 | **PASS** | platformio -e wifi_s3 SUCCESS；RAM 43.4%(142312/327680)，Flash 67.4%(2074861/3080192)；git diff --check 通过 |

## 修复内容核实（工程师改动，独立确认）
- 位置：Maslow.cpp safety_control() 恢复分支 ~1709/1722/1723 行
- 内容：保存 `const uint32_t guardHoldOff = rec.skipTrackGuardMs;` → `rec = StallRecovery{}` 复位 → 无条件恢复 `rec.skipTrackGuardMs = guardHoldOff;` → 保留 `if (wasRetrying) rec.skipTrackGuardMs = nowMs + 1500;`
- 未动 `!moving` 分支的清零逻辑（D2 已验证守卫仍能重新生效）
- diff --stat：Maslow.cpp 相对父提交 162 行新增改动（含 Round1 全部实现 + 本轮修复），与预期一致

## 遗留问题清单
1. 【既有·非本次·不阻塞交付】test_encoder_feedback 2 个签名失配 error（test_feedback_blocks_motion_and_calibration、test_production_driver_rejects_before_accumulation），HEAD 父提交同样红，属历史遗留测试桩与生产函数签名漂移。

## 交付判定
**可以交付现场刷写。** 安全关键改动（电机控制 + 急停保护）的核心目标均已验证：
- 瞬时机械卡滞（stick-slip）能自动卸力重试解开、继续当前 G-code 指令，不中断不重来（第 2、3 点）；
- 物理真卡死仍在 2.2s 内保护性 eStop，点名字段齐全（第 1 点）；
- $X 解锁后无残留封锁、守卫正常生效（第 5 点）；
- 卸力是真降载（highZ+零输出），满输出连续时长未延长（第 6 点）。
