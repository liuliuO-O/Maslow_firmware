# Maslow 固件版本记录

更新于 2026-11-13，时间均为北京时间。范围包括固件库可追溯的源码提交、保留的 S3 应用镜像、网页部署和有日志支持的实机校准。Git 提交标识源码，镜像 SHA-256 标识实际构建产物。候选版、已刷写、已完成实机校准和已验证实际运动分别按各自证据记录。

## 源码提交

| 日期 | 提交 | 改动 |
|---|---|---|
| 10-29 | `e55fd97` | 导入现有 Maslow 固件基线。 |
| 11-01 | `e9a39bf` | 保存右上编码器方向修正及被动校准诊断，记录各阶段和四带反馈。 |
| 11-01 | `b553820` | 修复水平校准重新驱动已拉紧皮带的问题，加入回归检查。 |
| 11-02 | `172ec33` | 保存左右上组件互换后的方向设置、AS5600 和校准诊断。 |
| 11-02 | `b095b68` | 调整高速编码器转动的跨圈累计逻辑并添加测试。 |
| 11-02 | `fa3a241` | 移除根据电机方向推断编码器跨圈的逻辑。 |
| 11-02 | `f517ddf` | 恢复左右上组件正常接线对应的编码器方向。 |
| 11-02 | `0e70bc9` | 在角度跳变时记录 AS5600 磁场状态，辅助区分编码器和机械异常。 |
| 11-03 | `631a427` | 修正右下编码器方向。11-12 上午的旧版回退日志也显示 `631a427-dirty`，该标识包含未提交的构建差异。 |
| 11-11 | `fe52ac1` | 汇总 17 点建锚、采样窗口、水平前六点固定参考保位、已保存锚点恢复、五轴边界与停止/通道修复，并保留相关回归。早期日志中的 `ff9a57a` 与此提交的 Git 源码树一致。 |
| 11-12 | `a705b50` | 汇总运行日志精简、网页 UTF-8、状态消息、校准移动异常摘要以及已保存锚点恢复改进。`aa41885` 与此提交的 Git 源码树一致。 |
| 11-12 | `2bfe325` | 增加驱动失灵锁存（满输出、平均电流≈0、带长冻结）与 8 秒稳定超时诊断摘要，四臂全打明细。OTA 到 192.168.1.78 后 `$VER` 确认生效，首次复现即抓到右下 drive_loss。 |
| 11-12 | `be36439` | drive_loss 锁存时输出 1.2 s 的 pwm/电流历史（12 组），用于区分突变与渐变。已 OTA 验证。 |
| 11-13 | `e97f210`（构建标识 `8801f4d`） | 校准期间每 500 ms 输出一条四臂 `pos,current,pwm` 的 `CALDIAG trace`。10:34 构建完成；是否刷写未核实。 |
| 11-13 | `5eec817` | 拉紧路径增加堵转与无电流锁存。`pull_tight()` 改为返回 `TightOutcome`：接近满占空比（≥1000）且 600 ms 内带长变化 <0.4 mm 时，平均电流 <0.8×阈判 `stall`、≤5 ADC 判 `no_drive`，立即把输出切 0 并锁存，直到 `reset()`；判紧后保持当时占空比（≤700），不再每次从 0 重爬。收带分支锁存即急停，标定初拉紧与采样入口按轴上报。判紧阈值（绝对 1300 / 增量 baseline+125）未改。新增 `test_tension_stall_guard.py` 5 个场景，水平拉紧与水平采样回归通过，`wifi_s3` 构建成功。已 OTA 刷写（见 `120447` 镜像行）。 |
| 11-13 | `6395726` | 落定失败改为按连续次数判废带长基准。readyHold 分支原先无条件 `markBeltPositionsStale()`，18:2x 的 Jog Y-100 只差 BR 0.24 mm 就把整场带长基准判废。现在连续 `maxConsecutiveSettleFailures`（3）次失败才判废：前两次保留 NVS 基准、只出 WARN 并提示重新张紧；判据本身（2.5 mm / 4000 ms）一个字未改，失败仍停车、报错、须重新张紧才能动。落定成功才清零计数。同一提交补登记 16:40 已刷写但未入库的四处改动（就位容差/超时提为常量、`CalibrationHold::maxDrivePWM` 600→800、`Apply_Tension_Max_Residual_Mm` 运行时范围与 MachineConfig 统一 0.5~8.0、质量类失败回 Idle、TAKING_SLACK 不判废）。新增 `settle_streak` 场景；`test_saved_anchor_recovery` 7/7，全量 34/36（2 项为既有编码器夹具签名失配）。 |
| 11-16 | `7caf43f` | 单次编码器 I2C 失误不再判废带长基准。`applyTensionFeedbackHealthy` 放行 `maxTransientEncoderReadFailures`（5）次以内的零散读取失败：AS5600 每次返回绝对角度、只有成功才推进累计计数，掉一次采样不影响位置；真正断流仍由 `hasFreshEncoderFeedback`（>100 ms 无样本）兜住，计数跳变仍立即判废，每秒 10% 失败率仍触发原 panic。`jogMaxFeed` 默认 500→800 mm/min。落定成功后 3 秒内以 4 Hz 打 12 行 `HOLD_TRACE`（`ms` / `err` / `pwm` / `assist`，顺序 TL/TR/BL/BR），用于读出抖动波形。保持环参数一律未动（迟滞+慢卸载方案经仿真否掉）。测试 12/12。 |

## 镜像和部署

下面的 `release/` 指 `D:/MaslowDev/projects/Maslow_firmware/release`，`backups/` 指 `D:/MaslowDev/backups/Maslow_firmware`，`logs/` 指 `D:/MaslowDev/logs`。11-11 的三个 `r1` 独立镜像另存于 `C:/Users/66976/Documents/ChatGPT/优化`。同一提交之后的多次构建可以包含不同的工作树内容，以对应镜像和实机日志为准。

| 日期 | 版本 | 改动与已知验证 |
|---|---|---|
| 11-06 | `calibration17` | 增加 `bootstrap17` 固定 17 组路径与粗步长限制，修复校准重置和拟合流程。重复采样相邻差 2.5 → 5 mm，拟合 RMS 5 → 10 mm，最大残差 15 → 30 mm。`release/` 有镜像、校验和与上机说明。 |
| 11-06 | `calibration17-trfix` | 17 点候选版增加右上编码器方向修正。`release/` 有镜像、校验和与上机说明。 |
| 11-06 | `bootstrap17-repeat15` | 将同点采样相邻差进一步放宽到 15 mm，保留拟合 10/30 mm。成功轮单独将张紧判定从 970 改为 850 ADC，实机完成 17 点，复算 RMS 6.135 mm、最大残差 20.379 mm。固件、真实配置和采样日志见 `D:/MaslowDev/已校准成功/20261109-17点校准成功基线`。 |
| 11-06 | `axisbounds` | 修复五轴机器数组越界及未初始化的额外坐标，记录 ESP32 复位原因。`release/` 有镜像、ELF 和上机说明。 |
| 11-06 | `motion-channel-fix` | 合入五轴修复，修复消息排空与输入通道生命周期问题。12 项主机回归通过，USB 写入并校验；实机文件运动尚未通过该版本的验收。 |
| 11-09 | `stop-abort-candidate` / `rect200-candidate` | 同一镜像，修复紧急停止后的程序中止、报警保持、正常结束误报及软重置重复初始化。停止候选记录 17 项主机回归通过，随后以 `rect200-candidate` 名称刷入并通过写入校验；200 mm 矩形与专门实机停止测试未验收。 |
| 11-09 | `encoder-no-reverse` | 试验关闭 TL、TR、BR 软件反向，保留该候选的编码器反馈保护。19 项主机测试通过并刷写，首次收带触发反馈保护，随后看门狗复位。 |
| 11-09 | `success-baseline-no-reverse` | 从冻结的成功基线源码重建无反向版本，回退并校验刷写。构建说明见 `release/` 对应清单，刷机证据见 `logs/success-baseline-rollback-flash-20261109.log`。 |
| 11-10 | 采样质量窗口 | 重复性由相邻差改为四个有效样本的最大值减最小值，超限时滚动替换最旧样本。初始档 15 mm、精度档 2.5 mm。源码快照和构建/测试记录见 `logs/calibration-quality-*`。 |
| 11-10 | 固定参考采样 | 水平前六点固定四带的保位参考，每次采样要求四带同时在 ±1 mm 内连续 750 ms，窗口波动 ≤0.5 mm，单次采样等候上限 8 秒。验证文件 `logs/calibration-fixed-reference-verification-20261110.json` 记录了构建、针对性测试和参数。 |
| 11-10 | `calibration-hold-damped` | 固定参考保位使用带速度阻尼的 PD，限制 PWM 和变化率，编码器反馈过期即停，零指令对应零驱动。已构建并做主机验证，该轮记录未刷写。 |
| 11-11 | `saved-anchor-restore` | Apply Tension 用保存的锚点和四带稳定采样恢复当前位置，减少重复拉紧并验证几何残差。已刷写，实机恢复定位成功，几何 RMS 0.749 mm、最大残差 1.062 mm。证据见 `logs/saved-anchor-recovery-verification-20261111.json`。 |
| 11-11 | `coordinated-tension-jog` | 试验协调预拉紧与点动恢复。OTA 成功，实机试验中右下触发 300 mm 收带上限。证据见 `logs/coordinated-tension-jog-v2-ota-20261111.log` 和对应实机日志。 |
| 11-11 | `load-balanced-restore` | 试验预拉紧的负载均衡策略。镜像已保留，有构建和主机测试日志 `logs/maslow-load-balanced-restore-*`；实机恢复结果未单独核实。 |
| 11-11 | `jog-fit-r1` | 使用保存锚点拟合点动/张紧后的实测位置，点动上限 500 mm/min。保留构建、测试及 USB 运动记录；实际 XY 尺寸未核实。 |
| 11-11 | `motion-trace-r1` | 在点动版上增加四带跟踪和停稳诊断，输出带长、目标、PWM、电流与超限带。保留构建及实机日志，部分运动触发停稳超时。 |
| 11-11 | `preload-guard-r1` | 增加 Apply Tension 预拉紧高输出、低电流且无带长响应时的停止判据。17:07 构建，11-12 11:29 冻结源码和镜像，见 `backups/20261112-112933-preload-guard-r1-昨日基线`。 |
| 11-12 | `112937` 运行日志精简 | 增加中文收放带、校准点和异常摘要，保留 Debug 细节。构建成功，主机测试 31/33，另两项是已有的编码器测试夹具错误。11:33 OTA 成功，四路电机和编码器启动检测通过。 |
| 11-12 | `114319` 网页控制台中文乱码修复 | 网页按连接用流式 UTF-8 解码 WebSocket 日志，验证逐字节分包、断线重连和行分隔。11:45 网页包部署并核对 SHA-256，应用镜像与 11:33 版相同。 |
| 11-12 | `122149` 恢复网页校准状态 | 恢复网页消费的 INFO 状态转换消息，包含此前中文日志和网页修复。已构建及通过两组针对性测试，独立镜像的备份记录为待刷写。 |
| 11-12 | `134019` 校准移动皮带诊断 | 校准移动时每秒最多输出一条异常摘要，报告达到 4 mm 的保位偏差及编码器过期、读取失败或跳变。包含网页状态修复。针对性测试通过，13:51 OTA 后重连、四路检测通过，配置与网页哈希核对通过。 |
| 11-13 | `120447` 拉紧堵转守卫 | 切断“堵转仍持续加力 → 驱动器保护”的软件链路：拉紧锁存堵转/无电流并立即断输出，判紧后保持占空比不再重爬，收带与标定入口遇锁存即上报。新增 5 场景回归 + 水平拉紧/采样回归通过，`wifi_s3` 构建成功（RAM 43.0%、Flash 66.5%）。**已刷写**：11-13 OTA 到 192.168.1.78，HTTP 200 + `{"status":"3"}`，回连后 `$I` 自报 `8801f4d-dirty`（构建先于提交，dirty 工作树即 `5eec817` 内容），上传镜像 SHA-256 与下表一致。stall 阈值与保持占空比的实机适配性待验证。产物见 `backups/20261113-120447-拉紧堵转守卫`，构建日志 `logs/20261113-120447-拉紧堵转守卫-wifi_s3.log`，刷写日志 `logs/20261113-120447-拉紧堵转守卫-ota-flash.log`。 |
| 11-13 | `140952` 拉紧成功 INFO 日志 | 判紧成功从 `log_debug` 提升为 INFO 级中文单行：`拉紧成功 \| 轴 \| 电流 / 阈值 \| 判据 \| 保持占空比 (上限 700)`，无需打开 Debug 即可确认保持占空比生效；原 `CALDIAG tight_success` 详细行保留在 Debug 级。源码提交 `5bc44bf`，回归 4 项通过，`wifi_s3` 构建成功（47.53 s）。**已刷写**：11-13 OTA 到 192.168.1.78，HTTP 200 + `{"status":"3"}`，回连 `$I` 自报 `6de26ff-dirty`，日志级别已从临时 Debug 改回 Info。产物见 `backups/20261113-140952-拉紧成功INFO日志`，构建日志 `logs/20261113-tight-success-info-wifi_s3.log`。 |
| 11-13 | `143500` 保持环突破静摩擦 | 修 14:04 wp=1 的「8 秒稳定窗口失败、偏差超1mm掩码=8」。根因：保持环为纯比例，无积分项，各轴停在 `偏差 = 驻留占空比/kp` 的稳态点（实测 0.580/0.612/0.891/1.148 mm 对应 −236/−245/−323/−395 PWM，四点与 P 律复算吻合到个位数），BR 需力最大故跨过 1 mm 门限，非堵转、非驱动失灵、未饱和。改动：有界突破辅助力（偏差 >0.25 mm 且 <0.15 mm/s 时 400 PWM/s 上爬、上限 380，进带内 1200 PWM/s 卸力，移动且带外则保持）+ 卡滞判据（顶到上限 2 s 仍在 1 mm 外报「保位加力到上限仍无位移」）。源码提交 `5c1a79d`，仿真 1.15 mm 偏差 3.5 s 收敛到 0.249 mm 无过冲，主机回归 33/35（2 项为既有编码器夹具问题）。**已刷写**：OTA 后 `$I` 自报 `0b16018-dirty`。产物见 `backups/20261113-143500-保持环突破静摩擦`，构建日志 `logs/20261113-breakaway-assist-wifi_s3.log`。这是截至本记录已确认部署的最新应用镜像。 |
| 11-13 | `1855` 落定失败保留基准 | 修 18:2x 的「Jog Y-100 落定 4 s 超时」处置代价：四轴偏差 TL 0.388 / TR 0.070 / BL 2.305 / BR 2.753 mm，只有 BR 越过 2.5 mm 判定线 0.24 mm，日志自身写着 `belt_reference_valid=1`，但 readyHold 分支无条件判废，代价是整场重做收带/放带。改动：连续 3 次落定失败才判废带长基准，前两次保留并 WARN；判定线、超时、失败后必须重新张紧的要求全部不变。源码提交 `6395726`（其内一并补登记 16:40 已刷写的四处改动），`wifi_s3` 构建 SUCCESS 58 s，`test_saved_anchor_recovery` 7/7。**已刷写**：11-16 09:58 OTA 到 `192.168.1.78`，HTTP 200 + `{"status":"3"}`，回连 `$I` 自报 `6395726-dirty`；刷后 `$GSTATE`=0(Idle)、`$Message/Level`=Info，配置 14 项经 `$CD` 复核未变（Extend 676.156372、残差门槛 5.0、网格 3、阈值 850、Jog 500、锚点 tlX −9.196 / tlY 1096.760 / brX 962.271、工作区 500×300）。**设备地址变更**：周末重启后 DHCP 换了租约，现为 `192.168.1.78`（MAC `84-C7-BB-73-BE-98`，与 11-13 记录的 `…BE-E8` 不符，应以 `$I` 实报为准）；原 `192.168.1.130` 只完成 TCP 握手、不回任何数据，已不可用。产物见 `backups/20261113-1855-落定失败保留基准`，构建日志 `logs/build_20261113_1852.log`。 |
| 11-16 | `1040` 编码器容错与点动提速 | 现场 10:0x 三件事：① `miss 1/3`、`miss 2/3` 两次都保留基准、重新张紧即恢复，分级策略按设计生效，没再被逼着收放带；② Jog X+100 时 TR 出现一次 I2C −102（`failed to read 1 times in the last second`），旧判据 `readFailures != baseline` 立刻按基准丢失处理 → `belt reference voided`，整场又要收放带；③ 静止保位时峰 TR 1.970 / BL 4.653 mm，单看峰值无法区分粘滑极限环与一次性残余。改动见 `7caf43f`：容错 5 次、jog 800、加 `HOLD_TRACE`。**已刷写**：11-16 10:36 OTA 至 `192.168.1.78`，`$I` = `7caf43f-dirty`；`maslow.yaml` 以 `$CD` 导出为底稿只改 `Maslow_Jog_Max_Feed` 500→800 后经 `/files` 上传，`$LocalFS/Show` 回读确认、`[ESP444]RESTART` 后 `$CD` 仍为 800 且 `Extend_Dist` 保持 676.156372。产物见 `backups/Maslow_firmware/20261116-1040-编码器容错与点动提速`（含上传的 maslow.yaml 原件），构建日志 `logs/build_20261116_1023.log`。 |

11-13 `140952` 上机说明（在 `120447` 基础上，可直接照做）：

1. 刷写后用 telnet 23 发 `$I` 确认版本串（`$VER` 不是有效命令，会返回 error:3）。`-dirty` 表示构建先于提交，按日期前缀认版本：`8801f4d-dirty` 即 `5eec817`（`120447`），`6de26ff-dirty` 即 `5bc44bf`（`140952`）。
2. 正常收带/校准拉紧应出现 INFO 行 `拉紧成功 | 右下(BR) | 电流 … / 阈值 … | 判据 绝对电流/电流增量/绝对+增量 | 保持占空比 … (上限 700)`。若看不到，说明设备 `$Message/Level` 低于 Info，或仍在跑 `120447` 之前的镜像（那时这条只在 `$Message/Level=Debug` 下以 `CALDIAG tight_success` 出现）。
3. 出现 `CALDIAG tight_fault ... reason=stall`：该轴带长在满占空比下不再变化、电流也上不去（机械卡滞或带打滑），输出已切断，需先排除机械问题再重试。
4. 出现 `CALDIAG tight_fault ... reason=no_drive`：满占空比下电流仍≤5 ADC（驱动器保护关断或供电/插头断开），先测该轴驱动 VM 与插头接触，不要靠反复重试恢复。
5. 两种 `tight_fault` 都会在 `reset()` 前抑制该轴拉紧输出；收带阶段触发还会直接急停，需 `$X` 或重启解除。
6. OTA 上传 multipart 时必须带 `/firmware.binS=<size>` 字段，否则会在约 130 KB 处断连。

11-13 `143500` 保位阶段新增判断：

1. 稳定窗口内若某轴报 `[MSG:ERR: 校准停止 | 第 N 点 | 保位加力到上限仍无位移（疑似卡滞或过紧）]`，说明该轴在保持环最大权限（600 有效占空比、含 380 突破力）下 2 秒仍无法移动，属机械或张力问题，不要反复重试。
2. 若只是 `8 秒内未能稳定采样` 且偏差在 1 mm 附近小幅波动，则是收敛偏慢，可看该轴 `pwm` 是否已接近 600；正常情况应在 2~4 秒内收进 0.25 mm。
3. `CALDIAG trace` 中`pwm` 数值在突破期会短时冲到 500~600，属预期；进带后会回落到 100~200 的持力值。

11-12 的各备份目录内有该版源码 ZIP、固件和说明 JSON。网页乱码修复还保留了新旧网页包和部署日志。11-06 至 11-11 的历史细节见 `D:/MaslowDev/docs/Maslow校准流程与17点实机复现.md`、`Maslow停止逻辑优化-20261109.md` 与 `重新校准采样偏差与优化-20261110.md`。

## 校准实机记录

| 时间 | 已确认的结果 | 依据 |
|---|---|---|
| 11-06 15:53 | 首次 17 点完成并保存锚点。当时尚无后来新增的 ±1 mm 固定参考保位检查。 | `logs/calibration17-usb-run8-20261106.log`、`calibration17-success-run8-verification-20261106.json` |
| 11-10 18:51 | 网页日志记录 17 点完成，报告 RMS 1.524 mm、最大残差 3.633 mm。采集从第 13 点开始，实际刷写的镜像身份及前六点保位条件未核实。 | `logs/calibration17-user-success-20261110-verification-20261111.json` |
| 11-11 15:28 | 前六点通过 ±1 mm 保位检查，全部 17 点完成并进入 Ready to Cut。第 7～17 点走另一条采样路径。 | `logs/calibration17-recheck-20261111.log` 的 `wp=0` 至 `wp=5`、`Find Anchors complete` |
| 11-12 10:42–10:46 | 前六点完成采样，后续记录急停。 | 工作区 `maslow-calibration17-wifi-20261112-104254.log` |
| 11-12 11:50 | 第 1 点采样超时，右上超时快照偏差 −2.920 mm。 | 工作区 `maslow-wifi-calibration-20261112-114706.log` |
| 11-12 13:51 刷机后排查 | 现场报告右下收带时 PWM −1023、电流读数 0，随后 `$BRI` 恢复响应。另一次校准在第 3 点采样超时，左上实测 444.041 mm、目标 442.957 mm，超时偏差 +1.084 mm。单条超时日志只能确定该时刻的误差。 | 现场回报及网页日志摘录 |

## 镜像 SHA-256

以下为归档文件实算值。重复镜像合并为一行，文件名和原备份目录保留。

| 文件 | SHA-256 |
|---|---|
| `release/maslow-s3-calibration17-20261106.bin` | `c18b8f182ab702b3a1f06e64d7c50df884d022e06fd572282355c2a5e461e78d` |
| `release/maslow-s3-calibration17-trfix-20261106.bin` | `7ff3685796f8533eedda54114ee02838e38a765cca7a19ff71b36f6205dfc9cd` |
| `release/maslow-s3-bootstrap17-repeat15-20261106.bin` | `f412ab4911cb445d35cbdeb840f04f8edea035620ad3dae8437d3278f970c5a6` |
| `release/maslow-s3-axisbounds-20261106.bin` | `c35ed6595956084498ad9c3e249d26d6e5d7fa938d88e2b9eb3ff6ed6674af0d` |
| `release/maslow-s3-motion-channel-fix-20261106.bin` | `302fe6e64568b173a56142e05501c14857bd52d282811449c209ece57b4ba677` |
| `release/maslow-s3-stop-abort-candidate-20261109.bin`、`maslow-s3-rect200-candidate-20261109.bin` | `0664a4d72a6aede27a591ba8467461b7cf66aa47cf40f041dd3151a69a8811a0` |
| `release/maslow-s3-encoder-no-reverse-20261109.bin` | `40da1e2007fe158da03d5c2a095d97c6b32937328a14c97ad877ada413888f99` |
| `release/maslow-s3-success-baseline-no-reverse-20261109.bin` | `1f827d357bead0a8a9dbd6c6510616402fe4d90e9b904d1ef7b412676b5e420f` |
| `release/maslow-s3-calibration-hold-damped-20261110.bin` | `0cd999d7110e8b003d9cec6576e2274ad362bb23bd2d77727b5306b06606f2a5` |
| `release/maslow-s3-saved-anchor-restore-20261111.bin` | `626637e98758a7dc796fd268f007634bb84f9fd112d2cfab455dc0e7aa3fc797` |
| `release/maslow-s3-coordinated-tension-jog-20261111.bin` | `51f10699178ae14d69a4b36b58003e6f3dca9c4c54a6db1dbfdbcc91e1a16d16` |
| `release/maslow-s3-load-balanced-restore-20261111.bin` | `f706f70b6a9f7dfa51d9f055d5886b879cf86af2639fe1cd1348e2960d48e9ef` |
| `maslow-s3-jog-fit-r1-20261111.bin` | `bf919ae84f92e819cf56962dc673de93f1116064498adaf255069e91c3c2fe26` |
| `maslow-s3-motion-trace-r1-20261111.bin` | `430aea9630429d5e9d194fe976b33f1e79a1c286fb98abf07efa3efed113137f` |
| `maslow-s3-preload-guard-r1-20261111.bin`、`20261112-112933-preload-guard-r1-昨日基线-firmware.bin` | `0a66f4296e84d80bc2af3cd3048401a88650fb637e2417d29fc0e84fbeea2851` |
| `20261112-112937-运行日志精简-firmware.bin`、`20261112-114319-网页控制台中文乱码修复-firmware.bin` | `2245f08430ce7f96325f126b7fd77fa14385bc90c3f7e34aa1596574e79a7702` |
| `20261112-122149-恢复网页校准状态-firmware.bin` | `25fdfbf1beaaece6bb840a88a126c3137caec9d97333256c872e7010a1b2432a` |
| `20261112-134019-校准移动皮带诊断-firmware.bin` | `5b444106961a8bc2ecdb83314f6b86a3bf5e3044c6ae15c2fe69660b71c125d2` |
| `20261113-120447-拉紧堵转守卫-firmware.bin` | `c68ea240a2391406eafd97696e96b09db44e5666ffe61c8c3c098a64aafa8bad` |
| `20261113-140952-拉紧成功INFO日志-firmware.bin` | `bd0fa202f78c7411def9b1b9c2323b2a861444d0580404ee6d6523b2f74dfbf7` |
| `20261113-143500-保持环突破静摩擦-firmware.bin` | `4b80e69310ac1e0ae276fab96f488565f458d0f40e135c44e1aa494407cb0ccc` |
| `20261113-1855-落定失败保留基准-firmware.bin` | `2a22a6021b0ea867c923e677fc5e39dbd83444fbbb3656c08bd383ab7c68d0e7` |
| `20261116-1040-编码器容错与点动提速-firmware.bin` | `602ef3dd3b6dda792895fb9206668cf7f19f60a0c160de61fda6a5f04e4c0b0d` |
| `20261116-1040-已上传maslow.yaml` | `a27fc65deee4b3063a486e2599a34a3dc884ccf9b037c70aa1665974ef55f1c6` |

以后每次变更记录日期、源码提交、改动目的、产物与 SHA-256、验证结果、部署对象和回退路径。已有实机结果沿用原日志，未完成的验证明确标注。

## 换主板后的配置统一（11-13 15:15–15:30）

- 设备：新主板 MAC `84-C7-BB-73-BE-E8`，IP `192.168.1.130`，SSID `KADA1012`（旧板为 `192.168.1.78`，已下线）。Web 为 ESP3D，`/login?USER=admin&PASSWORD=admin` 返回 `authentication_lvl: admin`。
- 固件：`$I` = `codex/fix-maslow-stop-abort-20261109-db4346a-dirty`，即当前源码 HEAD（含 `5c1a79d` 保持环突破静摩擦）。与旧板刷写的 `0b16018-dirty` 是同一份 `5c1a79d` 逻辑，仅版本戳不同；本地构建 `.pio/build/wifi_s3/firmware.bin` 2049984 B / SHA-256 `531d6ab0cffed1674112650fa96058ff35ff0f61bd493a7a5fd92102e36a8d08`（11-13 14:47），故未重复刷写。
- 出厂配置与旧板差异（新板为整机默认）：`Maslow_calibration_grid_size` 9→3、`Maslow_Retract_Current_Threshold` 1300→850、`Maslow_Extend_Dist` 2600→676.156372、`Maslow_Work_Area_X/Y` 2440×1220→500×300、kinematics 锚点 4340×3230→旧板 980×1090 实测值（tlX -5.767656 / tlY 1092.876343 / tlZ -40 / trX 974.294800 / trY 1086.131348 / trZ 20 / blZ -20 / brX 958.975342 / brZ -10），共 14 个键。
- 恢复路径：`$CD` 导出旧板配置 → **以新板自身导出为底稿只改上述 14 个键**（避免缺固件新增键）→ `/files` 上传 `/maslow.yaml`（ESP3D multipart 顺序：`path` + `<路径>S`=字节数 + `myfile[]`）→ 发送 `[ESP444]RESTART`。
- 校验：重启后回读 `$CD` 与旧板转储仅差 2 项新固件默认键（`Maslow_Apply_Tension_Max_Residual_Mm` 2.5、`Maslow_Jog_Max_Feed` 500），旧板转储尾部的急停 ERROR 不再出现。`$Message/Level=Info`、`$GSTATE`=0(Idle)、`$MINFO` 四轴 0 / homed=false / extended=false，需重新收带→放带建立带长基准。
- 证据：`logs/dev-config-dump-20261113.txt`（旧板）、`logs/new-board-config-20261113.yaml`（新板出厂）、`logs/maslow-restore-20261113.yaml`（上传件）、`logs/new-board-config-after-20261113.yaml`（回读）。
- 工具：新增 `tools/fluidnc_cmd.py`（telnet 发指令取回显）、`tools/esp3d_upload.py`（ESP3D 文件上传）；`tools/ota_upload.py` 默认地址改为 `192.168.1.130`。
- 经验：Git Bash 里给 URL 传路径参数必须 `MSYS_NO_PATHCONV=1 MSYS2_ARG_CONV_EXCL="*"`，且脚本内的本地路径要写 `D:/…`，否则 `/maslow.yaml` 被改写成 Windows 绝对路径，设备返回 `status: Upload failed`。

## 落定失败处置分级（11-13 18:5x，镜像 `1855`，已于 11-16 09:58 刷写至 `192.168.1.78`）

- 现象：Jog Y-100 落定 4 s 超时，`longest_in_tolerance_ms=0`（一次都没全部进过 2.5 mm 门），`outside_mask=8`（仅 BR），峰 TL 0.388 / TR 0.070 / BL 2.305 / BR 2.753 mm。底边两根带都比指令少收 2.3~2.7 mm，顶边≈0，是收带方向的系统性滞后，不是单轴故障。
- 机械侧证据：同一份日志的放带段，TL 到 316 mm 时 ADC 仅 35，而 BL 到 509 mm 时 446.7、BR 到 594 mm 时 349.8，PWM 都已顶到 1023。放带本该最省力却顶满输出，说明 BL/BR 路径阻力明显大于顶边；收带更费劲，滞后就落在这两根上。**抬高门槛只会掩盖机械阻力**，方向应是查卷轴绕线叠层、导向轮与带的空程。
- 固件侧处置：`failApplyTension` 的 readyHold 分支不再第一次失败就 `markBeltPositionsStale()`。连续 3 次落定失败才判废（`MaslowCalibrationStability::maxConsecutiveSettleFailures`），落定成功清零。判定线与超时未改。
- 日志判读：保留基准时出 WARN `Ready hold stopped: motion endpoint did not settle; belt_reference_valid=1 error_mm … ; reference kept, miss 1/3, apply tension again before moving`；判废时出 ERR `… ; belt reference voided, run Retract/Extend before moving`。看到 `miss 2/3` 就该停下来查机械，不要连点三次把基准点废。
- 恢复动作：出现 WARN 后**不必收放带**，清报警（如需）→ 直接点张紧 → 继续点动。出现 `belt reference voided` 才需要完整收带/放带。
- 回退：刷回 `20261113-143500-保持环突破静摩擦-firmware.bin`（SHA `4b80e693…0ccc`）即回到「一次失败即判废」的旧行为；该镜像不含 16:40 的 `maxDrivePWM=800`，回退会同时退掉张紧采样权限，需一并考虑。
- 遗留：settle 段走 `MotorUnit::recomputeMotionPID()`，是纯 P + ±1023 限幅，**没有** breakaway assist（assist 只在 `recomputeCalibrationHold()` 里）。这才是「差 2.7 mm 就静坐 4 s」的机理。若机械侧查不出阻力来源，下一步是让 settle 段也能用带 assist 的保持环，而不是继续放宽门槛。

## HOLD_TRACE 与抖动排查（11-16 10:0x，镜像 `1040`）

- 现场读数：张紧后 settle 峰 TR 1.970 mm，下一轮 settle 峰 BL 4.653 mm（都是静止保位阶段），两次都超 2.5 mm 门但按新规则只判 WARN。
- 现有日志不足以定性：`MOTION_SETTLE` 只给窗口内峰值，「推—停—推」的粘滑极限环与一次性残余下垂在峰值上完全一样。故新增 `HOLD_TRACE`：每次落定成功后 3 秒、4 Hz、共 12 行，
  `HOLD_TRACE ms=250 err=TL/TR/BL/BR pwm=TL/TR/BL/BR assist=TL/TR/BL/BR`。
- 判读方法：
  - `err` 与 `assist` **周期性**爬升→掉零→再爬升（assist 在 0 与 ~380 之间摆动）→ 粘滑极限环，方向是降 assist 上限或加迟滞；
  - `err` 单调衰减、`assist` 长期为 0 → 一次性残余（运动末尾没跟到位），方向在运动末端，与保持环无关；
  - `pwm` 撞 ±1023 而 `err` 不动 → 该姿态下力不够，属机械/几何问题。
- **已试并否掉**：松手阈值 0.25→0.10 mm 且卸载 1200→400 PWM/s。仿真显示卸载变慢会在松手期间多冲 1.4 mm，且迟滞带内留下常驻推力（`assistOutput()==0` 断言失败），已全部撤回。拿到 `HOLD_TRACE` 波形之前不要再调这三个常数。
- 编码器容错边界：`maxTransientEncoderReadFailures=5` 只吸收零散失误；连续断流仍由 >100 ms 无样本判废，计数跳变仍立即判废，每秒 10% 失效率仍 panic。实测 11-16 那次是「1 次/秒」，属应当被吸收的范围。
