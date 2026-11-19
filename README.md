<img src="https://github.com/bdring/FluidNC/wiki/images/logos/FluidNC.svg" width="600">

## 水平 17 点校准判据（2026-11-19）

第 4 点到第 5 点的现场日志显示，左下带停在 517.710 mm，目标为 509.710 mm，收带输出达到该段上限 800 PWM。旧版在相差 8 mm 时暂停。新版给运动中短时落后的皮带留出追回余量，同时检查机头到点前皮带是否已跟上。

| 阶段 | 固件判据 |
| --- | --- |
| 首次拟合前的转点 | 收带侧偏差超过 5 mm 开始减速，达到 12 mm 暂停。到点时各跟踪带均须回到 5 mm 内并保持 150 ms。 |
| 首次拟合后的转点 | 四带参与跟踪，4 mm 暂停，到点需在 2 mm 内保持 150 ms。 |
| 到点收带 | 水平建锚采用 20 秒渐增加力，检测到拉紧即进入下一步。前六点依次拉紧下方两带，每条带各有 30 秒超时。 |
| 前六点稳定采样 | 在 8 秒内取得连续 750 ms 的稳定窗口。每条带偏离保持目标最多 2.5 mm，窗口内带长波动最多 0.5 mm。 |

粗校准在偏差到达 11.95 mm 时就开始检查是否有进展，避免读数长期停在 12 mm 边缘。若同一条带主导偏差且 2 秒内未追回至少 0.5 mm，固件急停并报告带名。全程超时、编码器反馈失效和反复越过目标也会触发保护。

11 月 6 日成功轮记录的 15 mm 是重复采样容差。此次 12 mm 是粗校准转点的试验值。主机回归覆盖第 5 点左下带落后 8 mm 后追回、左下带持续不动触发停机，以及稳定采样在 ±2.5 mm 边界的通过和拒绝。实机能否完成该段仍需校准验证。

## 水平 17 点校准的转点与采样（2026-11-18，本地验证）

实机版本 `0132460` 在第 7 点采样后进入第 8 点的移动时，两次出现不同的故障。一轮左下带偏差持续在 +4.094 mm。另一轮右下带偏差依次出现 +14.317、−6.178、+27.560 mm，随后达到 +31.065 mm，多条带在 ±1023 PWM 间反向，最终以右下 +8.810 mm 超时。该轮第 7 点的 1.053 mm 是重复采样的最大波动。

- 水平 `bootstrap17` 转点使用单独的速度阻尼控制参数。位置跟踪带的输出上限为 800 PWM，变化率上限为 2500 PWM/s。连续更新轨迹目标时保留阻尼和输出历史。Ready 点动参数 `$MTUNE` 只影响原有运动路径。
- 首次拟合前，先给伸长侧放带，再以实测起始带长叠加该段的几何带长变化。收带侧进入 2 mm 并稳定 150 ms 才结束转点。首次拟合后，四条带均参与跟踪和到点判定。采样保位用独立的 600 PWM 参数。
- 跟踪偏差达到 4 mm 时暂停轨迹。若同一条带持续主导偏差且 2 秒内未缩小至少 0.5 mm，停止驱动。如果同一条跟踪带先后越过目标两侧的 4 mm 边界，且连续两次反向间隔在 2 秒内，也停止驱动并报告带名。反馈失效、整段超时仍会终止转点。
- 本地模拟覆盖 17 点网格的全部转点、第 4→5 点大初始偏差、收带侧卡住，以及第 7、8 点反向超调。用当前拟合器重算 11 月 10 日归档的 17 组带长，最终 RMS 为 1.52453 mm，最大残差为 3.63355 mm。新控制参数仍需用新采集的实机数据验证。
- 完整主机套件共 77 项，其中 75 项通过。`test_encoder_feedback.py` 的两项既有测试在提取旧源码片段时出错。构建目标为 `wifi_s3`。本次为本地构建，未执行 OTA。

## 历史版本 `0132460` 的采样恢复（2026-11-18）

11 月 10 日 18:51 的实机完成了水平 `Find Anchors / bootstrap17`。该轮 17 点拟合 RMS 为 **1.524 mm**，最大单带残差为 **3.633 mm**。这些数值描述历史带长拟合结果。新构建的拟合结果和实际刀尖 XY 精度均需分别实测。

### 恢复了哪些动作

- 前六点沿用「四带初拉紧 → 固定上方两带参考 → 下方两带依次拉紧 → 带长稳定后采样」。水平建锚的判紧动作恢复为达标即停。采集器再次请求拉紧时，占空比从零重新爬升，包括第 7 至 17 点的重复采集。
- 前六点采样保位恢复历史阻尼控制，位置增益 300，速度阻尼 8，速度滤波 20 ms，输出上限 600 PWM，变化率上限 2500 PWM/s。此阶段关闭后来加入的静摩擦辅助加力。25 mm 持续满输出保护按实际的 600 PWM 上限判断。
- 改动限于水平 17 点建锚。日常收带、Apply Tension、点动和运动后落定沿用各自的控制参数。固件保留编码器反馈检查、拉紧堵转断输出、急停和后段四带轨迹跟踪。稳定采样仍要求四带同时处于目标 ±1 mm 内，连续 750 ms 内波动 ≤0.5 mm。

### 版本依据和复验

11 月 10 日晚间日志从第 13 点开始，保留了最终 17 组数据。由归档 CSV 的 68 个带长残差复算得到 RMS 1.52453 mm、最大值 3.63372 mm。次日上午刷机前的 8 MB 备份中，启动分区 app0 的应用与 `maslow-s3-calibration-hold-damped-20261110.bin` 逐字节相同，SHA-256 为 `0cd999d7110e8b003d9cec6576e2274ad362bb23bd2d77727b5306b06606f2a5`。11 月 11 日 15:28 完成的另一轮实机日志记录了前六点的 600 PWM 保位参数。11 月 10 日成功当刻的镜像哈希仍缺少直接记录。

历史记录可在开发机 `D:/MaslowDev/logs/` 下按文件名复查：

- `calibration17-user-success-20261110-snapshot-20261111.log` 和 `calibration17-user-success-20261110-measurements.csv` 保存晚间成功轮的串口输出和带长数据。
- `saved-anchor-restore-preflash-20261111.bin` 和 `saved-anchor-recovery-before-20261111-102459/manifest.json` 可用于核对镜像和源码快照。
- `calibration17-recheck-20261111.log` 保存次日从前六点到全部完成的记录。

本次验证使用 `platformio run -e wifi_s3` 和 `python -m unittest discover -s FluidNC/test/Maslow -p "test_*.py" -v`。S3 编译成功，76 项主机测试通过 74 项。新增回归逐帧对照旧版阻尼输出，并覆盖重复判紧和故障断输出。其余两项在 `test_encoder_feedback.py` 提取旧源码片段时出错，已在改动前的 `6d32f82` 复现。

实机对照时，使用相同的水平 17 点配置、工作面和起始摆位，记录本次固件版本、从第 1 点起的串口输出和最终拟合结果。特别比较第 2 点采完到第 3 点移动时的左上目标与实测带长。11 月 18 日故障轮该处曾差 296.293 mm；前六点按计划 XY 判定移动结束，这次恢复仍保留该历史行为。最终以完整 17 点、各点带长及拟合 RMS／最大残差评估恢复效果。

## Introduction

**FluidNC** is a CNC firmware optimized for the ESP32 controller. It is the next generation of firmware from the creators of Grbl_ESP32. It includes a web based UI and the flexibility to operate a wide variety of machine types. This includes the ability to control machines with multiple tool types such as laser plus spindle or a tool changer.  

## Firmware Architecture

- Object-Oriented hierarchical design
- Hardware abstraction for machine features like spindles, motors, and stepper drivers
- Extensible - Adding new features is much easier for the firmware as well as gcode senders.

## Machine Definition Method

There is no need to compile the firmware. You use an installation script to upload the latest release of the firmware and then create [config file](http://wiki.fluidnc.com/en/config/overview) text file that describes your machine.  That file is uploaded to the FLASH on the ESP32 using the USB/Serial port or WIFI.

You can have multiple config files stored on the ESP32. The default is config.yaml, but you can change that with [**$Config/Filename=<myOtherConfig.yaml>**](http://wiki.fluidnc.com/en/features/commands_and_settings#config_filename)

## Basic Grbl Compatibility

The intent is to maintain as much Grbl compatibility as possible. It is 100% compatible with the day to day operations of running gcode with a sender, so there is no change to the Grbl gcode send/response protocol, and all Grbl gcode are supported. Most of the $ settings have been replaced with easily readable items in the config file.


## WebUI

FluidNC includes a built-in browser-based Web UI (Esp32_WebUI) so you control the machine from a PC, phone, or tablet on the same Wifi network.

## Wiki

[Check out the wiki](http://wiki.fluidnc.com) if you want the learn more about the feature or how to use it.

## Credits

The original [Grbl](https://github.com/gnea/grbl) is an awesome project by Sungeon (Sonny) Jeon. I have known him for many years and he is always very helpful. I have used Grbl on many projects.

The Wifi and WebUI is based on [this project.](https://github.com/luc-github/ESP3D-WEBUI)  

## Discussion

<img src="http://wiki.fluidnc.com/discord-logo_trans.png" width="180">

We have a Discord server for the development this project. Ask for an invite


## Donations

This project requires a lot of work and often expensive items for testing. Please consider a safe, secure and highly appreciated donation via the PayPal link below or via the GitHub sponsor link at the top of the page.

[![](https://www.paypalobjects.com/en_US/i/btn/btn_donateCC_LG.gif)](https://www.paypal.com/donate/?hosted_button_id=8DYLB6ZYYDG7Y)


## Automatic Firmware Compilation

When a user comments "please build" or "/build" on a pull request, a GitHub Action automatically compiles the firmware and posts a comment with download instructions. The compiled `firmware.bin` file is available as a downloadable artifact from the Actions tab.

## Development Commands

Two useful command from the platform IO terminal are 

pio run -e wifi_s3 -t  erase

pio run -e wifi_s3 -t uploadfs

to erase and upload the file system if the UI is not responding.
