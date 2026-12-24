# Maslow_firmware 项目长期记忆

## 提交信息规范（用户指定，2026-12-24）
- 采用 Conventional Commits：`type(scope): 中文摘要`，冒号后空格。
- 常用类型：`fix` / `feat` / `perf` / `chore` / `diag`；校准相关 scope 用 `(calibration)`。
- 标题下用 `-` 列表逐条说明改动范围、保持不变的行为、验证结果与实测收益。
- 示例（用户确认的模板）：
  ```
  perf(calibration): 使用三段式 PWM 曲线加快四轴校准张紧
  - 仅调整 Find Anchors 的张紧斜率，四轴统一采用 300/220/180 PWM/s
  - 保留判紧条件、保力上限及普通收带和 Apply Tension 的行为
  - 19 项主机回归通过，实机完成 17 点校准且无超差重测
  - 按串口快照估算，校准耗时下限由约 718 秒降至 577 秒
  ```
