# 起点等待停稳（2026-11-14）

收到启动 ok 后，ORIGIN_BASELINE 不再因第一帧仍有速度立即失败。
先被动等待控制器 211=0、212/213 无故障、车辆连续独立反馈满足原停稳门限，
并等到停稳后发起的新安全状态应答，再建立起点并进入原准备/取货流程。

- 等待总时限复用 motion_control.hardware.stop_timeout_s（现场12秒）。
- 连续样本数复用 hardware.stable_samples（现场3），不重复计算缓存帧。
- 原速度/角速度、安全、定位新鲜度、地图、基线漂移检查保留。
- 等待期间车辆移动只重置连续停稳段，起点取最后确认的实际位置。
- 等待不发遥控、叉高、162、clearTask 或 softScram 命令；不接管外部任务。
- 超时、故障、取消仍失败，不发布成功 ok；等待计入已有 ok→ok 总耗时。
- origin_wait_started/stationary/failed 与 origin_baseline_verified 记录时限、
  实际等待时间和原始反馈时间戳，便于排查下一次等待。
- 去程、TABLE返程、remote_direct 及当前现场参数保持原行为。

必要测试：先运动后停稳（含60001保留提示）、持续运动超时、取消、急停；
另回归一次关闭启动抬叉的原准备流程。全部模拟端点仅使用localhost。
