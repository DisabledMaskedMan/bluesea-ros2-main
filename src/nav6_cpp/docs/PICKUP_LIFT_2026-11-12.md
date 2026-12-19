# 到点抬叉及持高返程（2026-11-12）

行为：取货到点并通过原低位停车验收 → 舵轮回中 → 原地抬叉并稳定 → 恢复去程参数 → TABLE 返程 → 原点停稳并恢复参数 → 发布逐轮 OK。

配置位于 config/config.yaml 的 motion_control.mission.pickup_lift：target_height_m=0.08、tolerance_m=0.01、timeout_s=25.0。

0.08 m 为绝对叉高。到位窗口为 0.07～0.09 m；至少 3 个独立的 0x20 实测反馈、连续 0.3 s、高度跨度不超过 0.002 m。后两项复用 hardware.startup_height_settle_s、startup_height_stability_span_m，样本数复用 hardware.stable_samples。修改后重启。缺少整个 pickup_lift 块的旧配置使用上述默认值；配置块存在时要求三项完整。加载时要求整个抬叉窗口高于进叉低位窗口，且不超过 mission.runtime_guards.max_fork_height_m。

进叉低位目标仍是 target_height_m: 0.035；检测高度仍是 detect_height_m: 0.1。到点抬叉完成后，返程两个 TABLE 节点均使用配置的抬叉目标高度；途中及原点保持此高度，没有自动降叉。下一轮按原流程升至 0.1 m 检测。

finish_pickup 通过可选阶段回调报告 PICKUP_LIFT，键盘、话题及 Action 共用相同任务实现，ROS 消息类型不变。0x48 指令至多发送一次；已处于目标窗口只做稳定确认。应答丢失不自动重发，不进入返程。0x20 高频反馈与既有 1 Hz getAgvStatus 采集保持分离，不新增安全状态轮询。

抬叉时保持现有控制权和零速发送，复用有效停车证据，并反复检查最新实际轮速、定位漂移、地图、安全状态、任务空闲及 TABLE 故障。反馈缺失或超龄、取消、车辆移动、定位超限、安全异常、超时或高度保护触发，均禁止返程并进入既有异常收尾。正常抬叉不再套用进叉低位门限；抬叉中保留最低高度、目标窗口外的既有超调余量和总高度保护，稳定后严格检查抬叉窗口。返程仍保留相对抬叉稳定实测高度的漂移保护。

新增事件：pickup_lift_command、pickup_lift_command_skipped、pickup_lift_feedback、pickup_lift_stable。记录目标值、实际值、独立反馈时间和耗时。完成通知依旧仅在返程停稳、参数恢复及进度保存后触发；shadow 无控制写入。不修改软暂停处置策略。

验证入口：test/pickup_lift_integration.py（实际 finish_pickup / return_to 配合回环模拟器）、test/core_test.cpp（配置兼容/拒绝条件、容差边界、重复样本、稳定时长和跨度）、原全套回归及 test/ros_roundtrip_integration.py。原 oracle.json 不修改。交付状态、测试报告、源码哈希和回退步骤见工作区 nav6_backups/pickup_lift_20261112/STATUS.md。

板卡安装后仍需人工触发实车往返，观察抬叉稳定、持高返程及 OK 通知；离线模拟不代替机械承载和现场运动验收。
