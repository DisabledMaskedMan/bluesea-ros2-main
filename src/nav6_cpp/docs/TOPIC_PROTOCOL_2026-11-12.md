# 启动与完成接口（2026-11-12）

本次协议更新替代此前交接文档中的 Empty 启动和大写 OK 完成通知；历史文档保留原记录。

- 订阅 /agv/pickup_status，std_msgs/msg/String，严格小写 ok 请求启动，忙时拒绝、不排队；其他内容忽略。
- 发布 /agv/navigation_status，std_msgs/msg/String，每成功完成一轮完整往返后一次小写 ok。返程停稳、参数恢复及进度保存成功之后通知；失败、取消、shadow 不通知。多轮逐轮通知。
- 配置 ros_communication.trigger_topic 和 roundtrip_done_topic；两个名称须不同。修改后重启生效。完成话题 QoS 保持 Reliable、Volatile、depth 10；启动订阅 Reliable、Volatile、depth 1。
- 键盘和 Action 接口不变，完成通知统一使用小写 ok。物理运动、到点抬叉0.08米及持高返程逻辑不变。

监听完成：

ros2 topic echo /agv/navigation_status std_msgs/msg/String

请求启动（仅人工确认现场安全后执行）：

ros2 topic pub --once /agv/pickup_status std_msgs/msg/String '{data: "ok"}'

默认一轮。外部请求方每次只发送一次；没有请求ID或去重协议，任务结束后的新 ok 会启动新任务。完成通知不补发，接收端应在请求前订阅。
