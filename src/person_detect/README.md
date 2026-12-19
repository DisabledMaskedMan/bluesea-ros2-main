# person_detect

ROS 2 Bool 话题控制板卡人员安全 SDK 1.4.x；默认同时启用 fork、front。nav6_cpp 的程序和触发时机保持不变。SDK 分别运行两路相机和模型实例，统一仲裁语音及软急停；不修改车辆路线、运动和激光接口。

## 构建运行

使用 Jazzy 系统 Python，不切换到 Conda 运行 ROS：

    source /opt/ros/jazzy/setup.bash
    cd /path/to/your/ros2_ws
    colcon build --packages-select person_detect --symlink-install
    source install/setup.bash
    ros2 run person_detect person_detect_node

或：

    ros2 launch person_detect person_detect.launch.py direction:=both

启动只查询状态，等待消息；退出不自动停止保护。不要同时运行多个控制同一方向的节点。

## 消息

以下命令真实启停保护，现场确认后使用：

    ros2 topic pub --once /person_detect std_msgs/msg/Bool '{data: true}'
    ros2 topic pub --once /person_detect std_msgs/msg/Bool '{data: false}'

- true 按 fork、front 顺序调用 start(coexist=True)，两路都 running=true、ready=true 才报告全部启动。ready 不是行驶许可。
- false 分别调用 stop()，两路都 running=false、stop_complete=true 才报告全部关闭。相机、模型和后台推理保留。
- 一路失败继续处理另一路，不自动关闭已成功启动的保护；失败后只查询，重新发消息才重试。
- 回调只记录最新指令，单线程串行调用 SDK；启动期间收到 false，当前调用结束后停止，不再启动待执行方向。
- 日志标记 [fork]、[front]。查询失败是未知状态，不能当作已停。
- 相对话题 person_detect 默认为 /person_detect；可靠、易失 QoS，深度 10，支持名称重映射和命名空间。

## 启动参数

|参数|默认值|说明|
|---|---|---|
|sdk_root|~/shijue_nav|设备上单独安装的 SDK 根目录|
|direction|both|both、fork 或 front|
|poll_interval|1.0|查询间隔，秒|
|start_timeout|45.0|每路启动超时，秒|
|stop_timeout|30.0|每路停止超时，秒|
|status_timeout|5.0|每路查询超时，秒|

参数仅启动时读取，时间值须为有限正数。优先导入已安装的兼容 SDK；仅模块不存在时加载 sdk_root/person_safety_sdk 中源码，不掩盖内部导入异常。双向功能要求 SDK 1.4.x。

## 自启动和退出

开机服务、驻留 SDK 和相机/模型预加载由设备部署包单独提供。本仓库不包含 SDK 实现或这些设备服务文件。ROS 节点仍手动启动。SDK 驻留代码更新后要重启相应服务；修改 service 文件先 daemon-reload。

Ctrl+C、SIGTERM 只结束 ROS 节点，丢弃未执行指令，等待当前 SDK 调用返回，不调用 stop。关闭保护需重新运行节点并发送 false。显式指定 SDK 子进程解释器时，进程调用等待上限为配置值加 10 秒；默认直接接口模式遵循底层等待。

仲裁故障恢复后可能保留停车，需显式 false 清理两路会话并检查车辆反馈，再发送 true。外部或归属不明的停车不盲目解除。停车释放字段仅记录，不能替代检测停止条件。

## 测试

    PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=src/person_detect python3 -B -m unittest discover -s src/person_detect/test -v
    colcon test --packages-select person_detect --event-handlers console_direct+
    colcon test-result --test-result-base build/person_detect --verbose

本地缺少 ROS 2 时跳过 ROS 节点测试。自动测试不调用真实 SDK 启停；真实双向报警、停车及解除需要现场验收。

维护日期：2026-11-23。
