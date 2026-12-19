# nav6_cpp

这是 nav6 的 ROS 2 Jazzy C++ 功能包。核心模块分为检测、运动控制、ROS 通讯和只读 WebServer，车辆协议、配置和任务记录放在配套辅助模块中。

`nav6_node` 和 `nav6_keyboard` 是两个不同的程序：`nav6_node` 是 ROS 2 服务端，创建 Action、订阅 `/scan` 和触发 topic、执行任务并启动网页；`nav6_keyboard` 只是 Action 客户端，负责把回车转换成一个任务请求。因此必须先运行 `nav6_node`，再运行键盘程序。只启动键盘程序时，找不到 Action 服务是正常现象。

节点默认从 `config/config.yaml` 加载参数。`nav6_node` 是 Action 服务端和任务执行节点；`nav6_keyboard` 只是 Action 客户端，必须在 `nav6_node` 已经运行后才可以触发任务。

检测 ROI 的 `detection.lidar.beam.roi` 使用 AGV 车体 B 坐标，顺序为 `[X最小, X最大, Y最小, Y最大]`。程序根据 `extrinsics` 自动逆变换为雷达 Lu 坐标四边形后检测；只读网页将雷达点云、双 ROI 及地图位姿统一转换到车体 B 坐标显示；地图位置使用车头角加 π 换算，位姿箭头表示货叉前向。雷达原点及其 B 系 X/Y/Z 坐标直接读取外参，无真实定位时也显示。雷达 Lu 坐标包含 `upside_down` 的倒装修正，与实际检测坐标一致。

并排齐平双箱使用 `detection.lidar.beam.dual_box`：优先按实测接缝分割，未采到接缝时仅在完整端点及严格尺寸条件下推算，并增加三帧地图坐标确认。配置、诊断、测试及平直板面推算歧义见 [双箱接缝检测说明](docs/DUAL_BOX_SEAM_2026-11-23.md)。

修改源码目录的 `src/nav6_cpp/config/config.yaml` 后，需要重新 `colcon build` 并重新 `source install/setup.bash`，因为运行时默认读取的是 `install/nav6_cpp/share/nav6_cpp/config/config.yaml`。也可以用 `-p config_file:=/绝对路径/xxx.yaml` 显式指定配置；配置只在节点启动时读取，修改文件不会改变已经运行的节点。

## 启动顺序

板卡上先打开第一个终端：

```bash
source /opt/ros/jazzy/setup.bash
source ./install/setup.bash
ros2 run nav6_cpp nav6_node
```

如果原来的 Python `web_monitor.py` 已经占用 8881，先复制配置并关闭 C++ 网页：

```bash
cp ./install/nav6_cpp/share/nav6_cpp/config/config.yaml /tmp/nav6-run.yaml
sed -i 's/^  enabled: true/  enabled: false/' /tmp/nav6-run.yaml
ros2 run nav6_cpp nav6_node --ros-args -p config_file:=/tmp/nav6-run.yaml
```

看到类似下面的日志，说明服务端已经启动：

```text
nav6 C++ mode=shadow, trigger=/agv/pickup_status, action=/nav6/roundtrip
```

第二个终端检查 Action：

```bash
source /opt/ros/jazzy/setup.bash
source ./install/setup.bash
ros2 action list
```

应包含：

```text
/nav6/roundtrip
```

## 手动键盘触发

第三个终端运行：

```bash
source /opt/ros/jazzy/setup.bash
source ./install/setup.bash
ros2 run nav6_cpp nav6_keyboard
```

键盘操作：

- 回车：按配置执行单次往返：`default_cycles`、`default_pause_s` 和 `default_speed_scale` 提交一次往返任务，完成后等待再次回车或话题触发。
- `c` 后回车：取消当前任务。
- `q` 后回车：取消当前任务并退出键盘程序。

键盘程序出现 `Action 服务不可用` 时，先确认 `nav6_node` 终端没有退出，再运行：

```bash
ros2 node list
ros2 action list
```

## topic 触发

默认触发话题在配置中：

```yaml
ros_communication:
  trigger_topic: /agv/pickup_status
  roundtrip_done_topic: /agv/navigation_status
```

启动 `nav6_node` 后，在任意终端发送一次小写 ok 字符串：

```bash
source /opt/ros/jazzy/setup.bash
source ./install/setup.bash
ros2 topic pub --once /agv/pickup_status std_msgs/msg/String '{data: "ok"}' 
```

两个接口均为 std_msgs/msg/String。启动接口严格匹配小写 ok；空串、OK、带空格或换行等内容均忽略。topic 触发使用配置中的默认任务参数（默认一轮）。任务正在运行时再次发送会被拒绝，不会排队。完成一轮后仅在 /agv/navigation_status 发布一次小写 ok，不会回送到启动话题。

也可以确认话题和类型：

```bash
ros2 topic info /agv/pickup_status
```

## Action 触发

Action 可以单独指定轮数、暂停时间和速度比例：

```bash
ros2 action send_goal /nav6/roundtrip nav6_cpp/action/Roundtrip \
  "{cycles: 1, pause_seconds: 0.0, outbound_speed_scale: 0.2}"
```

## 查看任务状态

```bash
ros2 topic echo /nav6/state
```

状态包含扫描健康度、检测状态、任务阶段、轮次、进度、车辆位置、固定起点、采用目标和失败信息。

## 模式说明

默认建议使用：

```yaml
motion_control:
  mode: shadow
```

`shadow` 会读取状态、接收 `/scan`、配对定位并计算目标，但不会发送速度、舵角、叉高、运动参数、返程路线、`clearTask` 或 `softScram` 写命令，所以车辆不会运动。

只有在完成只读检查和受控验收后，才将配置改为：

```yaml
motion_control:
  mode: live
```

`live` 会连接 TABLE `6060` 和底盘 `1202`，执行去程、降叉、贴货确认、抬叉和可配置返程。`return_route.mode: table_direct`（默认）通过 TABLE 从取货后当前点发送直线到 `final_approach.target_pose`；设为 `remote_direct` 时使用1202遥控倒序跟踪本轮去程轨迹。建议先把 `default_cycles` 设为 `1`，把 `default_speed_scale` 设为较低值，并使用独立配置文件：

```bash
cp ./install/nav6_cpp/share/nav6_cpp/config/config.yaml /tmp/nav6-live.yaml
sed -i 's/mode: shadow/mode: live/' /tmp/nav6-live.yaml
# 默认单次往返 default_cycles: 1
sed -i 's/default_speed_scale: 1.0/default_speed_scale: 0.2/' /tmp/nav6-live.yaml
```

## 车辆反馈与定位来源

正式默认使用真实反馈模式（pose_prediction.enabled: 0）：独立连接按 hardware.feedback_poll_hz: 20.0 合并读取 TABLE 0x100、0x20和uint8的0x55；另一连接按 hardware.status_poll_hz: 1.0 读取 getAgvStatus。控制和1202发送保持10 Hz，慢状态RPC不会阻塞高频采集或发送。

0x100 请求为 address: "100"、len: 12、type: float，返回 [x,y,yaw]。按用户确认，0x20同为12字节，返回 [有符号轮速m/s, 舵角rad, 叉高m]；0x24、0x28分别对应舵角和叉高。getAgvStatus提供地图名、运动状态与安全字段，其位置不参与控制。原始0x20数组及请求/响应时间写入sample日志。中心速度与角速度由真实轮速/舵角和0.9m轴距换算。

高频定位/舵角/叉高采用feedback_max_age_s: 0.30秒；安全状态仍用status_cache_max_age_s: 1.5秒。二者独立校验，不互相刷新时间戳。任何必要反馈超龄先零速保持，恢复需新鲜安全状态和独立真实停稳反馈，不使用预测填补断流。

任务 `events.jsonl` 对每次 1202 速度报文写入 `drive_command_sent`，对写入失败或结果不确定的尝试写入 `drive_command_send_failed`。事件包含每个车辆会话内的序号、发送调用起止单调时钟、控制器期望速度、斜坡限速后的轮速、报文 `xvel`、舵角/舵角速率及原始 JSON 报文；启动与显式零速帧也会记录。`write_completed` 表示 WebSocket 写操作完成，不代表底盘物理速度反馈或驱动器执行确认。`remote_direct` 返程使用1202逐帧报文，与去程相反的xvel符号，沿本轮实测轨迹倒序跟踪；`table_direct` 不发送1202返程运动指令，而是下发两点直线 TABLE 路线。

## 8881 端口冲突

网页服务默认绑定 `127.0.0.1:8881`。检查占用者：

```bash
ss -ltnp | grep 8881
ps -ef | grep -E 'web_monitor|nav6_node' | grep -v grep
fuser -v 8881/tcp
```

`Address already in use` 表示启动中的这个进程无法绑定 8881，不是 YAML 的 `shadow/live` 模式错误。常见情况是旧 Python `web_monitor.py` 仍在运行，或者上一个 `nav6_node` 实际没有退出。`Ctrl+C` 只会发送给按键所在的前台进程；如果按键发给了 `nav6_keyboard`，不会结束另一个终端中的 WebServer。若旧网页由 systemd、supervisor 或 launch 拉起，进程退出后还可能被自动重启。

确认 PID 后，若确定可以停止该进程：

```bash
kill <PID>
sleep 1
ss -ltnp | grep 8881 || true
```

若端口仍被同一个进程占用，再检查其父进程或管理服务，不要反复启动新的 `nav6_node`。不想停止旧 Python 网页时，可以关闭 C++ WebServer 后启动节点：

```bash
cp ./install/nav6_cpp/share/nav6_cpp/config/config.yaml /tmp/nav6-run.yaml
sed -i 's/^  enabled: true/  enabled: false/' /tmp/nav6-run.yaml
ros2 run nav6_cpp nav6_node --ros-args -p config_file:=/tmp/nav6-run.yaml
```

如果是旧 Python 网页监控占用，可以选择：

1. 保留旧网页，按上面的方式在临时配置中关闭 C++ `webserver.enabled`。
2. 停止旧网页服务后再启动 C++ 节点。
3. 修改 C++ 配置中的 `webserver.port` 为其他端口。

`Ctrl+C` 只会结束当前前台程序。若 `web_monitor.py` 由 systemd、supervisor 或 launch 启动，退出后可能自动重启；此时需要停止对应服务，不能只重复按 `Ctrl+C`。

## 网页监控

C++ 网页默认地址：

```text
http://127.0.0.1:8881
```

接口：`/api/state`、`/api/snapshot`、`/api/health`。网页只读，不能触发任务、取消任务、修改参数或发送车辆命令。

## 重新编译

```bash
cd .
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nav6_cpp
source install/setup.bash
```

## 离线测试

```bash
cmake -S src/nav6_cpp -B /tmp/nav6-cpp-build -DNAV6_STANDALONE=ON
cmake --build /tmp/nav6-cpp-build -j2
ctest --test-dir /tmp/nav6-cpp-build --output-on-failure
```

集成测试按 `nav6_mock_<场景>` 独立注册，每个场景最多 130 秒。模拟器和驱动均检查车辆地址仅为 `127.0.0.1`；没有 socket 权限时以 77 退出，由 CTest 标为 `Skipped`，不算流程通过。成功及失败场景的配置、车辆命令、阶段日志和结果保存到 `/tmp/nav6-regression/<场景>/`。

normal和slow_read采用独立相位20 Hz真实定位；slow_read延迟低频安全状态，验证其不阻塞高频反馈及完整往返。新增feedback_gap、pose_outage、motion_outage、feedback_bad_length、feedback_nonfinite验证先停车再恢复或持续抑制运动。shadow不建立速度接口或写车辆。

## 20 Hz真实定位与可选历史外推

默认控制直接使用最新真实0x100定位；雷达扫描只在前后真实定位之间插值，最大配对间隔0.15秒，没有后帧时等待，禁止用命令外推。定位请求/响应中点作为测量时间代理，不声称它是设备内部时间戳。静止时相同坐标可以是独立读取，变化量为零本身不等于断流；运动时仍执行定位停滞保护。

车辆原点为从动轮中点，轴距0.9m。内部速度为车体中心速度，协议xvel为有符号舵轮轮速：v_center=xvel*cos(delta)，yaw_rate=xvel*sin(delta)/L。去程为负xvel。实际发送换算使用真实舵角，并在实际与目标舵角间取保守余弦包络；轮速、横向加速度、加速与0.4m/s中心速度上限独立于预测开关。规划、PID和发送软件工作舵角统一75度（1.308996939 rad），不实现90度枢轴转向。规划上限不得超过PID上限，PID上限不得超过发送层上限。

冻结前每个控制周期最多根据最新真实定位重规划一次；普通定位到达不清空目标稳定帧窗口，也不重置PID历史。确认目标变化可重规划并重置误差；冻结后保留完整曲线与直线段。批次返程验收起点固定，返程冻结使用每轮独立采集的真实去程轨迹。

pose_prediction.enabled: 1保留旧命令预测模式用于对照：使用原低频状态/定位/叉高采样、0x24初始化与命令积分、同刻校正。使用该模式时需配套设置perception.max_pose_gap_s和降叉反馈年龄，不能直接套用真实模式0.15秒配对间隔。原oracle.json保持不变，旧数值测试显式固定其原模型配置。

### 前段曲线与固定末端直线

去程从起点使用曲率连续五次 Hermite 曲线，在 **AGV 原点位于货架端面前 1 m** 处与端面法向中心线相切衔接，再沿该直线穿过检测端面中心，到达端面内 0.563 m 的取货终点。末端直线总长为 `prealignment.terminal_straight_front_clearance_m + detection.lidar.pickup.insertion_depth_m`，默认 `1.0 + 0.563 = 1.563 m`。距离均指 AGV 原点沿货架法向到相应平面的距离，不是雷达距离或曲线弧长；当前 `front_reference_offset_m: 0`，端面参考点即检测直线中心。

新增参数位于 `motion_control.mission.prealignment.terminal_straight_front_clearance_m`，必须为有限正数。直线起点固定，不随自适应曲率搜索移动。前段仍满足原机械曲率和入口约束，检查包括衔接点**曲线侧**的曲率；可用曲线长度小于 `minimum_curve_length_m` 或曲率不可行时返回 `no curvature-feasible pickup path`。起点已在末段内时直接使用直线参考，不在末段重新生成对正曲线。五次曲线以实测舵角换算的起始曲率为边界，衔接处位置、切线和曲率连续，曲率收敛到零。普通定位只更新跟踪，不改变路径；稳定目标变化才重规划，冻结后完整路径保持。

末段参考横偏、航向偏差和曲率前馈均为零，实际横偏及航向误差仍由闭环转向纠正，舵角不会被锁死为零。初次规划、目标更新及冻结前重规划共用固定末段规则，冻结后保持整条路径。`entry_front_clearance_m: 0.65` 仍是独立进架保护线，进架保护与返程路线机制保持，反馈时效按本节20 Hz规则处理。`adaptive_enabled`、`progress_ratio`、`gate_margin_m`、`candidate_step_m` 和 `minimum_completion_remaining_m` 保留供四参数旧规划对照接口使用；正式 Mission 始终传入固定末段余距。

`pickup_path_diagnostic` 增加 `fixed_terminal_straight`、`terminal_straight_remaining_m`、`selected_completion_remaining_m`、`completion_pose`（地图系衔接点 `[x,y,yaw]`）、`curve_length_m`（曲线可用纵向长度）和 `failure_reason`。固定模式的搜索上下界均为固定余距，`adaptive=false`、`step_m=0`；失败也记录原固定衔接点，不缩短直线段。

`nav6_terminal_path_test` 覆盖旋转货架、横偏/角差、完整直线采样、衔接连续性、端点曲率、短曲线拒绝、已在末段、重规划/冻结以及正常/延迟降叉的离线 Mission 闭环仿真。Python `oracle.json` 保持不变，oracle 测试继续对照原几何、速度、四参数旧规划和转向结果；旧 Mission 数值轨迹不再代表正式固定末段行为，由新版专项和 loopback 正常/慢反馈/失败回归验收。

速度TTL仍为0.35秒。降叉要求真实定位/叉高年龄不超过lower_feedback_sample_max_age_s（默认0.15秒），低频安全状态年龄另行检查。超龄先零速等待，降叉只发送一次，应答不确定不盲目重发。取货降叉完成仅要求当前有效叉高位于hardware.lowered_height_min_m～lowered_height_max_m范围内，不再等待0.30秒、3个样本或高度波动窗口；进入范围后立即解除WAIT_FORK，反馈恢复后同样按当前高度判断。启动调叉和到货后抬叉仍使用原来的高度稳定确认；到点和停稳验收要求零速请求后的独立真实反馈，不把缓存重复计数。

网页estimate在真实模式来源为TABLE_0x100，其pose是最新真实定位，没有命令积分位移；雷达配对来源为real_pose_interpolation。配置启动时读取，更新后需重启节点。规划诊断增加algorithm、planning_max_steering_rad及固定衔接点，便于核对运行版本。nav6_feedback_test重放run_20261111073221全部7个规划起点：旧配置复现第7次失败，新固定末段75度配置通过；同时验证反馈协议、真实配对、旋转左右偏差及动态取货。

### 编译和启动检查

退出 conda base 环境，用系统 Python 编译，避免 ROS 接口生成器找不到 `em`：

```bash
cd .
conda deactivate
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nav6_cpp --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

明确创建 shadow 配置，不能凭示例日志判断当前模式（源码配置保留了已有 live 设置）：

```bash
cp src/nav6_cpp/config/config.yaml /tmp/nav6-shadow.yaml
sed -i 's/^  mode: .*/  mode: shadow/' /tmp/nav6-shadow.yaml
ros2 run nav6_cpp nav6_node --ros-args -p config_file:=/tmp/nav6-shadow.yaml
```

确认 `/scan` 新鲜、地图及 ROI 正确，再按本 README 的键盘或 topic 命令进行影子检查。键盘客户端可显式读取同一个配置：

```bash
ros2 run nav6_cpp nav6_keyboard --ros-args -p config_file:=/tmp/nav6-shadow.yaml
```

离线集成测试仅连接 127.0.0.1。原 `oracle.json` 不变，回归测试显式使用原 1.0 m 模型；新增外推用例采用 0.9 m。实车验收需要核对左右转符号、实际转舵速率和预测误差。本次构建验证不自动启动 live 节点或触发车辆任务。


### 2026-11-11 平滑路径与单次手动往返

默认 default_cycles: 1。键盘回车或 /agv/pickup_status 任一入口启动一次完整往返；返程停稳后等待再次手动启动，不重启程序、不排队。每次新任务重新采集起点、锁定目标并清空路径／轨迹状态。

prealignment.algorithm: quintic_hermite 为正式五次 Hermite；cubic 仅用于旧版本对照。steering_rate_budget_ratio: 0.5 预留闭环纠偏余量，必要时按路径转舵需求提前减速。保留0.4～0.6 rad/s分段速率、75度舵角与0.4 m/s中心速度上限。前馈使用当前路径曲率。

网页橙色为去程曲线、蓝色为固定1.563 m末段、灰虚线为实际轨迹；标注曲直衔接点和货架端面中心，显示路径版本、冻结、参考／实测舵角和限速状态。返程保留去程规划并明确标记；连接中断仅保留历史参考。


### 单帧状态与高频停稳验收（2026-11-11）

默认返程前暂停已取消（default_pause_s=0），Action显式pause_seconds仍有效。去程仍边降叉边行驶；进架保护、降叉新鲜度0.15秒和配对间隔0.15秒不变。

真实模式连续停稳计数来自20 Hz的0x20独立反馈，重复缓存不计数；去程保留0.5秒稳定时长。物理静止和叉高使用0x20，定位和漂移使用0x100，不再等待低频movement或状态速度归零。getAgvStatus仅由会话内唯一后台入口按1 Hz采集，用于地图与安全、故障检查，各流程复用最大年龄1.5秒的安全状态，不主动重复请求；高频反馈最大年龄仍为0.30秒且不能刷新安全状态时间戳。需要释放任务时另查getControlState与TABLE路线状态，轮速为零不能证明任务结束。

起点基线只需一次完整合格快照，首轮取货准备复用车辆会话和后台采样；调叉前仍要求至少3个独立高频停稳样本，持续停车期间可复用有效证据。新增stage_timing、origin_baseline_verified、status_poll_requested日志用于分析启动耗时、状态年龄和请求次数。检测叉高0.1m、降叉目标0.035m和调叉到位稳定0.3秒不变。

每成功完成一轮往返，返程停稳、运动参数恢复和进度记录成功后，在ros_communication.roundtrip_done_topic发布一次std_msgs/msg/String，内容严格为小写ok。默认话题/agv/navigation_status，可在config.yaml修改并重启生效；Reliable、Volatile、depth 10，接收端应先订阅。键盘、触发话题与Action一致；多轮逐轮发布，失败、取消和shadow不发布，发布失败只记日志、不补发、不重复动作。

到点、回中、参数恢复和返程准备在同一任务会话内复用停稳证据，参数恢复仍逐项读回，必要回中仍执行。非零行驶命令、实际运动、反馈超龄／读取失败、重连、地图或安全状态异常使证据失效；只有真实反馈重新合格才可继续。新任务不继承上次证据。起点基线仍保留原来的独立状态样本。

日志新增active_stop_status、stop_evidence_confirmed／reused／invalidated、pickup_stop_acceptance、pickup_center_finished、pickup_restore_finished、return_start_ack与return_route_state。所有仿真仅连接127.0.0.1；实车启动仍由用户每次手动触发。


## 通信隔离与0.40 m/s去程上限

hardware.request_timeout_s为普通控制/参数RPC预算，默认0.30秒；feedback_request_timeout_s与drive_send_timeout_s分别为高频查询和速度发送预算，默认均0.10秒，新键缺省时沿用原request_timeout_s。TTL校验使用发送专用预算，0.35秒TTL不变。状态查询和返程RPC仍使用各自原预算。反馈年龄上限0.30秒独立生效，降叉与定位配对仍为0.15秒。

普通读请求失败只重建任务控制连接，不停止20 Hz反馈线程、不清缓存。参数写入超时不重放，独立读回一致后才继续；运动和升降叉指令不自动重试。控制连接重建本身不清停稳证据，真实反馈断流、运动或安全异常仍清除证据；收尾在原总期限内重新确认高频停稳及主动安全状态，并核查位置、叉高及任务释放。正常成功和成功恢复不发送软急停，真实故障仍保护。

去程上限使用pose_prediction.max_center_speed_mps: 0.40，真实模式同样生效。这是中心速度上限，不是恒定速度或轮速；转弯、横向加速度、转舵预算、叉高、进架和停车包络继续限速。遥控返程独立使用return_route参数，车体速度上限0.8m/s，出架0.2m/s、弯道0.4m/s。vehicle_rpc记录通道、请求类型、地址、开始时间、耗时、预算及错误；pickup_speed_limit记录上层限速来源与实测中心/轮速，drive_command_sent记录最终发送。


## 2026-11-13 贴货确认与遥控返程

低叉末端对正后，0x55=0继续低速补进，0x55=1立即零速。补进默认0.05m/s，真实累计移动不超过0.30m、最多10秒；连续3个独立样本、至少0.10秒贴合并实际停稳（0.01m/s）后才允许抬叉。返程模式由 `return_route.mode` 决定：默认 `TABLE_RETURN` 在离开取货点累计3m后切回480区域0，`REMOTE_RETURN` 保持朝向倒车并跟踪本轮实测轨迹。新版本实车验收由用户人工触发。

### 外部软急停等待与恢复（2026-11-15）

启动准备完成后的去程、降叉、贴货及返程/正常收尾遇到外部软急停时，任务进入 WAIT_SOFT_PAUSE，等待 issoftpause/isSoftPause 和伴随诊断码10003清除后继续。nav6不会解除外部软急停，也不会因暂停发送clearTask或追加softScram。用户取消、通信失败和各模式原有独立故障仍走失败清理。

暂停时间从运行预算中扣除；反馈新鲜度、通信请求和速度命令TTL仍按真实时间。“ok→ok”与阶段日志记录包含等待的真实耗时。恢复后旧速度需求丢弃，从零加速；取货目标未冻结时必须由解除后的新检测重新支持，冻结后保留原目标。降叉高度进入配置范围即可，沿用高度立即满足规则。

TABLE执行额外以0.1秒周期读取软暂停状态，不恢复0x20/0x55或叉高、舵角等完整反馈检查。211在暂停中归零不算完成，解除后须先重新观察211=1再等待归零；恢复运行超时明确失败，不重发路线或启动。参数写入和480区域释放在暂停中等待，`table_change_480_enabled` 控制区域切换及人员检测联动。
