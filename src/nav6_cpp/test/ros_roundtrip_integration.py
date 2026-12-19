"""Real ROS transport, simulated vehicle only. Run in an isolated localhost ROS domain."""
import argparse
import json
import math
import os
import re
import signal
from pathlib import Path
import subprocess
import tempfile
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
import yaml
from nav6_cpp.action import Roundtrip
from mock_integration import Mock


class PauseMock(Mock):
    def __init__(self):
        self.pause_at=0.;super().__init__('normal')
    def tick(self):
        if getattr(self,'route_active',False) and not self.pause_at:self.pause_at=time.monotonic()
        if self.pause_at and .3<time.monotonic()-self.pause_at<1.7:
            self.route_start+=time.monotonic()-self.updated
        super().tick()
    def handle(self,c):
        result=super().handle(c)
        if c.get('cmd')=='getAgvStatus' and self.pause_at:
            age=time.monotonic()-self.pause_at
            result[0]['data']['issoftpause']=.3<age<1.7
            result[0]['data']['errorcode']=[10003] if .3<age<1.95 else []
        if c.get('command')=='get' and self.pause_at and .3<time.monotonic()-self.pause_at<1.7:
            for row in result[0].get('data',[]):
                if row['address']=='211':row['value']=[0]
        return result

def run_case(args, case):
    is_topic=case.startswith('topic')
    mock = PauseMock() if case=='topic_pause' else Mock('safety_fault' if case=='topic_failure' else 'cycles_second_fail' if case == 'action_partial' else 'normal')
    if case == 'shadow':
        mock.height = mock.height_target = .1
    out = Path(args.output) / case
    out.mkdir(parents=True, exist_ok=True)
    cfg = yaml.safe_load(Path(args.config).read_text())
    cfg['motion_control']['mission']['startup_lift']={'enabled':0 if args.startup_lift_disabled else 1}
    cfg['motion_control']['mission']['detect_height_m']=args.startup_height
    cfg['motion_control'].update(mode='shadow' if case == 'shadow' else 'live',
        record_directory=str(out / 'records'), original_project=str(out / 'unused_original'),
        default_cycles=2 if case=='topic_two' else 1, default_pause_s=0.)
    cfg['webserver']['enabled'] = False
    cfg['motion_control']['return_route']['mode']=args.return_mode
    cfg['motion_control']['return_route']['table_change_480_enabled']=args.release_162_enabled
    if args.return_mode=='table_direct':
        # The simulated rack is in front of the original pi heading on every
        # cycle; the field template's zero heading faces the opposite wall.
        cfg['motion_control']['return_route']['final_approach']['target_pose']=[0.,0.,math.pi]
    if args.return_mode=='remote_direct':
        cfg['motion_control']['return_route']['final_approach']['enabled']=0
    cfg['motion_control']['mission']['hardware'].update(table_url=mock.table_url, drive_url=mock.drive_url)
    cfg['motion_control']['mission']['initial_wait_s'] = 8.
    cfg['detection']['lidar']['extrinsics'].update(yaw_B_from_Lu_deg=0., translation_B_from_Lu_m=[0., 0., 0.])
    prefix = '/nav6_test_' + case
    if not args.configured_topics:
        for name in ('scan_topic', 'state_topic', 'trigger_topic', 'action_name', 'roundtrip_done_topic'):
            cfg['ros_communication'][name] = prefix + '/' + name
    path = out / 'config.yaml'
    path.write_text(yaml.safe_dump(cfg, sort_keys=False))
    assert mock.table_url.startswith('ws://127.0.0.1:') and mock.drive_url.startswith('ws://127.0.0.1:')
    geometry = next(x['scan'] for x in json.loads(Path(args.oracle).read_text())['geometry']
                    if x['name'] == 'front_0_noise_0_corner_False')
    node = rclpy.create_node('roundtrip_test_' + case)
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
    notices, states, person = [], [], []
    last_cycle=None
    def receive_state(msg):
        nonlocal last_cycle
        state=json.loads(msg.data);states.append(state)
        task=state['task']
        if not args.release_162_enabled and task['cycle']:
            key=(task['record_path'],task['cycle'])
            if last_cycle is not None and key!=last_cycle:
                # Disabled register control supplies no 162=1 edge to this
                # simulator; use cycle feedback to reset its contact latch.
                with mock.lock:
                    mock.second_cycle_started=True
                    mock.remote_started=0.
                    mock.contact_latched=False
            last_cycle=key
    subscriptions = [node.create_subscription(String, cfg['ros_communication']['roundtrip_done_topic'],
        lambda msg: notices.append((time.monotonic(), msg.data)), qos),
        node.create_subscription(String, cfg['ros_communication']['state_topic'],
        receive_state, 10),
        node.create_subscription(Bool, '/person_detect',lambda msg:person.append((time.monotonic(),msg.data)),qos)]
    scan_pub = node.create_publisher(LaserScan, cfg['ros_communication']['scan_topic'], 10)
    trigger = node.create_publisher(String, cfg['ros_communication']['trigger_topic'], 10)

    def scan():
        msg = LaserScan()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'test_laser'
        for k in ('angle_min', 'angle_increment', 'range_min', 'range_max'):
            setattr(msg, k, float(geometry[k]))
        with mock.lock:
            x, y, yaw = mock.x, mock.y, mock.theta + math.pi
        ranges = []
        for i in range(len(geometry['ranges'])):
            a = msg.angle_min + i * msg.angle_increment
            dx = math.cos(yaw)*math.cos(a) + math.sin(yaw)*math.sin(a)
            dy = math.sin(yaw)*math.cos(a) - math.cos(yaw)*math.sin(a)
            r = (4.5-x)/dx if abs(dx) > 1e-12 else math.inf
            ranges.append(r if r > 0 and math.isfinite(r) and abs(y+r*dy) <= .48 else math.inf)
        msg.ranges = ranges
        scan_pub.publish(msg)

    timer = node.create_timer(.03, scan)
    proc, keyboard = None, None
    client = ActionClient(node, Roundtrip, cfg['ros_communication']['action_name'])
    log = (out / 'node.log').open('w')
    goal_handle = None
    busy_trigger_sent = False
    invalid_payloads = ['', 'OK', 'Ok', 'ok ', ' ok', 'ok\n', 'START']
    try:
        node_env=os.environ.copy()
        if case=='topic_publish_failure':
            assert args.publish_failure_shim, 'publication fault shim required'
            node_env['LD_PRELOAD']=args.publish_failure_shim
        proc = subprocess.Popen([args.node, '--ros-args', '-p', 'config_file:=' + str(path)], stdout=log, stderr=log,env=node_env)
        ready = time.monotonic() + 20.
        while time.monotonic() < ready:
            rclpy.spin_once(node, timeout_sec=.02)
            if states and trigger.get_subscription_count() and scan_pub.get_subscription_count():
                break
            assert proc.poll() is None, 'ROS nav6 node exited; see node.log'
        else:
            raise AssertionError('ROS discovery timeout')
        if is_topic:
            graph = dict(node.get_topic_names_and_types())
            for name in ('trigger_topic', 'roundtrip_done_topic'):
                assert graph[cfg['ros_communication'][name]] == ['std_msgs/msg/String'], graph
            assert graph['/person_detect']==['std_msgs/msg/Bool'],graph
            # Invalid or differently cased strings must never start a task.
            for payload in invalid_payloads:
                trigger.publish(String(data=payload))
                until = time.monotonic() + .12
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=.02)
            assert not any(state['task']['busy'] for state in states), 'invalid payload started a task'
            assert not person,'invalid payload published person_detect'
            assert not list((out / 'records').glob('*/result.json')), 'invalid payload created a task'
            assert not any(ch=='drive' or c.get('command')=='set' or c.get('cmd') in ('softScram','clearTask')
                           for _,ch,c in mock.commands), 'invalid payload caused a control write'
        if case.startswith('action') or case == 'cancel':
            assert client.wait_for_server(timeout_sec=3.)
            goal = Roundtrip.Goal()
            goal.cycles = 2 if case in ('action_two', 'action_partial') else 1
            goal.pause_seconds = 1.2 if case == 'action_partial' else 0.
            goal.outbound_speed_scale = 1.
            future = client.send_goal_async(goal)
            while not future.done():
                rclpy.spin_once(node, timeout_sec=.02)
            goal_handle = future.result()
            assert goal_handle.accepted
            final = goal_handle.get_result_async()
        elif case == 'keyboard':
            keyboard = subprocess.Popen([args.keyboard, '--ros-args', '-p', 'config_file:=' + str(path)],
                stdin=subprocess.PIPE, stdout=log, stderr=log, text=True)
            # Let this newly created DDS client discover the Action service
            # before simulating the user's first Enter key.
            discovered = time.monotonic() + 5.
            while time.monotonic() < discovered:
                rclpy.spin_once(node, timeout_sec=.02)
                assert keyboard.poll() is None, 'keyboard exited during discovery'
            keyboard.stdin.write('\n')
            keyboard.stdin.flush()
        else:
            trigger.publish(String(data="ok"))
        deadline = time.monotonic() + 120.
        canceled = False
        repeated=False
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            assert proc.poll() is None, 'ROS nav6 node exited; see node.log'
            if not states:
                continue
            task = states[-1]['task']
            if is_topic and task['busy'] and not busy_trigger_sent:
                trigger.publish(String(data="ok"))
                busy_trigger_sent = True
            if case == 'cancel' and not canceled and task['stage'].startswith('TRACK'):
                goal_handle.cancel_goal_async()
                canceled = True
            if case=='topic_cancel' and task['stage'].startswith('TRACK'):
                # SIGINT invokes the production destructor's cancellation path.
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=25)
                for _ in range(10):rclpy.spin_once(node,timeout_sec=.02)
                terminal=(out/'node.log').read_text()
                records=list((out/'records').glob('*/result.json'))
                assert len(records)==1 and json.loads(records[0].read_text())['canceled']
                assert not notices and mock.soft_stops==1
                assert terminal.count('往返计时开始：已用 0.0 秒')==1
                assert '任务取消，已用 ' in terminal and '未发送完成 ok' in terminal
                assert '已发送完成 ok，本次往返总耗时' not in terminal
                (out/'events.jsonl').write_text(records[0].with_name('events.jsonl').read_text())
                (out/'commands.json').write_text(json.dumps(mock.commands))
                (out/'result.json').write_text(json.dumps(dict(success=True,case=case,notices=notices,task_result='canceled',vehicle_endpoints=[mock.table_url,mock.drive_url]),indent=2))
                print(case,'PASS cancellation timing',flush=True)
                return
            if not task['busy'] and task['result'] in ('complete', 'failed', 'canceled'):
                if case=='topic_repeat' and not repeated:
                    assert task['result']=='complete'
                    prior_path=task['record_path'];repeated=True
                    trigger.publish(String(data='ok'))
                    while time.monotonic()<deadline:
                        rclpy.spin_once(node,timeout_sec=.02)
                        if states[-1]['task']['record_path']!=prior_path:break
                    continue
                break
        else:
            raise AssertionError('ROS roundtrip timeout')
        # Allow queued volatile notifications to be delivered; no late replay.
        until = time.monotonic() + .5
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.02)
        expected = 0 if case in ('cancel', 'shadow','topic_failure') else 2 if case in ('action_two','topic_two') else 1
        task_count=2 if case=='topic_repeat' else 1
        total_expected=expected*task_count
        notice_expected=0 if case=='topic_publish_failure' else total_expected
        assert [data for _, data in notices] == ['ok'] * notice_expected, (case, notices, task)
        assert task['completed_cycles'] == expected
        arrivals = [state['task']['pickup_arrival'] for state in states if state.get('task', {}).get('pickup_arrival')]
        if expected:
            assert arrivals, 'no pickup error snapshot received through ROS state'
            saved = {}
            for arrival in arrivals:
                cycle = arrival['cycle']
                assert arrival['sign'] == 'vehicle_minus_target'
                assert all(abs(arrival['map_error_m'][i] - (arrival['vehicle_pose'][i]-arrival['target_pose'][i])) < 1e-8 for i in range(2))
                assert case=='topic_repeat' or saved.setdefault(cycle, arrival) == arrival, 'return overwrote the pickup snapshot'
            if case != 'action_partial':
                assert task['pickup_arrival']['cycle'] == expected
        else:
            assert not arrivals, 'shadow/cancel reported pickup completion' 
        if case in ('action_partial','topic_failure'):
            assert task['result'] == 'failed'
        elif case == 'cancel':
            assert canceled and task['result'] == 'canceled'
        else:
            assert task['result'] == 'complete'
        records = sorted((out / 'records').glob('*/result.json'))
        assert len(records) == task_count
        if is_topic:
            assert busy_trigger_sent, 'busy rejection was not exercised'
            assert 'topic 任务被拒绝' in (out / 'node.log').read_text(), 'busy trigger was not rejected'
        events = [json.loads(line) for record in records for line in record.with_name('events.jsonl').read_text().splitlines()]
        transitions=[e for e in events if e['event']=='person_detect']
        assert [value for _,value in person]==[e['data']['value'] for e in transitions],(person,transitions)
        assert person and person[-1][1] is False,'missing final false'
        register=[(t,r) for t,ch,c in mock.commands for r in c.get('writes',[]) if r['address']=='480']
        if args.release_162_enabled:
            assert sum(value for _,value in person)==sum(r['data']==[2] for _,r in register)
        else:
            assert not register and not any(value for _,value in person),'disabled switch changed register or published true'
            assert len(person)==max(total_expected,task_count)
        for notice in notices:
            assert any(e['data']['phase']=='cycle_end' and e['monotonic']<=notice[0] for e in transitions),'ok preceded reset'
        if case=='shadow':assert [value for _,value in person]==[False]
        lifts = [e for e in events if e['event'] == 'pickup_lift_stable']
        assert len(lifts) == total_expected
        if expected:
            assert any(e['event']=='stage' and e['data']['name']=='PICKUP_LIFT' for e in events)
            startup=[e for e in events if e['event']=='startup_height_ready']
            assert len(startup)==total_expected
            if args.startup_lift_disabled:
                assert not any(e['event']=='startup_height_sent' for e in events)
                assert all(e['data']['automatic_adjustment'] is False for e in startup)
                assert sum(e['event']=='startup_height_skipped' for e in events)==total_expected
                assert all(abs(e['data']['configured_height_m']-args.startup_height)<1e-6 for e in events if e['event']=='startup_height_skipped')
                assert abs(startup[0]['data']['reference_height_m']-.035)<1e-6
                assert all(abs(e['data']['reference_height_m']-.08)<1e-6 for e in startup[1:])
                first_ready=startup[0]['monotonic']
                writes_before=[r for t,ch,c in mock.commands if t<first_ready and ch=='table' for r in c.get('writes',[]) if r['address']=='48']
                assert not writes_before,writes_before
            else:
                assert all(e['data']['automatic_adjustment'] is True for e in startup)
                assert all(args.startup_height-.005-1e-6<=e['data']['reference_height_m']<=args.startup_height+.02+1e-6 for e in startup)
            route_nodes = [r for _,ch,c in mock.commands if ch=='table' for r in c.get('writes',[]) if r['address']=='260']
            assert len(route_nodes)==(2*total_expected if args.return_mode=='table_direct' else 0)
            assert sum(e['event']=='pickup_contact_confirmed' for e in events)==total_expected
            assert sum(e['event']==('table_return_completed' if args.return_mode=='table_direct' else 'remote_return_start') for e in events)==total_expected
            starts=[r for _,ch,c in mock.commands if ch=='table' for r in c.get('writes',[]) if r['address']=='250']
            assert len(starts)==(total_expected if args.return_mode=='table_direct' else 0)
            if task['result']=='complete':
                assert .07-1e-6 <= mock.height <= .09+1e-6
            finished_stops=[e for e in events if e['event']==('table_return_result' if args.return_mode=='table_direct' else 'actual_return_stop')]
            assert len(finished_stops)==total_expected
            assert all(e['data']['stop_verified'] is False for e in finished_stops) if args.return_mode=='table_direct' else all(.07-1e-6<=e['data']['height_m']<=.09+1e-6 for e in finished_stops)
            for notice,stop in zip(notices,finished_stops):
                assert notice[0]>=stop['monotonic']
        if case=='topic_pause':
            assert any(s['task']['stage']=='WAIT_SOFT_PAUSE' for s in states), 'pause stage not published'
            assert sum(e['event']=='soft_pause_begin' for e in events)==1
            assert sum(e['event']=='soft_pause_end' for e in events)==1
            assert mock.soft_stops==0 and mock.clear_tasks==0
        if case=='shadow':
            assert not any(ch=='drive' or c.get('command')=='set' or c.get('cmd') in ('softScram','clearTask') for _,ch,c in mock.commands)
        if is_topic:
            terminal=(out/'node.log').read_text()
            assert '收到话题 '+cfg['ros_communication']['trigger_topic']+': ok' in terminal
            assert terminal.count('往返计时开始：已用 0.0 秒')==task_count,terminal
            assert re.search(r'往返计时：已用 [0-9]+\.[0-9] 秒',terminal),terminal
            ticks=[(float(stamp),float(elapsed)) for stamp,elapsed in re.findall(r'\[([0-9.]+)\].*往返计时：已用 ([0-9.]+) 秒',terminal)]
            for (before,a),(after,b) in zip(ticks,ticks[1:]):
                if b>a:assert .5<after-before<1.6,(before,after,a,b)
            totals=[float(v) for v in re.findall(r'已发送完成 ok，本次往返总耗时：([0-9.]+) 秒',terminal)]
            assert len(totals)==notice_expected,(totals,terminal)
            received=[float(v) for v in re.findall(r'\[([0-9.]+)\].*收到话题 .*: ok',terminal)]
            sent=[float(v) for v in re.findall(r'\[([0-9.]+)\].*已发送完成 ok，本次往返总耗时',terminal)]
            if case=='topic_failure':assert '未发送完成 ok' in terminal
            if case=='topic_publish_failure':
                assert '往返完成通知发布失败' in terminal and '未发送完成 ok（发布失败1次）' in terminal
            if notice_expected:
                assert '发送话题 '+cfg['ros_communication']['roundtrip_done_topic']+': ok' in terminal
                assert abs(totals[0]-(sent[0]-received[0]))<.1,(totals,received,sent)
            if case=='topic_two':assert totals[1]>totals[0]
            if case=='topic_repeat':
                assert len(received)==3 and abs(totals[1]-(sent[1]-received[-1]))<.1
        elif case not in ('shadow',):
            assert '往返计时：' not in (out/'node.log').read_text()
        (out / 'events.jsonl').write_text(''.join(record.with_name('events.jsonl').read_text() for record in records))
        (out / 'commands.json').write_text(json.dumps(mock.commands))
        if goal_handle:
            while not final.done():
                rclpy.spin_once(node, timeout_sec=.02)
            assert final.result().result.completed_cycles == expected
        (out / 'result.json').write_text(json.dumps(dict(success=True, case=case, notices=notices,
            completed_cycles=expected, task_result=task['result'],
            done_topic=cfg['ros_communication']['roundtrip_done_topic'],
            trigger_topic=cfg['ros_communication']['trigger_topic'],
            invalid_payloads=invalid_payloads if case=='topic' else [], busy_trigger_sent=busy_trigger_sent,
            vehicle_endpoints=[mock.table_url, mock.drive_url]), indent=2))
        print(case, 'PASS', notice_expected, 'ok notifications', flush=True)
    finally:
        if keyboard and keyboard.poll() is None:
            keyboard.stdin.write('q\n')
            keyboard.stdin.flush()
            try:
                keyboard.wait(timeout=5)
            except subprocess.TimeoutExpired:
                keyboard.terminate()
                keyboard.wait(timeout=5)
        if proc and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5)
        mock.close()
        log.close()
        node.destroy_timer(timer)
        client.destroy()
        node.destroy_node()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    for name in ('node', 'keyboard', 'config', 'oracle', 'output'):
        parser.add_argument('--' + name, required=True)
    parser.add_argument('--configured-topics', action='store_true', help='Use configured names inside the isolated ROS domain')
    parser.add_argument('--publish-failure-shim',help='Test-only LD_PRELOAD library injecting rcl_publish failure')
    parser.add_argument('--return-mode',choices=['table_direct','remote_direct'],default='remote_direct')
    parser.add_argument('--release-162-enabled',type=int,choices=[0,1],default=1)
    parser.add_argument('--startup-lift-disabled',action='store_true',help='Skip only pre-detection fork adjustment; post-contact lift remains enabled')
    parser.add_argument('--startup-height',type=float,default=.1,help='Explicit startup detection height for isolated tests')
    parser.add_argument('--cases', nargs='+', default=['topic', 'action_two', 'action_partial', 'cancel', 'shadow', 'keyboard'])
    args = parser.parse_args()
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1', 'localhost ROS isolation required'
    assert 200 <= int(os.environ.get('ROS_DOMAIN_ID', '0')) <= 232, 'isolated test domain required'
    rclpy.init()
    try:
        for case in args.cases:
            run_case(args, case)
    finally:
        rclpy.shutdown()
