"""Offline vehicle integration: all sockets bind only to loopback, stdlib WebSocket.
No simulator message is sent to any configured real vehicle endpoint.
"""
import base64
from contextlib import closing
import hashlib
import json
import math
import re
import shutil
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

SUCCESS_SCENARIOS=("person_disabled","table_normal","normal","normal_020","slow_read","feedback_gap","feedback_jitter","status_lag_return","status_lag_all","notify_throw","parameter_delay_120","parameter_delay_290","restore_read_timeout","profile_lost_ack","restore_lost_ack","restore_feedback_gap","target_neighbor_blip")
TABLE_SCENARIOS=('person_disabled','table_normal','person_reset_failure','person_true_failure','route_fault','lost_start_ack','parameter_delay_120','parameter_delay_290',
                 'restore_read_timeout','profile_lost_ack','restore_lost_ack','restore_feedback_gap',
                 'restore_mismatch','restore_persistent')

class Mock:
    def __init__(self, scenario):
        self.scenario=scenario
        self.lock=threading.Lock()
        self.x=self.y=0.;self.theta=math.pi
        self.speed=self.steer=self.steer_target=0.;self.steer_rate=1.;self.height=.035;self.height_target=.035
        self.motion_begun=0.;self.pose_snapshot=(0.,0.,math.pi);self.pose_at=0.;self.state_file=None
        self.updated=time.monotonic();self.route_start=0.;self.route_origin=None
        self.profile={};self.commands=[];self.starts=0;self.lower_writes=0;self.soft_stops=0;self.clear_tasks=0
        self.second_cycle_started=False;self.remote_started=0.;self.contact_latched=False
        self.restoring=False;self.injected=False;self.feedback_gap_until=0.;self.profile_write_counts={};self.slowed=False;self.route_active=False;self.route_ended=0.;self.shutdown=False
        self.listeners=[];self.connections=[];self.threads=[]
        self.table_url=self.listen(False);self.drive_url=self.listen(True)
        plant=threading.Thread(target=self.plant,daemon=True);plant.start();self.threads.append(plant)
    def listen(self,drive):
        s=socket.socket();s.bind(('127.0.0.1',0));s.listen();s.settimeout(.1);self.listeners.append(s)
        thread=threading.Thread(target=self.accept,args=(s,drive),daemon=True);thread.start();self.threads.append(thread)
        return f'ws://127.0.0.1:{s.getsockname()[1]}'
    def accept(self,s,drive):
        while not self.shutdown:
            try:conn,_=s.accept()
            except socket.timeout:continue
            except OSError:return
            self.connections.append(conn);t=threading.Thread(target=self.serve,args=(conn,drive),daemon=True);t.start();self.threads.append(t)
    @staticmethod
    def read(conn,n):
        data=b''
        while len(data)<n:
            part=conn.recv(n-len(data))
            if not part:raise EOFError
            data+=part
        return data
    @staticmethod
    def send(conn,data,opcode=1):
        payload=json.dumps(data).encode() if not isinstance(data,bytes) else data
        size=len(payload)
        header=bytes([0x80|opcode,size]) if size<126 else bytes([0x80|opcode,126])+struct.pack('!H',size)
        conn.sendall(header+payload)
    def serve(self,conn,drive):
        try:
            # A control connection legitimately stays idle during outbound drive.
            # Keep it alive for the full driver deadline unless a fault is injected.
            conn.settimeout(120)
            request=b''
            while b'\r\n\r\n' not in request:request+=self.read(conn,1)
            key=[l.split(b':',1)[1].strip() for l in request.split(b'\r\n') if l.lower().startswith(b'sec-websocket-key:')][0]
            accept=base64.b64encode(hashlib.sha1(key+b'258EAFA5-E914-47DA-95CA-C5AB0DC85B11').digest())
            conn.sendall(b'HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: '+accept+b'\r\n\r\n')
            while not self.shutdown:
                a,b=self.read(conn,2);opcode=a&15;size=b&127
                if size==126:size=struct.unpack('!H',self.read(conn,2))[0]
                elif size==127:size=struct.unpack('!Q',self.read(conn,8))[0]
                mask=self.read(conn,4) if b&128 else None
                payload=self.read(conn,size)
                if mask:payload=bytes(v^mask[i%4] for i,v in enumerate(payload))
                if opcode==8:return
                if opcode==9:self.send(conn,payload,10);continue
                command=json.loads(payload)
                if drive:
                    with self.lock:
                        self.tick();self.speed=-command['msg']['xvel'];self.steer_target=command['msg']['wheelTheta'];self.steer_rate=command['msg']['thetavel'];self.commands.append((time.monotonic(),'drive',command))
                        if self.speed<0 and not self.remote_started:self.remote_started=time.monotonic();self.starts+=1
                        if self.speed<0 and self.scenario=='remote_send_failure':self.speed=0.;return
                        if self.remote_started and self.speed==0 and not self.route_ended:self.route_ended=time.monotonic()
                        if self.speed>0 and not self.motion_begun:self.motion_begun=time.monotonic()
                        if self.scenario=='send_failure' and self.speed>0:
                            self.speed=0.;return
                    continue
                response,delay,drop=self.handle(command)
                if delay:time.sleep(delay)
                if drop:return
                self.send(conn,response)
        except (EOFError,OSError,ValueError):pass
        finally:conn.close()
    def tick(self):
        now=time.monotonic();dt=now-self.updated;self.updated=now
        if self.route_active:
            fraction=min(1.,(now-self.route_start)/2.5)
            x,y,theta=self.route_from;gx,gy,gtheta=self.route_origin
            self.speed=-math.hypot(gx-x,gy-y)/2.5
            self.x=x+(gx-x)*fraction;self.y=y+(gy-y)*fraction;self.theta=theta+(gtheta-theta)*fraction
            if fraction>=1:self.route_active=False;self.speed=0.;self.route_ended=now
        else:
            self.steer+=max(-self.steer_rate*dt,min(self.steer_rate*dt,self.steer_target-self.steer))
            angular=-self.speed*math.sin(self.steer)/.9
            center=-self.speed*math.cos(self.steer)
            self.x+=center*math.cos(self.theta+angular*dt/2)*dt
            self.y+=center*math.sin(self.theta+angular*dt/2)*dt
            self.theta=math.atan2(math.sin(self.theta+angular*dt),math.cos(self.theta+angular*dt))
        gap=self.height_target-self.height
        self.height+=math.copysign(min(abs(gap),.15*dt),gap) if gap else 0.
    def plant(self):
        while not self.shutdown:
            with self.lock:
                self.tick()
                now=time.monotonic()
                if now-self.pose_at>=.05:
                    self.pose_at=now
                    if self.scenario!='pose_freeze' or not self.motion_begun:self.pose_snapshot=(self.x,self.y,self.theta)
                if self.state_file:
                    temp=self.state_file.with_suffix('.new')
                    temp.write_text(json.dumps([self.x,self.y,self.theta]))
                    temp.replace(self.state_file)
            time.sleep(.005)
    def handle(self,c):
        with self.lock:
            self.tick();self.commands.append((time.monotonic(),'table',c));cmd=c['cmd'];delay=0.;drop=False
            if cmd=='getAgvStatus':
                delay=.2 if self.scenario=='slow_read' and self.motion_begun and not self.slowed else 0
                if self.scenario in ('feedback_outage','status_reconnect') and self.motion_begun:return {},0,True
                if delay:self.slowed=True
                status=dict(pos=dict(x=999.,y=999.,theta=999.,mapname='changed' if self.scenario=='map_change' and self.motion_begun else 'mock-map'),agvSpeed=dict(x=-self.speed*math.cos(self.steer),t=-self.speed*math.sin(self.steer)/.9),movement=abs(self.speed)>1e-5 or self.route_active or bool(self.scenario=='status_lag_return' and self.route_ended and time.monotonic()-self.route_ended<2.6),
                            emgstop=self.scenario=='safety_emergency' and bool(self.motion_begun),issoftpause=False,collisionwarning=False,wheellock=False,errorcode=[10032] if self.scenario=='safety_fault' and self.motion_begun else [],errcode=[],motorcode=[0]*8,currentFv=-1,currentBv=-1)
                if self.scenario=='status_lag_all':status['movement']=True;status['agvSpeed']=dict(x=.25,t=.1)
                if self.scenario=='baseline_emergency':status['emgstop']=True
                if self.scenario=='cycles_second_fail' and self.second_cycle_started:status['errorcode']=[10032]
                return dict(cmd='agvStatus_result',data=status),delay,False
            if cmd=='getControlState':return dict(cmd='controlState_result',data=dict(action_exist=False,c_action_exist=False,currentpathsize=0,nav_model='FREE',moveaccess=True,result=1)),0,False
            if cmd=='softScram':self.soft_stops+=1;self.speed=0;self.height_target=self.height;return dict(cmd='softScram_result',code=0),0,False
            if cmd=='clearTask':self.clear_tasks+=1;self.route_active=False;self.speed=0;return dict(cmd='clearTask_result',code=0),0,False
            if c['command']=='get':
                rows=[]
                for r in c['reads']:
                    a=r['address'];v=self.profile.get(a,0.)
                    if a=='100':
                        assert r==dict(address='100',len=12,type='float',cmd='read'),r
                        rows.append(dict(address=a,value=list(self.pose_snapshot)))
                        continue
                    if a=='20':
                        rows.append(dict(address=a,value=[-self.speed,self.steer,self.height]));continue
                    if a=='55':
                        if self.x>=5.10:self.contact_latched=True
                        v=int(self.contact_latched)
                    if a=='28':v=self.height
                    if a=='24':v=self.steer
                    if a=='260':
                        rows.append(dict(address=a,value=list(self.last_pose)+[self.height]));continue
                    if a=='211':v=int(self.route_active)
                    if a=='212':v=int(self.scenario=='route_fault' and self.route_active)
                    if a=='213':v=0
                    rows.append(dict(address=a,value=[v]))
                if self.restoring and any(r['address']=='220' for r in c['reads']):
                    if self.scenario=='restore_persistent':return {},0,True
                    if not self.injected:
                        durations={'parameter_delay_120':.12,'parameter_delay_290':.29,'restore_read_timeout':.40,'restore_feedback_gap':.20}
                        if self.scenario in durations:
                            self.injected=True;delay=durations[self.scenario]
                if any(r['address']=='20' for r in c['reads']) and time.monotonic()<self.feedback_gap_until:
                    return {},.40,True
                elapsed=time.monotonic()-self.motion_begun if self.motion_begun else 0
                injecting=self.motion_begun and elapsed>.5
                if self.scenario=='feedback_gap':injecting=injecting and elapsed<1.1
                if self.scenario=='feedback_jitter' and injecting and not self.slowed and any(r['address']=='20' for r in rows):
                    self.slowed=True;delay=.22;drop=True
                if injecting:
                    if self.scenario in ('pose_outage','feedback_gap'):rows=[r for r in rows if r['address']!='100']
                    if self.scenario=='motion_outage':rows=[r for r in rows if r['address']!='20']
                    if self.scenario=='feedback_bad_length':
                        for r in rows:
                            if r['address']=='20':r['value']=r['value'][:2]
                    if self.scenario=='feedback_nonfinite':
                        for r in rows:
                            if r['address']=='100':r['value'][0]='.nan'
                return dict(cmd='table_reads_result',code=0,data=rows),delay,drop
            for r in c['writes']:
                a=r['address'];v=r['data'][0]
                # Inject only after the next pickup has acquired control, never
                # during the first return's stop/restoration acceptance.
                if a=='480' and v==2 and self.route_ended:
                    self.second_cycle_started=True
                    self.remote_started=0.
                    self.contact_latched=False
                if a=='220':
                    key=('return_restore' if self.route_ended and v==0 else 'other',v)
                    self.profile_write_counts[key]=self.profile_write_counts.get(key,0)+1
                    if self.route_ended and v==0:
                        self.restoring=True
                        if self.scenario=='restore_mismatch':continue
                        if self.scenario=='restore_feedback_gap' and not self.injected:self.feedback_gap_until=time.monotonic()+.40
                        if self.scenario=='restore_lost_ack' and not self.injected:self.injected=True;delay=.40;drop=True
                    if self.scenario=='profile_lost_ack' and v!=0 and not self.injected:self.injected=True;delay=.40;drop=True
                if a=='48':
                    self.height_target=v
                    if v<.05:
                        self.lower_writes+=1
                        if self.scenario=='lost_fork_ack':drop=True
                if a=='260':self.last_pose=r['data'][:3]
                if a=='251' and v==1:self.route_origin=self.last_pose
                if a=='250':
                    self.starts+=1;self.route_start=time.monotonic();self.route_from=(self.x,self.y,self.theta);self.route_active=True
                    if self.scenario=='lost_start_ack':drop=True
                self.profile[a]=v
            return dict(cmd='table_writes_result',code=0),delay,drop
    def close(self):
        self.shutdown=True
        for s in self.listeners+self.connections:
            try:s.close()
            except OSError:pass
        for t in self.threads:t.join(.3)

def main():
    binary,config_file,oracle=sys.argv[1:4]
    scenarios=sys.argv[4:] or ['normal','shadow','cancel','cancel_return','lost_fork_ack','lost_start_ack','slow_read','route_fault','pose_freeze','map_change','feedback_outage','send_failure','wait_sensor','path_planning_failure','command_expiry']
    for scenario in scenarios:
        try:
            mock=Mock(scenario)
        except PermissionError:
            print("mock integration skipped: socket creation is restricted in this test sandbox")
            return 77
        try:
            with tempfile.TemporaryDirectory(prefix='nav6-mock-') as temp, closing(mock):
                text=Path(config_file).read_text()
                text=re.sub(r'^    table_change_480_enabled:.*$', '    table_change_480_enabled: '+('0' if scenario=='person_disabled' else '1'),text,flags=re.M)
                text=re.sub(r'^  mode:.*$', '  mode: '+('shadow' if scenario=='shadow' else 'live'), text, flags=re.M)
                # Legacy mock cases exercise the remote controller; dedicated
                # route fault/start-ack cases select the TABLE implementation.
                return_mode='table_direct' if scenario in TABLE_SCENARIOS else 'remote_direct'
                text=re.sub(r'^    mode:.*$', '    mode: '+return_mode, text, flags=re.M)
                if return_mode=='remote_direct':
                    # These lifecycle fixtures hold heading pi at the origin;
                    # final-target steering/speed is covered by controller tests.
                    text=text.replace('    final_approach:\n      enabled: 1','    final_approach:\n      enabled: 0')
                text=re.sub(r'(?m)^(\s+record_directory:\s*)\S+', lambda match: match.group(1)+temp+'/records', text)
                text=re.sub(r'(?m)^(\s+original_project:\s*)\S+', lambda match: match.group(1)+temp+'/nav6', text)
                text=text.replace('  default_cycles: 25', '  default_cycles: 1')
                text=text.replace('    initial_wait_s: 120.0', '    initial_wait_s: 5.0').replace('    detect_height_timeout_s: 125.0', '    detect_height_timeout_s: 12.0')
                text=re.sub(r'(?m)^(\s+table_url:\s*)\S+', lambda match: match.group(1)+mock.table_url, text)
                text=re.sub(r'(?m)^(\s+drive_url:\s*)\S+', lambda match: match.group(1)+mock.drive_url, text)
                text=text.replace('        - 0.48\n        - -0.23642912490906476\n        - 0.17', '        - 0.0\n        - 0.0\n        - 0.0').replace('      yaw_B_from_Lu_deg: 3.244659321823469', '      yaw_B_from_Lu_deg: 0.0')
                if scenario=='path_planning_failure':text=text.replace('      curvature_utilization: 0.85', '      curvature_utilization: 0.000000001')
                if scenario=='normal_020':text=text.replace('max_center_speed_mps: 0.4','max_center_speed_mps: 0.2')
                if scenario in ('cycles_two','cycles_second_fail'):
                    text=re.sub(r'^  default_cycles:.*$', '  default_cycles: 2',text,flags=re.M)
                    if scenario=='cycles_second_fail':text=re.sub(r'^  default_pause_s:.*$', '  default_pause_s: 1.2',text,flags=re.M)
                if scenario=='shadow':mock.height=mock.height_target=.1
                # Device localization has its own 1 Hz phase; never align it to RPCs.
                assert re.search(r'^\s+table_url: '+re.escape(mock.table_url)+r'(?:\s|$)',text,re.M)
                assert re.search(r'^\s+drive_url: '+re.escape(mock.drive_url)+r'(?:\s|$)',text,re.M)
                mock.state_file=Path(temp)/'plant.json'
                mock.state_file.write_text(json.dumps([0.,0.,math.pi]))
                path=Path(temp)/'config.yaml';path.write_text(text)
                driver_timeout=220 if scenario=='repeat_manual' else 180 if scenario in ('cycles_two','cycles_second_fail') else 110
                result=subprocess.run([binary,str(path),oracle,scenario,str(mock.state_file)],text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=driver_timeout)
                # Freeze simulator files and command history before collecting evidence.
                mock.close()
                evidence=Path('/tmp/nav6-regression')/scenario
                evidence.mkdir(parents=True,exist_ok=True)
                shutil.copytree(temp,evidence,dirs_exist_ok=True)
                (evidence/'commands.json').write_text(json.dumps(mock.commands))
                (evidence/'driver.log').write_text(result.stdout)
                if result.returncode:
                    shutil.copytree(temp, '/tmp/nav6-mock-last', dirs_exist_ok=True)
                    Path('/tmp/nav6-mock-last/commands.json').write_text(json.dumps(mock.commands))
                    raise AssertionError(scenario+' driver failed:\n'+result.stdout)
                print(scenario+': '+result.stdout.strip().splitlines()[-1],flush=True)
                runs=sorted(Path(temp).glob('records/*/result.json'))
                if scenario in ('cycles_two','cycles_second_fail','repeat_manual'):
                    heights=[r['data'][0] for _,ch,c in mock.commands if ch=='table' for r in c.get('writes',[]) if r['address']=='48']
                    expected=[.1,.035,.08]*(2 if scenario in ('cycles_two','repeat_manual') else 1)
                    if scenario=='cycles_second_fail':
                        # The 1 Hz safety collector can report cycle-two failure
                        # after its startup lift. The completed first trip stays valid.
                        assert len(heights) in (3,4,5) and all(abs(a-b)<1e-6 for a,b in zip(heights[:3],expected)),heights
                        if len(heights)>=4:assert abs(heights[3]-.1)<1e-6
                        if len(heights)==5:assert abs(heights[4]-.035)<1e-6
                    else:
                        assert len(heights)==len(expected) and all(abs(a-b)<1e-6 for a,b in zip(heights,expected)),heights
                        assert .07-1e-6<=mock.height<=.09+1e-6
                if scenario=='repeat_manual':
                    assert len(runs)==2 and mock.starts==2 and mock.lower_writes==2
                    states=[json.loads(line.split(' ',2)[2]) for line in result.stdout.splitlines() if line.startswith('MANUAL_TASK ')]
                    assert len(states)==2 and states[0]['record_path']!=states[1]['record_path']
                    for state in states:
                        assert not state['busy'] and state['completed_cycles']==1 and state['result']=='complete'
                        assert state['planned_path']['valid'] and state['planned_path']['version']==state['replan_sequence']
                    for record in runs:
                        entries=[json.loads(line) for line in record.with_name('events.jsonl').read_text().splitlines()]
                        plans=[e['data']['diagnostic'] for e in entries if e['event']=='pickup_path_diagnostic']
                        assert plans[0]['attempt_sequence']==1
                        assert all(p['source']!='localization_update_replan' for p in plans)
                        assert sum(e['event'] in ('actual_return_stop','table_return_result') for e in entries)==1
                    continue
                run=runs[0]
                outcome=json.loads(run.read_text())
                events=[json.loads(line) for line in run.with_name('events.jsonl').read_text().splitlines()]
                notices=[e for e in events if e['event']=='roundtrip_done']
                failures=[e for e in events if e['event']=='roundtrip_done_publish_failed']
                person=[e for e in events if e['event']=='person_detect']
                person_fail=[e for e in events if e['event']=='person_detect_publish_failed']
                ones=[t for t,ch,c in mock.commands for row in c.get('writes',[]) if row['address']=='480' and row['data']==[2]]
                enabled_events=[e for e in person if e['data']['value']]
                assert len(ones)==len(enabled_events)+(1 if scenario=='person_true_failure' else 0)
                for at,event in zip(ones,enabled_events):
                    assert at<=event['monotonic'] and event['data']['register_480_verified'] is True
                    verified=[e for e in events if e['event']=='collision_register' and e['data']['value']==2 and at<=e['monotonic']<=event['monotonic']]
                    assert verified, 'true preceded 480 verification'
                if scenario in ('person_true_failure','person_reset_failure'):
                    assert not outcome['success'] and not notices and not failures and len(person_fail)==1,outcome
                    assert 'person_detect' in outcome['message']
                    if scenario=='person_true_failure':assert person[-1]['data']['phase']=='task_failed' and mock.soft_stops==1
                    else:assert outcome['completed_cycles']==1 and person_fail[0]['data']['phase']=='cycle_end'
                    continue
                assert person and person[-1]['data']['value'] is False, 'missing final person_detect reset'
                if scenario=='shadow':assert not enabled_events and [e['data']['value'] for e in person]==[False]
                for notice in notices:
                    assert any(e['data']['phase']=='cycle_end' and not e['data']['value'] and e['monotonic']<notice['monotonic'] for e in person)
                assert len(notices)+len(failures)==outcome['completed_cycles'],(notices,failures,outcome)
                if scenario=='notify_throw':assert len(failures)==1 and not notices and outcome['success']
                for notice in notices:
                    stopped=[e for e in events if e['event'] in ('actual_return_stop','table_return_result') and e['monotonic']<notice['monotonic']]
                    assert len(stopped)>=notice['data']['cycle']
                if scenario in ('cycles_two','cycles_second_fail'):
                    expected=2 if scenario=='cycles_two' else 1
                    assert outcome['completed_cycles']==expected and len(notices)==expected,outcome
                    assert [e['data']['cycle'] for e in notices]==list(range(1,expected+1))
                    assert outcome['success']==(scenario=='cycles_two')
                    continue
                if scenario=='baseline_emergency':
                    assert not outcome['success'] and outcome['failed_stage']=='ORIGIN_BASELINE',outcome
                    assert not any(c.get('command')=='set' or ch=='drive' for _,ch,c in mock.commands)
                    continue
                if scenario.startswith('target_neighbor_'):
                    associations=[e['data'] for e in events if e['event']=='pickup_target_association']
                    rejected=[d for d in associations if d['reason']=='rejected_anchor_target_jump']
                    assert rejected,'neighbor injection did not reach the association guard'
                    anchor=next(d['anchor']['goal'] for d in associations if d['anchor'])
                    assert all(d['adopted']['goal']==anchor for d in associations if d['adopted']),associations
                    assert all(d['supported_at']==rejected[0]['supported_at'] for d in rejected)
                    if scenario=='target_neighbor_persistent':
                        assert not outcome['success'] and outcome['message']=='target reacquisition timeout',outcome
                        assert any(e['event']=='pickup_feedback' and e['data']['phase']=='WAIT_REACQUIRE' and e['data']['speed']==0 for e in events)
                        assert mock.starts==0 and mock.soft_stops==1
                feedback=[e for e in events if e['event']=='pickup_feedback']
                path_diagnostics=[e['data']['diagnostic'] for e in events if e['event']=='pickup_path_diagnostic']
                for diagnostic in path_diagnostics:
                    assert diagnostic['fixed_terminal_straight'] and not diagnostic['search']['adaptive'],diagnostic
                    assert abs(diagnostic['terminal_straight_remaining_m']-1.563)<1e-9,diagnostic
                    assert abs(diagnostic['selected_completion_remaining_m']-1.563)<1e-9,diagnostic
                    goal=diagnostic['goal_pose']; completion=diagnostic['completion_pose']
                    assert math.hypot(completion[0]-goal[0]-1.563*math.cos(goal[2]),completion[1]-goal[1]-1.563*math.sin(goal[2]))<1e-8,diagnostic
                if scenario in SUCCESS_SCENARIOS:
                    assert path_diagnostics and all(d['feasible'] for d in path_diagnostics)
                if feedback:
                    sample=feedback[0]['data']['sample']
                    assert {'movement','status_received','pose_received','safety'}<=sample.keys()
                    assert {'emgstop','issoftpause','collisionwarning','wheellock','currentFv','currentBv'}<=sample['safety'].keys()
                    assert {'status','pose'}<=feedback[0]['data']['sample_age_s'].keys()
                if scenario in SUCCESS_SCENARIOS:
                    check=next(e for e in events if e['event']=='lower_feedback_check')
                    assert check['data']['max_age_s']==.15 and not check['data']['waiting_for_fresh_feedback'],check
                    assert 0<=check['data']['pose_age_s']<=.15 and 0<=check['data']['height_age_s']<=.15
                    contact_at=next(e['monotonic'] for e in events if e['event']=='stage' and e['data']['name'] in ('CONTACT_SETTLE','PICKUP_FINISH'))
                    sent_motion=sorted([e['data'] for e in events if e['event']=='drive_command_sent' and e['monotonic']<contact_at],key=lambda d:d['send_completed_monotonic'])
                    first=next(d['send_completed_monotonic'] for d in sent_motion if d['payload_xvel_mps']!=0)
                    last=max(d['send_completed_monotonic'] for d in sent_motion if d['payload_xvel_mps']!=0)
                    recovery_windows=[]
                    for idx,e in enumerate(events):
                        if e['event']=='stage' and e['data']['name']=='FEEDBACK_RECOVERY':
                            end=next((x['monotonic'] for x in events[idx+1:] if x['event']=='stage' and x['data']['name']!='FEEDBACK_RECOVERY'),e['monotonic'])
                            recovery_windows.append((e['monotonic']-.15,end+.15))
                    # Only explicitly logged stopped recovery permits motion-interior zeros.
                    # Permit protective zeros only inside an explicitly logged recovery.
                    unexpected=[d for d in sent_motion if first<=d['send_completed_monotonic']<=last and d['payload_xvel_mps']==0 and not any(a<=d['send_completed_monotonic']<=b for a,b in recovery_windows)]
                    assert not unexpected,'zero without a corresponding feedback recovery'
                    motion_times=[d['send_completed_monotonic'] for d in sent_motion if first<=d['send_completed_monotonic']<=last]
                    assert max(b-a for a,b in zip(motion_times,motion_times[1:]))<.35, 'outbound command gap exceeds TTL'
                    beginning=next(e['monotonic'] for e in events if e['event']=='startup_stop_begin')
                    confirmed=next(e['monotonic'] for e in events if e['event']=='startup_stop_confirmed')
                    assert not any(e['event']=='real_pose_correction' for e in events)
                    assert all(e['data']['estimate']['source']=='TABLE_0x100' for e in feedback)
                    assert not any(e['event']=='read_retry' and 'prediction' in str(e['data']) for e in events)
                writes=[x for _,channel,x in mock.commands if channel=='table' and (x.get('command')=='set' or x['cmd'] in ('softScram','clearTask'))]
                if scenario=='shadow':assert not writes and not any(channel=='drive' for _,channel,_ in mock.commands)
                if scenario=='person_disabled':
                    assert outcome['success'] and outcome['completed_cycles']==1 and len(notices)==1,outcome
                    assert not [r for _,ch,c in mock.commands for r in c.get('writes',[]) if r['address']=='480']
                    assert [e['data']['value'] for e in person]==[False] and person[0]['data']['phase']=='cycle_end'
                    assert mock.soft_stops==0
                    continue
                if scenario in SUCCESS_SCENARIOS:assert mock.starts==1 and mock.lower_writes==1 and mock.soft_stops==0
                if outcome['success'] and scenario!='shadow':
                    centered=[e for e in events if e['event']=='pickup_center_finished']
                    lifts=[e for e in events if e['event']=='pickup_lift_stable']
                    assert len(lifts)==outcome['completed_cycles']
                    assert all(c['monotonic']<=l['monotonic'] for c,l in zip(centered,lifts))
                    assert all(.07-1e-6<=e['data']['height_m']<=.09+1e-6 for e in lifts)
                    routes=[r for _,ch,c in mock.commands if ch=='table' for r in c.get('writes',[]) if r['address']=='260']
                    assert len(routes)==(2*outcome['completed_cycles'] if return_mode=='table_direct' else 0)
                    if return_mode=='remote_direct':assert not any(r['address']=='250' for _,ch,c in mock.commands if ch=='table' for r in c.get('writes',[]))
                    else:
                        released=[e for e in events if e['event']=='collision_register_released' and e['data']['phase']=='table_distance']
                        assert len(released)==outcome['completed_cycles'] and all(e['data']['distance_m']>=3 for e in released)
                        assert all(r['data']==[0] for _,ch,c in mock.commands if ch=='table' for r in c.get('writes',[]) if r['address']=='253')
                    stopped=[e for e in events if e['event'] in ('actual_return_stop','table_return_result')]
                    assert all(e['event']=='table_return_result' or .07-1e-6<=e['data']['height_m']<=.09+1e-6 for e in stopped)
                    height_writes=[r['data'][0] for _,ch,c in mock.commands if ch=='table' for r in c.get('writes',[]) if r['address']=='48']
                    assert len([v for v in height_writes if abs(v-.08)<1e-6])==outcome['completed_cycles']

                if scenario=='lost_fork_ack':assert mock.lower_writes==1 and mock.starts==0 and mock.soft_stops==1
                if scenario=='lost_start_ack':assert mock.starts==1 and mock.clear_tasks>=1 and mock.soft_stops==1
                if scenario in ('cancel','cancel_return'):
                    assert outcome['canceled'] and outcome['message']=='task canceled'
                    assert outcome['failed_stage']==('TRACK' if scenario=='cancel' else 'REMOTE_RETURN')
                if scenario in ('lost_fork_ack','lost_start_ack'):
                    assert not outcome['canceled'] and 'WebSocket' in outcome['message']
                    assert outcome['failed_stage'] in (('TRACK','TRACK_CACHED') if scenario=='lost_fork_ack' else ('TABLE_RETURN',))
                if scenario=='route_fault':assert outcome['failed_stage']=='TABLE_RETURN' and 'TABLE route fault' in outcome['message']
                if scenario=='map_change':assert 'map changed' in outcome['message']
                if scenario in ('safety_emergency','safety_fault'):
                    assert not outcome['success'] and mock.soft_stops==1,outcome
                    assert 'safety interlock' in outcome['message'] if scenario=='safety_emergency' else 'controller fault' in outcome['message']
                if scenario=='pose_freeze':
                    if outcome['message']=='target reacquisition timeout':
                        # Immutable map association can stop motion before the old
                        # traveled-distance pose-stall detector reaches its window.
                        rejected=[e['data'] for e in events if e['event']=='pickup_target_association' and e['data']['reason']=='rejected_anchor_target_jump']
                        assert outcome['failed_stage']=='WAIT_REACQUIRE' and rejected,outcome
                        assert len({d['supported_at'] for d in rejected})==1
                        assert any(e['event']=='pickup_feedback' and e['data']['phase']=='WAIT_REACQUIRE' and e['data']['speed']==0 for e in events)
                    else:assert any(s in outcome['message'] for s in ('correction exceeds','pose stalled'))
                if scenario in ('pose_outage','motion_outage','feedback_bad_length','feedback_nonfinite'):
                    assert not outcome['success'] and outcome['failed_stage']=='FEEDBACK_RECOVERY',outcome
                    assert any(e['event']=='feedback_recovery_reason' for e in events)
                if scenario=='feedback_gap':
                    assert outcome['success'] and any(e['event']=='feedback_recovery_reason' for e in events)
                    assert any(e['data']['payload_xvel_mps']==0 for e in events if e['event']=='drive_command_sent' and e['monotonic']>first)
                if scenario in ('feedback_outage','status_reconnect'):
                    assert outcome['failed_stage']=='FEEDBACK_RECOVERY' and 'deadline' in outcome['message']
                    assert any(e['event']=='feedback_recovery_reason' and 'cache stale' in e['data'] for e in events)
                if scenario=='send_failure':assert 'WebSocket' in outcome['message']
                if scenario=='command_expiry':assert 'speed command expired' in outcome['message'] and not outcome['success']
                if scenario=='wait_sensor':assert outcome['failed_stage']=='WAIT_SENSOR' and 'initial sensor/target wait timeout' in outcome['message']
                if scenario=='path_planning_failure':
                    assert not outcome['success'] and outcome['message']=='no curvature-feasible pickup path'
                    event=next(e['data'] for e in events if e['event']=='pickup_path_diagnostic' and not e['data']['diagnostic']['feasible'])
                    diagnostic=event['diagnostic']
                    assert event['cycle']==1
                    assert diagnostic['source']=='initial_localization' and diagnostic['trigger']=='initial_localization' and diagnostic['attempt_sequence']==1
                    assert diagnostic['departure_pose_source']=='real_localization'
                    assert {'longitudinal_m','lateral_m','heading_rad','heading_deg'}<=diagnostic['relative_error'].keys()
                    assert {'lower_m','upper_m','step_m','curvature_samples'}<=diagnostic['search'].keys()
                    assert diagnostic['closest_candidate']['constraint_ratios']['curvature']>1
                    assert 'real_sample' in event and 'estimate' in event
                if scenario not in SUCCESS_SCENARIOS+('shadow',):
                    cleanup=next(e['data'] for e in events if e['event']=='abort_cleanup')
                    if scenario in ('feedback_outage','status_reconnect','pose_outage','motion_outage','feedback_bad_length','feedback_nonfinite'):assert not cleanup['stop_confirmed'] and cleanup['errors'],cleanup
                    elif scenario in ('route_fault','lost_start_ack'):
                        assert not cleanup['stop_confirmed'] and cleanup['controller_idle'] and not cleanup['errors'],cleanup
                    elif scenario in ('restore_mismatch','restore_persistent'):
                        assert cleanup['errors'] and cleanup['controller_idle'] and not cleanup['stop_confirmed'],cleanup
                    elif scenario in ('safety_emergency','safety_fault'):
                        # A safety interlock may revoke reusable evidence again;
                        # the shutdown must still send zero and never clear it.
                        assert not cleanup['errors'],cleanup
                        assert any(e['event']=='stop_evidence_confirmed' for e in events)
                        assert not any(c.get('cmd')=='softScram' and c.get('data') is False for _,_,c in mock.commands)
                    elif scenario=='send_failure':assert cleanup['stop_confirmed'] and 'WebSocket' in cleanup['errors'],cleanup
                    else:assert cleanup['stop_confirmed'] and not cleanup['errors'],cleanup
                if scenario in ('cancel','cancel_return','route_fault','pose_freeze','map_change','feedback_outage','send_failure','wait_sensor','command_expiry','pose_outage','motion_outage','feedback_bad_length','feedback_nonfinite'):assert mock.soft_stops==1
                if scenario=='cancel':assert mock.starts==0
                if scenario=='cancel_return':assert mock.starts<=1 and mock.clear_tasks==0
                if scenario in SUCCESS_SCENARIOS and scenario!='feedback_gap':
                    assert outcome['success'],outcome
                    proofs=[e for e in events if e['event']=='stop_evidence_confirmed']
                    assert proofs and all(e['data']['samples']>=3 for e in proofs)
                    assert any(e['event']=='stop_evidence_reused' for e in events)
                    acceptance=next(e for e in events if e['event']=='pickup_stop_acceptance')
                    assert acceptance['data']['duration_s']<.35,acceptance
                    pause_start=next(e['monotonic'] for e in events if e['event']=='stage' and e['data']['name']=='PAUSE_BEFORE_RETURN')
                    return_stage='TABLE_RETURN' if return_mode=='table_direct' else 'REMOTE_RETURN'
                    return_start=next(e['monotonic'] for e in events if e['event']=='stage' and e['data']['name']==return_stage)
                    assert return_start-pause_start<.05
                    if scenario=='feedback_jitter':
                        assert mock.slowed and not any(e['event']=='feedback_recovery_reason' for e in events)
                    if scenario in ('status_lag_return','status_lag_all'):
                        final=proofs[-1]['data'];assert final['elapsed_s']<.8,final
                if scenario in ('parameter_delay_120','parameter_delay_290','restore_read_timeout','restore_lost_ack','restore_feedback_gap','profile_lost_ack'):
                    assert mock.injected,scenario
                    assert outcome['success'] and mock.soft_stops==0,outcome
                    errors=[e for e in events if e['event']=='vehicle_rpc' and e['data']['error']]
                    if scenario in ('restore_read_timeout','restore_lost_ack','profile_lost_ack'):assert errors
                    assert not any(e['event']=='stop_evidence_invalidated' and e['data']['reason'] in ('control_channel_reconnect','feedback_sampling_restart') for e in events)
                    if scenario=='restore_feedback_gap':
                        # TABLE restoration uses controller flags and cannot be
                        # interrupted by the deliberately missing wheel packet.
                        started=next(t for t,ch,c in mock.commands for r in c.get('writes',[]) if r['address']=='250')
                        assert not any(t>started and r['address']=='20' for t,ch,c in mock.commands for r in c.get('reads',[]))
                    else:
                        assert not any(e['event']=='stop_evidence_invalidated' and e['data']['reason']=='high_rate_read_failed' for e in events)
                    if scenario in ('restore_read_timeout','restore_lost_ack'):
                        assert mock.profile_write_counts.get(('return_restore',0),0)==1,mock.profile_write_counts
                    if scenario=='profile_lost_ack':
                        writes=[count for (phase,value),count in mock.profile_write_counts.items() if phase=='other' and value!=0]
                        assert writes==[1],mock.profile_write_counts
                if scenario in ('restore_mismatch','restore_persistent'):
                    assert not outcome['success'] and mock.soft_stops==1,outcome
                    assert mock.profile_write_counts.get(('return_restore',0),0)==1,mock.profile_write_counts
                    assert 'readback mismatch' in outcome['message'] if scenario=='restore_mismatch' else True
                if scenario in ('normal','normal_020'):
                    cap=float(re.search(r'max_center_speed_mps: ([0-9.]+)',text)[1])
                    positive=[e['data']['desired_speed_mps'] for e in events if e['event']=='drive_command_sent']
                    assert max(positive)>cap*.95,(cap,max(positive))

                # The low-rate collector supplies startup safety status; TABLE
                # execution adds its independent soft-pause poller.
                assert not any(e['event']=='active_stop_status' for e in events)
                status_rpcs=[e['data'] for e in events if e['event']=='vehicle_rpc' and e['data']['cmd']=='getAgvStatus']
                assert status_rpcs and all(e['channel'] in ('status','table_soft_pause') for e in status_rpcs),status_rpcs
                origin=next(e for e in events if e['event']=='origin_baseline_verified')
                required=next(e['data']['required_samples'] for e in events if e['event']=='origin_wait_started')
                assert origin['data']['samples']>=required
                ready=next((e for e in events if e['event']=='stage' and e['data']['name']=='STARTUP_HEIGHT'),None)
                if ready:
                    connections=[e for e in events if e['event']=='channel_connected' and e['monotonic']<=ready['monotonic']]
                    reconnects=[e for e in events if e['event']=='channel_reconnect' and e['monotonic']<=ready['monotonic']]
                    # TABLE motion-profile injection now occurs after pickup,
                    # so startup itself still owns one control connection.
                    assert len(connections)==1,connections
                    assert sum(e['event']=='stop_evidence_invalidated' and e['data']['reason']=='feedback_sampling_restart' for e in events if e['monotonic']<=ready['monotonic'])==0
                    assert ready['monotonic']-events[0]['monotonic']<1.5,'duplicate low-rate startup window'

                for source in ('status','100','20'):
                    polls=[t for t,ch,c in mock.commands if ch=='table' and
                           (c['cmd']=='getAgvStatus' if source=='status' else
                            c.get('command')=='get' and any(r['address']==source for r in c['reads']))]
                    intervals=[b-a for a,b in zip(polls,polls[1:])]
                    if source=='status':
                        assert all(v>=.95 or v<.2 for v in intervals),(source,intervals)
                    else:assert intervals and sum(.035<v<.08 for v in intervals)/len(intervals)>.85,(source,intervals)
                drive=[(t,c['msg']) for t,ch,c in mock.commands if ch=='drive']
                assert all(abs(c['xvel'])<=1.+1e-6 and abs(c['wheelTheta'])<=math.radians(75)+1e-8 for _,c in drive)
                sent=[e['data'] for e in events if e['event']=='drive_command_sent']
                failed=[e['data'] for e in events if e['event']=='drive_command_send_failed']
                for e in sent+failed:
                    assert e['send_started_monotonic']<=e['send_completed_monotonic']
                    assert e['source'] in ('periodic','explicit_zero')
                    assert e['payload_xvel_mps']==e['payload']['msg']['xvel']
                    assert abs(e['wheel_speed_mps']+e['payload_xvel_mps'])<1e-9
                    assert e['steering_rad']==e['payload']['msg']['wheelTheta']
                    assert e['steering_rate_rps']==e['payload']['msg']['thetavel']
                assert all(e['send_status']=='write_completed' for e in sent)
                assert all(e['send_status']=='failed_or_uncertain' and e['error'] for e in failed)
                if scenario=='shadow':assert not sent and not failed
                if scenario in SUCCESS_SCENARIOS:
                    ordered=sorted(sent,key=lambda e:e['sequence'])
                    assert not failed and len(ordered)==len(drive)
                    assert [e['sequence'] for e in ordered]==list(range(1,len(ordered)+1))
                    assert [e['payload']['msg'] for e in ordered]==[c for _,c in drive]
                    assert any(e['source']=='explicit_zero' and e['payload_xvel_mps']==0 for e in ordered)
                    assert any(e['payload_xvel_mps']<0 for e in ordered)
                if scenario=='send_failure':assert failed
                if scenario in SUCCESS_SCENARIOS:
                    steps=[b[0]-a[0] for a,b in zip(drive,drive[1:]) if .03<b[0]-a[0]<.3]
                    assert steps and .08<sum(steps)/len(steps)<.13
                    assert all(abs(c['xvel'])*math.cos(c['wheelTheta'])<=(.8 if c['xvel']>0 else float(re.search(r"max_center_speed_mps: ([0-9.]+)",text)[1]))+1e-5 for _,c in drive)
                # No positive drive command after a soft stop/cancel sequence.
                stops=[t for t,channel,x in mock.commands if channel=='table' and x['cmd']=='softScram']
                if stops:assert not any(t>stops[0] and channel=='drive' and -x['msg']['xvel']>0 for t,channel,x in mock.commands)
        finally:mock.close()
if __name__=='__main__':sys.exit(main() or 0)
