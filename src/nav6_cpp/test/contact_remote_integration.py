"""Production roundtrip lifecycle against a loopback vehicle, with IO/return faults."""
import json, math, re, shutil, subprocess, sys, tempfile, time
from pathlib import Path
from mock_integration import Mock

class ContactRemoteMock(Mock):
    def __init__(self,scenario):
        self.contact_at=0.;self.return_pose=None;self.pause_windows=[];self.pause_keys=set();self.last_pause_end=0.
        super().__init__(scenario)
    def tick(self):
        now=time.monotonic()
        if self.scenario in ('soft_pause_lifecycle','remote_safety') and hasattr(self,'motion_begun'):
            key=None
            if self.scenario=='soft_pause_lifecycle' and self.motion_begun and self.x>.2 and self.height>.06 and self.height_target>.06:key='before_freeze'
            if self.scenario=='soft_pause_lifecycle' and self.motion_begun and self.height_target<.04 and self.x<4.8:key='after_freeze'
            if self.scenario=='soft_pause_lifecycle' and self.motion_begun and self.x>5.0 and not self.remote_started and self.height_target<.04:key='contact'
            if self.remote_started and (self.scenario=='remote_safety' or now-self.remote_started>.3):key='return'
            if key and key not in self.pause_keys and now>self.last_pause_end+.7:
                self.pause_keys.add(key);self.last_pause_end=now+1.4;self.pause_windows.append((now,self.last_pause_end,key))
            if now<self.last_pause_end:self.speed=0.
        active=bool(getattr(self,'remote_started',0))
        if active and self.scenario=='remote_no_motion':self.speed=0.
        super().tick()
        if active and self.scenario=='remote_pose_stall':
            if self.return_pose is None:self.return_pose=(self.x,self.y,self.theta)
            self.x,self.y,self.theta=self.return_pose
        if active and self.scenario=='remote_cross_track':self.y+=.025
    def handle(self,c):
        feedback=c.get('command')=='get' and any(r['address']=='20' for r in c['reads'])
        active=bool(self.remote_started)
        if active and feedback and self.scenario=='remote_stale':
            with self.lock:self.commands.append((time.monotonic(),'table',c))
            return {},0,True
        result=super().handle(c)
        if c.get('command')=='get':
            for r in result[0].get('data',[]):
                if r['address']=='55':
                    # Match the offset rack in the curved full-lifecycle cases.
                    if self.scenario in ('remote_left','remote_right') and self.x>=5.10:r['value']=[1]
                    if self.scenario=='contact_never':r['value']=[0]
                    if self.scenario=='contact_early':r['value']=[1]
                    if self.scenario=='contact_invalid':r['value']=[2]
                    if self.scenario=='contact_bounce' and r['value']==[1]:
                        if not self.contact_at:self.contact_at=time.monotonic()
                        age=time.monotonic()-self.contact_at
                        if .07<age<.25:r['value']=[0]
                if active and self.scenario=='remote_height' and r['address']=='20':r['value'][2]=.06
            if self.scenario=='contact_missing':result[0]['data']=[r for r in result[0]['data'] if r['address']!='55']
        if active and c.get('cmd')=='getAgvStatus':
            if self.scenario=='remote_map':result[0]['data']['pos']['mapname']='changed'

        if c.get('cmd')=='getAgvStatus' and self.scenario in ('soft_pause_lifecycle','remote_safety'):
            now=time.monotonic();held=any(a<=now<b for a,b,_ in self.pause_windows)
            diagnostic=held or any(b<=now<b+.25 for a,b,_ in self.pause_windows)
            result[0]['data']['issoftpause']=held;result[0]['data']['errorcode']=[10003] if diagnostic else []
        return result

binary,config_file,oracle,scenario=sys.argv[1:]
mock=ContactRemoteMock(scenario)
out=Path('/tmp/nav6-contact-regression')/scenario;out.mkdir(parents=True,exist_ok=True)
try:
    with tempfile.TemporaryDirectory(prefix='nav6-contact-') as tmp:
        tmp=Path(tmp);cfg=Path(config_file).read_text()
        if scenario=='startup_disabled':cfg=re.sub(r'^(    startup_lift:[^\n]*\n)      enabled:.*$',r'\g<1>      enabled: 0',cfg,flags=re.M)
        if scenario=='startup_enabled_custom':cfg=re.sub(r'^    detect_height_m:.*$', '    detect_height_m: 0.12',cfg,flags=re.M)
        cfg=re.sub(r'^  record_directory:.*$', '  record_directory: '+str(tmp/'records'),cfg,flags=re.M)
        cfg=re.sub(r'^  original_project:.*$', '  original_project: '+str(tmp/'original'),cfg,flags=re.M)
        cfg=re.sub(r'^    mode:.*$', '    mode: remote_direct', cfg, flags=re.M)
        cfg=re.sub(r'^    initial_wait_s:.*$', '    initial_wait_s: 3.0',cfg,flags=re.M)
        for k,url in [('table_url',mock.table_url),('drive_url',mock.drive_url)]:cfg=re.sub(r'^(\s+'+k+r':).*$',r'\1 '+url,cfg,flags=re.M)
        cfg=cfg.replace('        - 0.48\n        - -0.23642912490906476\n        - 0.17','        - 0.0\n        - 0.0\n        - 0.0').replace('yaw_B_from_Lu_deg: 3.244659321823469','yaw_B_from_Lu_deg: 0.0')
        cfg=cfg.replace('motion_start_timeout_s: 8.0','motion_start_timeout_s: 1.2').replace('pose_stall_s: 10','pose_stall_s: 1')
        # These legacy lifecycle scenarios validate reverse tracking only;
        # the dedicated final-approach tests cover the post-origin segment.
        cfg=cfg.replace('    final_approach:\n      enabled: 1','    final_approach:\n      enabled: 0')
        path=tmp/'config.yaml';path.write_text(cfg);mock.state_file=tmp/'plant.json';mock.state_file.write_text('[0,0,3.141592653589793]')
        r=subprocess.run([binary,str(path),oracle,scenario,str(mock.state_file)],text=True,capture_output=True,timeout=110)
        mock.close();shutil.copytree(tmp,out,dirs_exist_ok=True);(out/'driver.log').write_text(r.stdout+r.stderr);(out/'commands.json').write_text(json.dumps(mock.commands))
        assert r.returncode==0,(r.stdout+r.stderr)[-4000:]
        result=json.loads(next((tmp/'records').glob('*/result.json')).read_text())
        events=[json.loads(l) for l in next((tmp/'records').glob('*/events.jsonl')).read_text().splitlines()]
        by=lambda n:[e for e in events if e['event']==n]
        ok=scenario in ('startup_disabled','startup_enabled_custom','contact_normal','contact_bounce','remote_normal','remote_left','remote_right','soft_pause_lifecycle','remote_safety')
        assert result['success']==ok,result
        writes=[(t,r) for t,ch,c in mock.commands if ch=='table' for r in c.get('writes',[])]
        assert not any(r['address'] in ('250','251','260') for _,r in writes),'TABLE return route written'
        table_motion={'220','224','600','604','608','60c','610','614','618','61c','620','624','628','62c','640','644','648','64c','660','664','668','66c'}
        assert not any(r['address'].lower() in table_motion for _,r in writes),'TABLE motion profile written during remote control'
        assert len(by('roundtrip_done'))==(1 if ok else 0)
        assert not any(c.get('cmd')=='softScram' and c.get('data') is False for _,_,c in mock.commands)
        if scenario.startswith('contact_') and not ok:
            assert not by('pickup_lift_command') and not by('remote_return_start'),result
        if ok:
            if scenario=='startup_disabled':
                assert by('startup_height_skipped') and not by('startup_height_sent')
                assert [r['data'][0] for _,r in writes if r['address']=='48']==[.08]
                assert by('startup_height_ready')[0]['data']['automatic_adjustment'] is False
            if scenario=='startup_enabled_custom':
                assert not by('startup_height_skipped') and by('startup_height_sent')
                assert [r['data'][0] for _,r in writes if r['address']=='48']==[.12,.035,.08]
            contact=by('pickup_contact_confirmed')[0];lift=by('pickup_lift_stable')[0];start=by('remote_return_start')[0]
            assert contact['monotonic']<lift['monotonic']<start['monotonic']
            assert contact['data']['sample']['contact_input']==1
            assert 0<=contact['data']['extra_distance_m']<=.30
            assert any(e['data']['phase']=='PICKUP_CONTACT' for e in by('pickup_feedback'))
            sent=by('drive_command_sent');reverse=[e for e in sent if e['data']['payload_xvel_mps']>0]
            assert reverse and all(e['monotonic']>lift['monotonic'] for e in reverse)
            assert all(abs(e['data']['desired_speed_mps'])<=.8+1e-6 for e in reverse)
            origin=json.loads(next((tmp/'records').glob('*/origin_snapshot.json')).read_text())['pose_head_map']
            stop=by('actual_return_stop')[0]['data'];assert math.hypot(stop['pose_head_map'][0]-origin[0],stop['pose_head_map'][1]-origin[1])<=.8
            assert .07<=stop['height_m']<=.09
            assert all(.07-1e-6<=e['data']['sample']['height_m']<=.09+1e-6 for e in by('return_feedback'))
            if scenario in ('remote_normal','contact_normal'):assert max(abs(e['data']['desired_speed_mps']) for e in reverse)>.6
        else:
            messages={'contact_never':('pickup_contact_distance_exceeded','pickup_contact_timeout'), 'contact_early':('pickup_contact_unexpected',),
              'remote_no_motion':('return_started_without_motion',),'remote_cancel':('task canceled',),'remote_stale':('return_feedback_stale','feedback expired'),
              'remote_map':('map changed',),'remote_safety':('issoftpause',),'remote_height':('pickup lift acceptance window',),
              'remote_send_failure':('WebSocket',),'remote_pose_stall':('return_pose_stalled',),'remote_cross_track':('return_cross_track_exceeded','return_heading_exceeded')}
            if scenario in messages:assert any(x in result['message'] for x in messages[scenario]),result
        if scenario in ('soft_pause_lifecycle','remote_safety'):
            pauses=by('soft_pause_begin');resumes=by('soft_pause_end')
            assert len(pauses)==len(resumes)==len(mock.pause_windows),(pauses,mock.pause_windows,result)
            if scenario=='soft_pause_lifecycle':assert len(pauses)==4,mock.pause_windows
            for a,b in zip(pauses,resumes):
                assert not any(a['monotonic']<=t<b['monotonic'] and abs(c['msg']['xvel'])>1e-9 for t,ch,c in mock.commands if ch=='drive')
            assert by('roundtrip_done')[0]['monotonic']>resumes[-1]['monotonic']
            assert mock.soft_stops==0 and mock.clear_tasks==0
        status=[t for t,_,c in mock.commands if c.get('cmd')=='getAgvStatus'];assert all(b-a>=.95 for a,b in zip(status,status[1:]))
        print(scenario,'PASS',json.dumps(result),flush=True)
finally:mock.close()
