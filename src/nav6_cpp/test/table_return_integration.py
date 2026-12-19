"""Controller-gated TABLE execution. All vehicle sockets bind to localhost."""
import json, math, re, shutil, subprocess, sys, tempfile, time
from pathlib import Path
from mock_integration import Mock

SUCCESS=('normal','short','no_motion','stalled','stale','height','softpause','emergency','collision','wheel_lock',
         'controller_fault','map','steering85','pose_jump','pose_invalid','pose_outage','pose_slow','release_disabled','pause_idle','pause_running','pause_twice')
class TableMock(Mock):
    def __init__(self,scenario):
        self.case=scenario;self.pause_total=0.;self.pause_windows=[]
        super().__init__('normal')
        with self.lock:self.x=4.2;self.theta=0.;self.pose_snapshot=(self.x,0.,0.)
    def tick(self):
        if not getattr(self,'route_active',False):return super().tick()
        now=time.monotonic();dt=now-self.updated;self.updated=now
        elapsed=now-self.route_start
        windows=[(.3,1.7),(2.,3.2)] if self.case=='pause_twice' else [(.3,1.7)] if self.case.startswith('pause_') or self.case=='softpause' else []
        self.pause_windows=[(self.route_start+a,self.route_start+b) for a,b in windows]
        paused=any(a<=elapsed<b for a,b in windows)
        self.pause_total=sum(max(0.,min(elapsed,b)-a) for a,b in windows if elapsed>a)
        elapsed-=self.pause_total
        duration=.1 if self.case=='short' else 1.8
        fraction=min(1.,elapsed/duration)
        x,y,theta=self.route_from;gx,gy,gtheta=self.route_origin
        if self.case in ('no_motion','no_start','timeout'):fraction=0.
        if self.case=='stalled' and elapsed>.2:fraction=.1
        self.x=x+(gx-x)*fraction;self.y=y+(gy-y)*fraction;self.theta=theta+(gtheta-theta)*fraction
        self.speed=-math.hypot(gx-x,gy-y)/duration
        if self.case in ('no_motion','no_start','timeout') or paused:self.speed=0.
        if self.case=='steering85':self.steer=math.radians(85)
        if self.case=='height':self.height=self.height_target=.2
        # Controller reports completion independently of application pose/wheel interpretation.
        if elapsed>=duration and self.case not in ('no_start','timeout'):
            self.route_active=False;self.speed=0.;self.route_ended=now
        gap=self.height_target-self.height
        self.height+=math.copysign(min(abs(gap),.15*dt),gap) if gap else 0.
    def handle(self,c):
        active=bool(self.route_start)
        result=super().handle(c)
        if self.case.startswith('release_disabled'):
            self.profile['480']=1  # Reproduce the field controller forcing this register high.
            if c.get('command')=='get':
                for r in result[0].get('data',[]):
                    if r['address']=='480':r['value']=[1]
        if active and c.get('command')=='get':
            addresses={r['address'] for r in c['reads']}
            if self.case=='state_outage' and '211' in addresses and not self.soft_stops:return {},0,True
            if self.case=='pose_outage' and '100' in addresses:return {},0,True
            if self.case=='stale' and '20' in addresses:return {},0,True
            if self.case=='pose_slow' and '100' in addresses:return result[0],.4,False
        if c.get('command')=='get':
            for r in result[0].get('data',[]):
                if active and self.case=='route_fault' and r['address']=='212':r['value']=[1]
                if active and self.case=='fault213' and r['address']=='213':r['value']=[1]
                if active and self.case=='invalid_state' and r['address']=='211' and not self.soft_stops:r['value']=[2]
                if active and self.case=='no_start' and r['address']=='211':r['value']=[0]
                if active and self.case in ('pause_idle','pause_twice','pause_no_resume','pause_cancel') and r['address']=='211':
                    if any(a<=time.monotonic()<b for a,b in self.pause_windows) or self.case=='pause_no_resume' and self.pause_total>0:r['value']=[0]
                if active and self.case=='pause_fault' and r['address']=='212' and self.pause_total>0:r['value']=[1]
                if active and self.case=='pose_invalid' and r['address']=='100':r['value']=['.nan',0,0]
                if active and self.case=='pose_jump' and r['address']=='100':r['value'][0]+=10
                if active and self.case=='stalled' and r['address']=='100':r['value']=list(self.route_from)
                if self.case=='readback' and r['address']=='2f0':r['value']=[9.]
                if self.case=='release_readback' and r['address']=='480' and self.profile.get('480')==0:r['value']=[1]
                if self.case in ('restore_mismatch','release_disabled_restore_mismatch') and self.route_ended and r['address']=='220' and self.profile.get('220')==0:r['value']=[9.]
                if self.case=='restore_fault' and self.route_ended and r['address']=='212':r['value']=[1]
        if active and c.get('cmd')=='getAgvStatus':
            if self.case=='status_outage':return {},0,True
            flags={'softpause':'issoftpause','emergency':'emgstop','collision':'collisionwarning','wheel_lock':'wheellock'}
            if self.case in flags and self.case!='softpause':result[0]['data'][flags[self.case]]=True
            if self.case.startswith('pause_') or self.case=='softpause':
                now=time.monotonic();held=any(a<=now<b for a,b in self.pause_windows)
                diagnostic=held or any(b<=now<b+.25 for a,b in self.pause_windows)
                result[0]['data']['issoftpause']=held
                result[0]['data']['errorcode']=[10003] if diagnostic else []
            if self.case=='controller_fault':result[0]['data']['errorcode']=[1]
            if self.case=='map':result[0]['data']['pos']['mapname']='changed'
        if self.case=='lost_ack' and any(r['address']=='250' for r in c.get('writes',[])):return {},0,True
        return result

def run(binary,config_file,scenario):
    mock=TableMock(scenario);evidence=Path('/tmp/nav6-table-regression')/scenario;evidence.mkdir(parents=True,exist_ok=True)
    try:
        with tempfile.TemporaryDirectory(prefix='nav6-table-') as tmp:
            tmp=Path(tmp);cfg=Path(config_file).read_text()
            disabled=scenario.startswith('release_disabled')
            cfg=re.sub(r'^    table_change_480_enabled:.*$', '    table_change_480_enabled: '+('0' if disabled else '1'),cfg,flags=re.M)
            cfg=re.sub(r'^  original_project:.*$', '  original_project: '+str(tmp/'original'),cfg,flags=re.M)
            for k,url in [('table_url',mock.table_url),('drive_url',mock.drive_url)]:cfg=re.sub(r'^(\s+'+k+r':).*$',r'\1 '+url,cfg,flags=re.M)
            cfg=re.sub(r'^(    pickup_contact:[^\n]*\n)      enabled: 1',r'\1      enabled: 0',cfg,flags=re.M)
            cfg=re.sub(r'^    route_timeout_s:.*$', '    route_timeout_s: '+('1.0' if scenario=='timeout' else '2.8' if scenario.startswith('pause_') or scenario=='softpause' else '8.0'),cfg,flags=re.M)
            cfg=re.sub(r'^    motion_start_timeout_s:.*$', '    motion_start_timeout_s: 0.7',cfg,flags=re.M)
            cfg=re.sub(r'^    start_timeout_s:.*$', '    start_timeout_s: 0.5',cfg,flags=re.M)
            cfg=cfg.replace('target_pose: [0.0, 0.0, 0.0]','target_pose: [3.7, 0.0, 0.0]' if scenario=='short' else 'target_pose: [0.0, 0.0, 0.0]')
            path=tmp/'config.yaml';path.write_text(cfg)
            r=subprocess.run([binary,str(path),scenario,str(tmp/'events.jsonl'),str(tmp/'result.json')],text=True,capture_output=True,timeout=32)
            mock.close();shutil.copytree(tmp,evidence,dirs_exist_ok=True)
            (evidence/'commands.json').write_text(json.dumps(mock.commands));(evidence/'driver.log').write_text(r.stdout+r.stderr)
            assert r.returncode==0,r.stdout+r.stderr
            result=json.loads((tmp/'result.json').read_text());events=[json.loads(l) for l in (tmp/'events.jsonl').read_text().splitlines()]
            by=lambda n:[e for e in events if e['event']==n]
            success=scenario in SUCCESS;assert result['success']==success,result
            writes=[(t,r) for t,ch,c in mock.commands if ch=='table' for r in c.get('writes',[])]
            assert not any(r['address']=='162' for _,ch,c in mock.commands for r in c.get('reads',[])+c.get('writes',[]))
            assert all(r['type']=='uint16' and r['len']==2 for _,ch,c in mock.commands for r in c.get('reads',[])+c.get('writes',[]) if r['address']=='480')
            assert all(c['msg']['xvel']==0 for _,ch,c in mock.commands if ch=='drive'),'remote motion in TABLE mode'
            assert by('pickup_lift_stable') and by('return_mode_selected')[0]['data']['mode']=='table_direct'
            routes=[r for _,r in writes if r['address']=='260'];assert len(routes)==(1 if scenario=='readback' else 2),routes
            assert abs(routes[0]['data'][0]-4.2)<.02
            if len(routes)==2:assert routes[1]['data'][:3]==([3.7,0,0] if scenario=='short' else [0,0,0])
            assert all(r['data']==[0] for _,r in writes if r['address']=='253')
            starts=[t for t,r in writes if r['address']=='250'];assert len(starts)==(0 if scenario=='readback' else 1)
            if starts:
                after=[(t,ch,c) for t,ch,c in mock.commands if t>starts[0]]
                assert not any(ch=='drive' for _,ch,c in after),'remote command after TABLE start'
                # Immediate cancellation may precede the collector's next poll.
                if scenario not in ('lost_ack','cancel','release_disabled_cancel'):
                    assert any(c.get('cmd')=='getAgvStatus' for _,ch,c in after),'soft-pause status collector missing'
                assert not any(r['address'] in ('20','55') for _,ch,c in after for r in c.get('reads',[])),'legacy high-rate collector running'
            zeros=[t for t,r in writes if r['address']=='480' and r['data']==[0]]
            ones=[t for t,r in writes if r['address']=='480' and r['data']==[2]]
            person=by('person_detect');transport=by('person_detect_transport')
            if disabled:
                assert not ones and not person and not transport,'disabled flow wrote 480=2 or published person_detect'
                assert not zeros,'disabled TABLE return wrote 480=0'
                assert not by('collision_register_released')
                assert mock.profile['480']==1
                assert starts and by('profile_prepared')
                assert not any(r['address']=='480' for t,ch,c in mock.commands if t>starts[0] for r in c.get('reads',[])),'disabled TABLE return read back 162'
            else:
                assert zeros and len(ones)==1
                assert person[0]['data']['value'] is True and person[0]['data']['phase']=='pickup_prepare'
                for event in person:
                    value=2 if event['data']['value'] else 0
                    verified=[e for e in by('collision_register') if e['data']['value']==value and e['monotonic']<=event['monotonic']]
                    assert verified and event['data']['register_480_verified'] is True,'notification before 480 verification'
                if success:
                    assert [e['data']['value'] for e in person]==[True,False]
                    assert person[-1]['data']['phase']==('table_controller_completed' if scenario in ('short','pose_invalid','pose_outage','pose_slow','no_motion','stalled') else 'table_distance')
                if scenario=='person_distance_failure':
                    assert 'person_detect publish failed' in result['message'] and len(by('person_detect_publish_failed'))==1
                if scenario=='release_readback':assert not any(not e['data']['value'] for e in transport),'false published after failed readback'
            assert not by('actual_return_stop'),'TABLE must not claim measured stop'
            pauses=by('soft_pause_begin');resumes=by('soft_pause_end')
            if scenario.startswith('pause_') or scenario=='softpause':
                assert len(pauses)==(0 if scenario=='pause_fault' else 2 if scenario=='pause_twice' else 1),(pauses,result)
                if success:assert len(resumes)==len(pauses)
                for a,b in zip(pauses,resumes):
                    assert b['data']['elapsed_s']>=1.0
                    assert not any(a['monotonic']<=t<=b['monotonic'] for t,r in writes if r['address'] in ('480','220'))
                assert len(starts)==1
            if success:
                assert len(by('table_return_completed'))==1 and mock.soft_stops==0
                assert mock.profile['480']==(1 if disabled else 0) and mock.profile['220']==0
                assert by('table_return_completed')[0]['data']['480']==(None if disabled else 0)
                assert by('table_return_completed')[0]['data']['release_480_enabled'] is not disabled
                assert by('table_return_completed')[0]['data']['stop_verified'] is False
                if scenario=='normal':
                    dist=[e['data']['distance_m'] for e in by('table_return_distance_from_pickup') if e['monotonic']<zeros[0]]
                    assert dist[-1]>=3.0 and all(d<3 for d in dist[:-1]),dist
                if scenario in ('short','pose_invalid','pose_outage','pose_slow','no_motion','stalled'):
                    assert by('collision_register_released')[0]['data']['phase']=='table_controller_completed'
                    assert zeros[0]>=mock.route_ended
                if scenario in ('pose_invalid','pose_outage','pose_slow'):assert by('table_pose_unavailable')
            else:
                assert mock.soft_stops==1 and not by('table_return_completed'),result
                if scenario!='release_readback':assert mock.profile['480']==(1 if disabled else 0),result
                if scenario=='release_disabled_cancel':
                    assert mock.clear_tasks==1 and mock.profile['220']==0
                    assert 'task canceled' in result['message'],result
                if scenario=='release_disabled_restore_mismatch':assert 'parameter readback mismatch 220' in result['message'],result
                if scenario=='lost_ack':assert mock.starts==1 and mock.clear_tasks==1
                if scenario=='readback':assert mock.starts==0
                if starts:assert by('abort_cleanup')[-1]['data']['stop_confirmed'] is False
            print(scenario,'PASS',result,flush=True)
    finally:mock.close()
if __name__=='__main__':run(*sys.argv[1:])
