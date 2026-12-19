"""Actual finish_pickup/return lifecycle with a stationary goal and loopback plant."""
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import time
from mock_integration import Mock

class LiftMock(Mock):
    phase_file=None
    lift_at=0.
    lift_writes=0
    def handle(self,c):
        now=time.monotonic()
        if self.scenario=='lift_already' and self.phase_file and self.phase_file.exists() and not self.lift_at:
            with self.lock:self.height=self.height_target=.08
            self.lift_at=now
        for r in c.get('writes',[]):
            if r['address']=='48' and r['data'][0]>.05:
                self.lift_writes+=1;self.lift_at=now
                if self.scenario=='lift_lost_ack':
                    super().handle(c)
                    return {},0,True
                if self.scenario in ('lift_no_change','lift_short_stable','lift_safety','lift_map','lift_status_outage'):
                    return dict(cmd='table_writes_result',code=0),0,False
                if self.scenario=='lift_low_boundary':r['data'][0]=.070001
                if self.scenario=='lift_high_boundary':r['data'][0]=.089999
        age=now-self.lift_at if self.lift_at else 0
        if self.lift_at and c.get('command')=='get' and any(r['address']=='20' for r in c['reads']):
            with self.lock:
                if self.scenario=='lift_motion':self.speed=.2
                if self.scenario=='lift_pose_drift':self.x=.3;self.pose_snapshot=(self.x,self.y,self.theta)
                if self.scenario=='lift_overheight':self.height=self.height_target=.31
                if self.scenario=='lift_short_stable' and age>1.0:self.height=self.height_target=.08
                if self.scenario=='lift_return_height' and self.route_active:self.height=self.height_target=.06
                if self.scenario=='lift_return_drift' and self.route_active:self.height=self.height_target=.089
            if self.scenario=='lift_feedback_outage':return {},0,True
        result=super().handle(c)
        if self.lift_at and c.get('cmd')=='getAgvStatus':
            if self.scenario=='lift_safety':result[0]['data']['issoftpause']=True
            if self.scenario=='lift_map':result[0]['data']['pos']['mapname']='other-map'
            if self.scenario=='lift_status_outage':return {},0,True
        return result

binary,config_file,scenario=sys.argv[1:]
try:mock=LiftMock(scenario)
except PermissionError:
    print('SKIP: loopback sockets restricted');sys.exit(77)
try:
    with tempfile.TemporaryDirectory(prefix='nav6-lift-') as temp:
        temp=Path(temp);mock.phase_file=temp/'phase'
        config=Path(config_file).read_text()
        config=config.replace('    final_approach:\n      enabled: 1','    final_approach:\n      enabled: 0')
        for key,url in [('table_url',mock.table_url),('drive_url',mock.drive_url)]:
            config=re.sub(r'^(\s+'+key+r':).+$',r'\1 '+url,config,flags=re.M)
        config=config.replace('      timeout_s: 25.0','      timeout_s: '+('2.5' if scenario=='lift_status_outage' else '1.15'))
        if scenario=='lift_custom':config=config.replace('      target_height_m: 0.08','      target_height_m: 0.12')
        if scenario=='lift_return_drift':config=config.replace('      fork_height_drift_m: 0.01','      fork_height_drift_m: 0.005')
        path=temp/'config.yaml';path.write_text(config)
        event_file=temp/'events.jsonl'
        result=subprocess.run([binary,str(path),scenario,str(event_file),str(mock.phase_file)],text=True,capture_output=True,timeout=35)
        mock.close()
        evidence=Path('/tmp/nav6-regression')/scenario;evidence.mkdir(parents=True,exist_ok=True)
        shutil.copytree(temp,evidence,dirs_exist_ok=True)
        (evidence/'commands.json').write_text(json.dumps(mock.commands))
        (evidence/'driver.log').write_text(result.stdout+result.stderr)
        assert result.returncode==0,result.stdout+result.stderr
        events=[json.loads(line) for line in event_file.read_text().splitlines()]
        successful=scenario in ('lift_normal','lift_custom','lift_low_boundary','lift_high_boundary','lift_already')
        assert mock.lift_writes==(0 if scenario=='lift_already' else 1),mock.lift_writes
        assert all(c['msg']['xvel']==0 for _,ch,c in mock.commands if ch=='drive')
        commands=[e for e in events if e['event']=='pickup_lift_command']
        centered=next(e for e in events if e['event']=='pickup_center_finished')
        if commands:assert centered['time']<=commands[0]['time']
        if successful:
            assert mock.starts==0
            stable=next(e for e in events if e['event']=='pickup_lift_stable')
            feedback=[e for e in events if e['event']=='pickup_lift_feedback' and e['time']<=stable['time']]
            stamps=[e['data']['height_received'] for e in feedback]
            assert len(stamps)>=3 and len(set(stamps))==len(stamps)
            assert stable['data']['duration_s']>=.3
            assert max(stamps)-min(stamps)>=.3-1e-6
            route_writes=[(t,r) for t,ch,c in mock.commands if ch=='table' for r in c.get('writes',[]) if r['address']=='260']
            expected=.12 if scenario=='lift_custom' else .08
            assert not route_writes
            assert all(t>=stable['time'] for t,_ in route_writes)
            restored=[e for e in reversed(events) if e['event']=='profile_restored']
            pickup_restored=[e for e in reversed(events) if e['event']=='pickup_restore_finished']
            final=restored[0] if restored else pickup_restored[0]
            assert final['time']>stable['time']
            assert expected-.01-1e-6<=mock.height<=expected+.01+1e-6
            assert mock.soft_stops==0
        else:
            assert mock.starts==(1 if scenario in ('lift_return_height','lift_return_drift') else 0)
            assert mock.soft_stops==1
            assert not any(e['event']=='roundtrip_done' for e in events)
            if scenario=='lift_short_stable':assert not any(e['event']=='pickup_lift_stable' for e in events)
            reasons={'lift_no_change':'timeout','lift_short_stable':'timeout','lift_safety':'safety interlock','lift_map':'map changed','lift_status_outage':'cache stale','lift_feedback_outage':'cache stale','lift_cancel':'task canceled','lift_lost_ack':'WebSocket','lift_return_height':'acceptance window','lift_return_drift':'fork height changed','lift_overheight':'height'}
            if scenario in reasons:
                expected=reasons[scenario] in result.stdout
                evidence_lost='stop evidence lost' in result.stdout and scenario in ('lift_safety','lift_map','lift_feedback_outage')
                # At the short test deadline a bounded idle/route RPC may expire
                # before the loop emits its own timeout. Both must stop without
                # accepting stability or staging any return nodes.
                deadline=scenario in ('lift_no_change','lift_short_stable') and any(s in result.stdout for s in ('deadline','snapshot acquisition too long'))
                assert expected or evidence_lost or deadline,result.stdout
            if scenario in ('lift_no_change','lift_short_stable'):
                assert not any(e['event']=='pickup_lift_stable' for e in events)
                assert not any(r['address']=='260' for _,ch,c in mock.commands if ch=='table' for r in c.get('writes',[]))
        status=[t for t,_,c in mock.commands if c.get('cmd')=='getAgvStatus']
        assert all(b-a>=.95 for a,b in zip(status,status[1:])),status
        print(scenario+': '+result.stdout.strip())
finally:mock.close()
