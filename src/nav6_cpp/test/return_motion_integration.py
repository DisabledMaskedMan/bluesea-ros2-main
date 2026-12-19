"""Real VehicleSession return lifecycle; endpoints are isolated loopback mocks."""
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import time
from mock_integration import Mock

class ReturnMock(Mock):
    delayed=False
    def tick(self):
        if not self.route_active:
            return super().tick()
        age=time.monotonic()-self.route_start
        hold=self.scenario in ('return_no_motion','return_idle_no_motion') or (self.scenario in ('return_delay','return_late') and not self.delayed and age<(.45 if self.scenario=='return_delay' else 2.))
        if self.scenario=='return_idle_no_motion' and age>.5:
            self.route_active=False;self.route_ended=time.monotonic();return super().tick()
        if hold:
            self.route_active=False
            super().tick()
            self.route_active=True
        else:
            if self.scenario in ('return_delay','return_late') and not self.delayed:
                self.delayed=True;self.route_start+=.45 if self.scenario=='return_delay' else 2.
            super().tick()
    def handle(self,c):
        age=time.monotonic()-self.route_start if self.route_start else 0
        feedback=c.get('command')=='get' and any(r['address']=='20' for r in c['reads'])
        if feedback and self.route_start and age>.15:
            if self.scenario=='return_feedback_stale' or (self.scenario=='return_feedback_gap' and age<.85):
                # Drop only high-rate replies; fresh 1 Hz safety cannot mask it.
                with self.lock:self.commands.append((time.monotonic(),'table',c))
                return {},0,True
        if self.scenario=='return_status_stale' and self.route_start and c.get('cmd')=='getAgvStatus':
            with self.lock:self.commands.append((time.monotonic(),'table',c))
            return {},0,True
        result=super().handle(c)
        if self.route_active:
            if feedback and self.scenario=='return_wheel_only':
                for row in result[0]['data']:
                    if row['address']=='20':row['value'][0]=-.08
            if c.get('cmd')=='getAgvStatus':
                status=result[0]['data']
                if self.scenario=='return_softpause':status['issoftpause']=True
                if self.scenario=='return_emergency':status['emgstop']=True
                if self.scenario=='return_collision':status['currentFv']=0
                if self.scenario=='return_fault':status['motorcode']=[0,0,10032,0,0,0,0,0]
            if c.get('command')=='get' and self.scenario=='return_route_fault':
                for row in result[0]['data']:
                    if row['address']=='212':row['value']=[4]
        return result

binary,config_file,scenario=sys.argv[1:]
try:mock=ReturnMock(scenario)
except PermissionError:
    print('SKIP: loopback sockets restricted');sys.exit(77)
try:
    with tempfile.TemporaryDirectory(prefix='nav6-return-') as tmp:
        tmp=Path(tmp);config=Path(config_file).read_text()
        for key,url in [('table_url',mock.table_url),('drive_url',mock.drive_url)]:
            config=re.sub(r'^(\s+'+key+r':).+$',r'\1 '+url,config,flags=re.M)
        config=config.replace('    motion_start_timeout_s: 8.0','    motion_start_timeout_s: 1.3')
        path=tmp/'config.yaml';path.write_text(config);event_file=tmp/'events.jsonl'
        r=subprocess.run([binary,str(path),scenario,str(event_file),str(tmp/'phase')],text=True,capture_output=True,timeout=35)
        mock.close();events=[json.loads(line) for line in event_file.read_text().splitlines()]
        evidence=Path('/tmp/nav6-regression')/scenario;evidence.mkdir(parents=True,exist_ok=True)
        shutil.copytree(tmp,evidence,dirs_exist_ok=True)
        (evidence/'commands.json').write_text(json.dumps(mock.commands));(evidence/'driver.log').write_text(r.stdout+r.stderr)
        assert r.returncode==0,r.stdout+r.stderr
        assert mock.starts==1,'return start must never be resent'
        assert all(c['msg']['xvel']==0 for _,ch,c in mock.commands if ch=='drive')
        successful=scenario in ('return_normal','return_delay','return_map_only','return_wheel_only','return_feedback_gap')
        assert mock.soft_stops==(0 if successful else 1)
        by_name=lambda name:[e for e in events if e['event']==name]
        assert by_name('return_start_ack') and by_name('return_motion_watch_begin')
        snapshots=by_name('return_controller_snapshot');assert snapshots
        sample=snapshots[0]['data']['sample']
        for key in ('status_raw','status_requested','status_received','motion_received','pose_requested','pose_received','status_age_s','motion_age_s'):
            assert key in sample,key
        if successful:
            observed=by_name('return_motion_observed');assert len(observed)==1
            assert not by_name('return_started_without_motion')
            if scenario=='return_delay':assert observed[0]['data']['elapsed_s']>=.4
            if scenario=='return_wheel_only':assert observed[0]['data']['displacement_m']==0 and observed[0]['data']['wheel_mps']>.06
            if scenario=='return_map_only':assert observed[0]['data']['wheel_mps']==0 and observed[0]['data']['displacement_m']>.005
        elif scenario in ('return_no_motion','return_late'):
            assert 'return_started_without_motion' in r.stdout
            failure=by_name('return_started_without_motion');assert len(failure)==1
            assert 1.3<=failure[0]['data']['elapsed_s']<2.2
            assert mock.clear_tasks==1 and not by_name('return_motion_observed')
        elif scenario in ('return_feedback_stale','return_status_stale'):
            assert 'return_feedback_stale' in r.stdout
            assert by_name('return_feedback_failed')[0]['data']['reason']=='return_feedback_stale'
        elif scenario=='return_idle_no_motion':
            assert 'return completed outside origin tolerance' in r.stdout
            assert not by_name('return_motion_observed')
        elif scenario=='return_route_fault':
            assert 'TABLE route state/fault invalid' in r.stdout
            assert any(e['data']['fault_212']==4 for e in snapshots)
        elif scenario=='return_cancel':assert 'task canceled' in r.stdout
        else:
            assert by_name('safety_status_rejected'),r.stdout
            expected={'return_softpause':'issoftpause','return_emergency':'emgstop','return_collision':'collision','return_fault':'motor fault'}[scenario]
            assert expected in r.stdout,r.stdout
            assert not by_name('return_started_without_motion')
        status=[t for t,_,c in mock.commands if c.get('cmd')=='getAgvStatus']
        assert all(b-a>=.95 for a,b in zip(status,status[1:]))
        assert not any(c.get('cmd')=='softScram' and c.get('msg',{}).get('data') is False for _,_,c in mock.commands)
        print(scenario+': '+r.stdout.strip())
finally:mock.close()
