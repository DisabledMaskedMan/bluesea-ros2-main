"""Exercise pre-detection adjustment without changing post-contact lift semantics."""
import json, re, shutil, subprocess, sys, tempfile, time
from pathlib import Path
from mock_integration import Mock

class StartupMock(Mock):
    marker=None
    def handle(self,c):
        if self.marker and self.marker.exists():
            if self.scenario=='disabled_drift':
                with self.lock:self.height=self.height_target=.09
            if self.scenario=='disabled_outage' and c.get('command')=='get' and any(r['address']=='20' for r in c['reads']):
                return {},0,True
        if self.scenario=='enabled_no_change' and any(r['address']=='48' for r in c.get('writes',[])):
            with self.lock:self.commands.append((time.monotonic(),'table',c))
            return dict(cmd='table_writes_result',code=0),0,False
        return super().handle(c)

binary,config_file,scenario=sys.argv[1:]
mock=StartupMock(scenario)
try:
    with tempfile.TemporaryDirectory(prefix='nav6-startup-') as tmp:
        tmp=Path(tmp);mock.marker=tmp/'phase'
        if scenario=='disabled_high':mock.height=mock.height_target=.12
        if scenario=='disabled_invalid':mock.height=mock.height_target=.01
        cfg=Path(config_file).read_text()
        cfg=re.sub(r'^(    startup_lift:[^\n]*\n)      enabled:.*$',r'\g<1>      enabled: '+('0' if scenario.startswith('disabled') else '1'),cfg,flags=re.M)
        cfg=re.sub(r'^    detect_height_m:.*$','    detect_height_m: 0.12',cfg,flags=re.M)
        cfg=re.sub(r'^    detect_height_timeout_s:.*$','    detect_height_timeout_s: 2.0',cfg,flags=re.M)
        for k,url in [('table_url',mock.table_url),('drive_url',mock.drive_url)]:cfg=re.sub(r'^(\s+'+k+r':).*$',r'\1 '+url,cfg,flags=re.M)
        path=tmp/'config.yaml';path.write_text(cfg)
        r=subprocess.run([binary,str(path),scenario,str(tmp/'events.jsonl'),str(mock.marker)],text=True,capture_output=True,timeout=25)
        mock.close();out=Path('/tmp/nav6-startup-regression')/scenario;out.mkdir(parents=True,exist_ok=True)
        shutil.copytree(tmp,out,dirs_exist_ok=True);(out/'commands.json').write_text(json.dumps(mock.commands));(out/'driver.log').write_text(r.stdout+r.stderr)
        assert r.returncode==0,r.stdout+r.stderr
        events=[json.loads(s) for s in (tmp/'events.jsonl').read_text().splitlines()]
        by=lambda name:[e for e in events if e['event']==name]
        height_writes=[r['data'][0] for _,ch,c in mock.commands if ch=='table' for r in c.get('writes',[]) if r['address']=='48']
        assert height_writes==([] if scenario.startswith('disabled') else [.12]),height_writes
        assert mock.starts==0 and mock.soft_stops==1
        assert all(c['msg']['xvel']==0 for _,ch,c in mock.commands if ch=='drive')
        if scenario in ('enabled','disabled_low','disabled_high'):
            ready=by('startup_height_ready')[0];height=ready['data']['reference_height_m']
            target=.035 if scenario=='disabled_low' else .12
            assert target-.005<=height<=target+.02,(height,target)
            assert ready['data']['automatic_adjustment']==(scenario=='enabled')
        else:
            assert not by('startup_height_ready'),r.stdout
            if scenario=='disabled_cancel':assert 'task canceled' in r.stdout
            if scenario=='disabled_invalid':assert 'outside operating bounds' in r.stdout
            if scenario=='disabled_drift':assert 'overtravel' in r.stdout or 'failed to settle' in r.stdout
            if scenario=='disabled_outage':assert 'stale' in r.stdout or 'STOP UNCONFIRMED' in r.stdout
        print(scenario,'PASS',r.stdout.strip(),flush=True)
finally:mock.close()
