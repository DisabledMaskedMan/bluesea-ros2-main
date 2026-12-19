"""Passive startup waiting; every socket is localhost and no vehicle is used."""
import json
import math
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from mock_integration import Mock

class OriginMock(Mock):
    def tick(self):
        elapsed=time.monotonic()-self.began
        self.speed=.2 if self.scenario!='settle' or elapsed<.5 else 0.
        super().tick()
        if self.scenario=='settle' and elapsed>=.5 and self.stopped_at is None:
            self.stopped_at=time.monotonic()
    def handle(self,c):
        result=super().handle(c)
        if c['cmd']=='getAgvStatus':
            # Preserve the supported pre-existing 60001 notice at baseline.
            if self.scenario=='settle':result[0]['data']['errorcode']=[60001]
            if self.scenario=='emergency':result[0]['data']['emgstop']=True
        return result

binary,config_file,scenario=sys.argv[1:]
# The inherited plant starts inside __init__; initialize fields before it.
OriginMock.began=time.monotonic();OriginMock.stopped_at=None
mock=OriginMock(scenario)
try:
    with tempfile.TemporaryDirectory(prefix='nav6-origin-') as tmp:
        tmp=Path(tmp);cfg=Path(config_file).read_text()
        cfg=re.sub(r'^      stop_timeout_s:.*$','      stop_timeout_s: 1.8',cfg,flags=re.M)
        for key,url in [('table_url',mock.table_url),('drive_url',mock.drive_url)]:
            cfg=re.sub(r'^(\s+'+key+r':).*$',r'\1 '+url,cfg,flags=re.M)
        path=tmp/'config.yaml';path.write_text(cfg)
        began=time.monotonic()
        result=subprocess.run([binary,str(path),scenario,str(tmp/'events.jsonl'),str(tmp/'result.json')],capture_output=True,text=True,timeout=10)
        elapsed=time.monotonic()-began
        mock.close()
        out=Path('/tmp/nav6-origin-regression')/scenario;out.mkdir(parents=True,exist_ok=True)
        shutil.copytree(tmp,out,dirs_exist_ok=True)
        (out/'driver.log').write_text(result.stdout+result.stderr)
        (out/'commands.json').write_text(json.dumps(mock.commands))
        assert result.returncode==0,result.stdout+result.stderr
        actual=json.loads((tmp/'result.json').read_text())
        events=[json.loads(s) for s in (tmp/'events.jsonl').read_text().splitlines()]
        verified=[e for e in events if e['event']=='origin_baseline_verified']
        assert actual['success']==(scenario=='settle'),actual
        # Waiting never takes over the current controller task or sends actuators.
        assert not any(ch=='drive' or c.get('command')=='set' or c['cmd'] in ('softScram','clearTask') for _,ch,c in mock.commands),mock.commands
        if scenario=='settle':
            assert mock.stopped_at is not None
            assert len(verified)==1 and verified[0]['time']>=mock.stopped_at+.08,verified
            assert verified[0]['data']['samples']>=3
            sample=verified[0]['data']['sample']
            assert sample['pose_received']>mock.stopped_at,sample
            assert math.hypot(sample['pose_head_map'][0]-mock.x,sample['pose_head_map'][1]-mock.y)<.03,sample
        else:
            assert not verified
            assert any(e['event']=='origin_wait_failed' for e in events)
            if scenario=='timeout':assert 'timed out' in actual['message'] and 1.7<=elapsed<3.5,(actual,elapsed)
            if scenario=='cancel':assert 'task canceled' in actual['message'] and elapsed<1.2,(actual,elapsed)
            if scenario=='emergency':assert 'emergency' in actual['message'].lower() or 'emgstop' in actual['message'].lower(),actual
        print(scenario,'PASS',actual,'elapsed',round(elapsed,3),flush=True)
finally:
    mock.close()
