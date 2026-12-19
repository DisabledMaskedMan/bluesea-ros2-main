"""Exercise the actual lower() stale/cancel branches using loopback only."""
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from mock_integration import Mock

binary,config_file,scenario=sys.argv[1:]
try:
    mock=Mock(scenario)
except PermissionError:
    print('SKIP: loopback sockets restricted');sys.exit(77)
try:
    with tempfile.TemporaryDirectory(prefix='nav6-lower-') as temp:
        mock.height=mock.height_target=.1
        config=Path(config_file).read_text()
        for key,url in [('table_url',mock.table_url),('drive_url',mock.drive_url)]:
            config=re.sub(r'^(\s+'+key+r':).+$',r'\1 '+url,config,flags=re.M)
        path=Path(temp)/'config.yaml';path.write_text(config)
        event_file=Path(temp)/'events.jsonl'
        result=subprocess.run([binary,str(path),scenario,str(event_file)],text=True,capture_output=True,timeout=40)
        mock.close()
        evidence=Path('/tmp/nav6-regression')/scenario;evidence.mkdir(parents=True,exist_ok=True)
        shutil.copytree(temp,evidence,dirs_exist_ok=True)
        (evidence/'commands.json').write_text(json.dumps(mock.commands))
        (evidence/'driver.log').write_text(result.stdout+result.stderr)
        assert result.returncode==0,result.stdout+result.stderr
        events=[json.loads(line) for line in event_file.read_text().splitlines()]
        check=next(e['data'] for e in events if e['event']=='lower_feedback_check')
        assert check['max_age_s']==.15 and check['waiting_for_fresh_feedback'],check
        if scenario=='lower_stale_pose':assert check['pose_age_s']>.15 and check['height_age_s']<=.15
        if scenario=='lower_stale_height':assert check['height_age_s']>.15 and check['pose_age_s']<=.15
        assert mock.lower_writes==(0 if scenario=='lower_wait_cancel' else 1)
        assert mock.soft_stops==1 and mock.starts==0
        assert all(c['msg']['xvel']==0 for _,channel,c in mock.commands if channel=='drive')
        cleanup=next(e['data'] for e in events if e['event']=='abort_cleanup')
        assert cleanup['stop_confirmed'] and not cleanup['errors'],cleanup
        print(result.stdout.strip())
finally:
    mock.close()
