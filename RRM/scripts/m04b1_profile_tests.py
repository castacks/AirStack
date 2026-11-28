"""Real process tests in the isolated development container only."""
import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

BASE=Path('/rrm/engineering/F00-STARTUP-M04B-1')
OUT=Path('/rrm/evidence/F00-STARTUP-M04B-1')
SUP=BASE/'owned_client_210.py'
assert os.environ['ROS_DOMAIN_ID']=='230'
sentinel=subprocess.Popen([sys.executable,'-c','import time; time.sleep(1000)'],start_new_session=True)
results=[]

def run(name,source,deadline,interrupt=False,failed=False):
    start=datetime.datetime.now(datetime.timezone.utc).isoformat()
    argv=[sys.executable,'-B',str(SUP)]
    if failed:
        # Test double only for the final group-existence check; real child exits/reaps.
        wrapper="import os,runpy,sys; orig=os.killpg; os.killpg=lambda p,s: None if s==0 else orig(p,s); runpy.run_path(sys.argv[1],run_name='__main__')"
        argv=[sys.executable,'-B','-c',wrapper,str(SUP)]
    request=json.dumps(dict(source=source,deadline_s=deadline))
    child=subprocess.Popen(argv,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,start_new_session=True,text=True)
    child.stdin.write(request);child.stdin.close();child.stdin=None
    if interrupt:
        time.sleep(.4);os.kill(child.pid,signal.SIGINT)
    stdout,stderr=child.communicate(timeout=float(deadline)+5 if isinstance(deadline,(int,float)) else 5)
    (OUT/(name+'.stdout.json')).write_text(stdout)
    (OUT/(name+'.stderr.txt')).write_text(stderr)
    report=json.loads(stdout) if stdout else None
    item=dict(name=name,argv=argv,request=dict(source=source,deadline_s=deadline),started_utc=start,finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),exit_code=child.returncode,report=report,sentinel_alive=sentinel.poll() is None)
    results.append(item);(OUT/(name+'.result.json')).write_text(json.dumps(item,indent=2)+'\n')
    assert item['sentinel_alive']
    if failed:
        assert child.returncode==2 and report['cleanup_status']=='FAIL' and not report['owned_group_absent']
        assert report['child_reaped'] and report['child_proc_absent']
    elif name=='profile-overflow':
        assert child.returncode==2 and report['output_overflow'] and report['output']['stdout']['bytes']==65536
        assert report['child_reaped'] and report['child_proc_absent'] and report['owned_group_absent']
    elif name=='profile-invalid':
        assert child.returncode!=0 and report is None
    else:
        assert child.returncode==0 and report['cleanup_status']=='PASS'
        assert all(s['owned_group']==report['child_pid']!=sentinel.pid for s in report['signals_to_owned_group_only'])
        if name=='profile-210-deadline':
            assert report['deadline_s']==210 and 210<=report['elapsed_steady_s']<214
            assert report['child_returncode']==-9
        if interrupt:assert report['stop_reason']=='PARENT_STOP_REQUEST'
    print(json.dumps(dict(case=name,exit_code=child.returncode,qualification='PASS')),flush=True)

try:
    run('profile-normal',"print('normal completion')",210)
    run('profile-short-timeout','import time; time.sleep(1000)',.25)
    run('profile-interrupted','import time; time.sleep(1000)',210,interrupt=True)
    run('profile-failed-cleanup',"print('synthetic group-presence failure')",210,failed=True)
    run('profile-overflow',"import os,time; os.write(1,b'x'*70000); time.sleep(1000)",210)
    run('profile-invalid',"print('must not execute')",211)
    run('profile-210-deadline','import signal,time; signal.signal(signal.SIGTERM,signal.SIG_IGN); time.sleep(1000)',210)
finally:
    sentinel.terminate();sentinel.wait(timeout=2)
    (OUT/'PROFILE_RESULTS.json').write_text(json.dumps(dict(results=results,sentinel_reaped=sentinel.returncode is not None,scope='isolated container; failed group check injected, no orphan intentionally created'),indent=2)+'\n')
