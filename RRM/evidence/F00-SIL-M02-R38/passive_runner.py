"""R20 evidence runner: unchanged owned-child supervisor, no retries."""
import base64, datetime, hashlib, json, subprocess, sys
from pathlib import Path
E = Path(__file__).resolve().parent
SUPERVISOR = Path('RRM/scripts/m02a_owned_client.py')

def run(stem, source, *, inside_robot=False):
    request = dict(source=source, deadline_s=10)
    (E/(stem+'.request.json')).write_text(json.dumps(request,indent=2)+'\n')
    argv = [sys.executable, '-B', str(SUPERVISOR)]
    if inside_robot:
        robot='94640be7feed29a3ada874b675317b58ff8b621fe8bd37f937502773a00080de'
        boot="import base64;exec(compile(base64.b64decode('"+base64.b64encode(SUPERVISOR.read_bytes()).decode()+"'),'<rrm-owned-supervisor>','exec'))"
        argv=['docker','exec','-i','-e','ROS_DOMAIN_ID=1','-e','ROBOT_NAME=robot_1','-e','OPENBLAS_NUM_THREADS=1','-e','OMP_NUM_THREADS=1',robot,'bash','-c','source /opt/ros/jazzy/setup.bash && exec python3 -B -c '+__import__('shlex').quote(boot)]
    started=datetime.datetime.now(datetime.timezone.utc).isoformat()
    r=subprocess.run(argv,input=json.dumps(request).encode(),capture_output=True,timeout=16)
    (E/(stem+'.supervisor.json')).write_bytes(r.stdout)
    (E/(stem+'.transport.stderr.txt')).write_bytes(r.stderr)
    (E/(stem+'.command.json')).write_text(json.dumps(dict(argv=argv,started_utc=started,finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),outer_exit_code=r.returncode,outer_timeout_s=16,supervisor_sha256=hashlib.sha256(SUPERVISOR.read_bytes()).hexdigest(),source_sha256=hashlib.sha256(source.encode()).hexdigest(),scope='R38 bounded targeted metadata or passive subscriptions; source preserved; no retry'),indent=2)+'\n')
    report=json.loads(r.stdout)
    for k in ('stdout','stderr'):
        (E/(stem+'.'+k+'.txt')).write_bytes(base64.b64decode(report['output'][k]['data']))
    assert r.returncode==0 and report['child_returncode']==0, 'INSPECTION_FAILED_STOP_NO_RETRY'
    assert report['child_reaped'] and report['child_proc_absent'] and report['owned_group_absent'], 'CLEANUP_FAILURE_STOP'
    assert not report['output_overflow'] and report['stop_reason'] is None, 'CAPTURE_FAILURE_STOP'
    assert not report['signals_to_owned_group_only'], 'UNEXPECTED_TERMINATION_STOP'
    return json.loads((E/(stem+'.stdout.txt')).read_text())
