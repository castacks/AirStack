#!/usr/bin/env python3
"""Future explicit PD release only. Default performs no Docker/ROS operations.

Staging/build/topology are separate reviewed prerequisites. This entry launches
one memory-delivered diagnostic and one persistent observed canonical graph.
It cannot stop/restart a SUT or invoke a build/workflow/control command.
"""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

HERE=Path(__file__).resolve().parent


def bootstrap(module,path):
    text=path.read_text()
    return 'import sys,types; m=types.ModuleType('+repr(module)+'); sys.modules['+repr(module)+']=m; exec(compile('+repr(text)+','+repr(str(path))+',"exec"),m.__dict__); '


def validate(release):
    if release.get('authorize_execution') is not True:raise ValueError('NO_PD_EXECUTION_RELEASE')
    required=['pd_execution_decision','workflow_id','submitted_specification_revision','outer_workspace_image_digest','robot_container_id','robot_image_id','daemon_id','authority_evidence','truth_motion_evidence','intervention_evidence','native_build_provenance','transaction_evidence_method','startup_health_watch','artifact_sha256','artifact_path','staging_review']
    if any(not isinstance(release.get(k),str) or not release[k].strip() or 'UNVERIFIED' in release[k].upper() for k in required):raise ValueError('UNRESOLVED_ENTRY_CONDITION')
    if release.get('dependency_wait_s')!=180 or release.get('native_deadline_s')!=10:raise ValueError('EXPERIMENTAL_BUDGET_ONLY')
    if not release.get('installed_files'):raise ValueError('NO_INSTALLED_HASHES')
    if hashlib.sha256(Path(release['artifact_path']).read_bytes()).hexdigest()!=release['artifact_sha256']:raise ValueError('ARTIFACT_HASH_MISMATCH')


def command(argv,input=None):
    result=subprocess.run(argv,input=input,capture_output=True,timeout=8)
    if result.returncode or len(result.stdout)>262144 or len(result.stderr)>262144:raise RuntimeError('BOUNDED_COMMAND_FAILED '+repr(argv))
    return result.stdout


def execute(release,out):
    validate(release)
    # Lock is consumed even on failure; this program never retries a trial.
    out.mkdir(parents=True,exist_ok=False)
    (out/'single-attempt.json').write_text(json.dumps(release,indent=2))
    target=release['robot_container_id']
    meta=json.loads(command(['docker','inspect','--format','{"Id":{{json .Id}},"Image":{{json .Image}},"Running":{{json .State.Running}},"Env":{{json .Config.Env}}}',target]))
    if meta['Id']!=target or meta['Image']!=release['robot_image_id'] or not meta['Running']:raise ValueError('TARGET_IMAGE_MISMATCH')
    daemon=command(['docker','info','--format','{{.ID}}']).decode().strip()
    if daemon!=release['daemon_id']:raise ValueError('DAEMON_IDENTITY')
    env=dict(s.split('=',1) for s in meta['Env'])
    if env.get('AUTOLAUNCH')!='false' or env.get('AIRSTACK_STACK_ENTRY')!='f00_m04b':raise ValueError('STAGING_NOT_HELD')
    processes=command(['docker','top',target,'-eo','pid,comm']).decode()
    if any('robot_interface' in line or 'mavros_node' in line for line in processes.splitlines()[1:]):raise ValueError('EXISTING_GRAPH')
    remote='/tmp/rrm-m04b1-'+str(time.time_ns())
    config=dict(output=remote,domain=1,duration_s=205.0)
    child=bootstrap('capture',HERE/'capture.py')
    child+='import os; os.environ["OPENBLAS_NUM_THREADS"]="1"; os.environ["OMP_NUM_THREADS"]="1"; '
    child+=bootstrap('rrm_record',HERE/'record_ros.py')+'raise SystemExit(sys.modules["rrm_record"].main('+repr(config)+'))'
    request=json.dumps(dict(source=child,deadline_s=210)).encode()
    assert len(child.encode())<=65536
    supervisor=(HERE/'owned_client_210.py').read_text()
    prefix=['docker','exec','-e','ROS_DOMAIN_ID=1','-e','ROBOT_NAME=robot_1','-e','AIRSTACK_STACK_ENTRY=f00_m04b',target]
    # Python modules are found in the image; no shell startup/autolaunch is run.
    parent=subprocess.Popen(prefix[:-1]+['-i',target,'/bin/bash','--noprofile','--norc','-c','set -e; source /opt/ros/jazzy/setup.bash; source /root/AirStack/robot/ros_ws/install/local_setup.bash; exec python3 -B -c "$1"','rrm-diagnostic',supervisor],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    parent.stdin.write(request);parent.stdin.close();parent.stdin=None
    (out/'diagnostic-request.json').write_bytes(request)
    (out/'diagnostic-parent-command.json').write_text(json.dumps(parent.args))
    # One bounded wait for readiness; no repeated launch/collector attempt.
    wait='import pathlib,time,sys; p=pathlib.Path('+repr(remote+'/recorder-ready.json')+'); end=time.monotonic()+5\nwhile not p.exists() and time.monotonic()<end: time.sleep(.02)\nsys.exit(0 if p.exists() else 2)'
    command(prefix+['python3','-B','-c',wait])
    driver=bootstrap('capture',HERE/'capture.py')+bootstrap('rrm_launch',HERE/'launch_observed.py')
    driver+='raise SystemExit(sys.modules["rrm_launch"].run('+repr(release)+','+repr(remote)+'))'
    # Detached graph belongs to SUT. It is never a child of diagnostic supervisor.
    command(['docker','exec','-d','-e','ROS_DOMAIN_ID=1','-e','ROBOT_NAME=robot_1','-e','AIRSTACK_STACK_ENTRY=f00_m04b',target,'/bin/bash','--noprofile','--norc','-c','set -e; source /opt/ros/jazzy/setup.bash; source /root/AirStack/robot/ros_ws/install/local_setup.bash; exec python3 -B -c "$1"','rrm-graph',driver])
    (out/'remote-output-path.txt').write_text(remote+'\n')
    try:stdout,stderr=parent.communicate(timeout=214)
    except subprocess.TimeoutExpired:
        # Cleanup unverified; no SUT or remote parent kill is attempted.
        (out/'CLEANUP_UNVERIFIED').write_text('Outer diagnostic client did not return; PD intervention/review required. No retry.\n')
        raise
    (out/'supervisor.stdout.json').write_bytes(stdout);(out/'supervisor.stderr.txt').write_bytes(stderr)
    report=json.loads(stdout)
    if report['cleanup_status']!='PASS' or report['child_returncode']!=0:raise RuntimeError('CAPTURE_OR_CLEANUP_FAILED; STOP/PD review, no retry')
    print(json.dumps(dict(remote_output=remote,cleanup='PASS',trial_acceptance='REQUIRES_SEPARATE_EVIDENCE_REVIEW',SUT_graph='remains under PD operational plan')))


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('release');parser.add_argument('--execute',action='store_true');parser.add_argument('--output',default='m04b1-trial-evidence');args=parser.parse_args()
    release=json.loads(Path(args.release).read_text());validate(release)
    if args.execute:execute(release,Path(args.output))
    else:print('RELEASE STRUCTURE CHECK ONLY; no Docker/ROS action. Deployment/measurement evidence still requires PD review.')
