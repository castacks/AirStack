"""Single-use R34 authorized host orchestration. Never invoke on another target.

Only native robot_interface SIGINT/re-exec is operational. No control clients,
parameter repair, simulator/workflow changes or automatic deployment retry.
"""
import base64
from concurrent.futures import ThreadPoolExecutor, wait, FIRST_EXCEPTION
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import time

ROOT=Path('/root/AirStack')
E=ROOT/'RRM/evidence/F00-SIL-M02-R34'
ROBOT='94640be7feed29a3ada874b675317b58ff8b621fe8bd37f937502773a00080de'
PREFIX='/tmp/rrm-r33-offline-20261129/plugin-install'
X=json.loads((E/'native-original-launch.json').read_text())
RECORD={'authorization':'M02-R34 one native diagnostic deployment and restoration','events':[]}
spec=importlib.util.spec_from_file_location('r34_passive',E/'passive_runner.py')
runner=importlib.util.module_from_spec(spec);spec.loader.exec_module(runner)

def record(kind,**kw):
    row=dict(kind=kind,wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),**kw)
    RECORD['events'].append(row)
    (E/'deployment-record.json').write_text(json.dumps(RECORD,indent=2)+'\n')
    print(json.dumps(row),flush=True)

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def native_instances():
    rows=subprocess.run(['docker','top',ROBOT,'-eo','pid,comm'],capture_output=True,check=True,timeout=3).stdout.decode().splitlines()[1:]
    return [int(r.split()[0]) for r in rows if r.split()[1]=='robot_interface']

def identity(pid):
    p=Path('/proc')/str(pid)
    return dict(pid=pid,start_ticks=p.joinpath('stat').read_text().split()[21],
                argv=p.joinpath('cmdline').read_bytes().decode().strip('\0').split('\0'),
                clock_namespace=os.readlink(p/'ns/time'))

def plugin_identity(pid):
    p=Path('/proc')/str(pid)
    paths={r.split()[-1] for r in (p/'maps').read_text().splitlines() if r.endswith('/libmavros_interface.so')}
    if not paths:return None
    assert len(paths)==1,'AMBIGUOUS_PLUGIN'
    path=paths.pop()
    return dict(path=path,sha256=sha(p/'root'/path.lstrip('/')))

def stop_exact(item,label):
    assert identity(item['pid'])['start_ticks']==item['start_ticks'],'PID_IDENTITY_CHANGED'
    assert identity(item['pid'])['argv']==X['argv'],'NATIVE_ARGV_CHANGED'
    record('native_stop_begin',label=label,identity=item,signal='SIGINT')
    os.kill(item['pid'],signal.SIGINT)
    end=time.monotonic()+3
    while time.monotonic()<end:
        p=Path('/proc')/str(item['pid'])
        if not p.exists() or p.joinpath('stat').read_text().split()[2]=='Z':
            record('native_stop_complete',label=label,identity=item);return
        time.sleep(.025)
    raise RuntimeError('NATIVE_DID_NOT_STOP_NO_KILL_ESCALATION')

def launch(label,candidate=False):
    assert not native_instances(),'DUPLICATE_NATIVE_PREVENTED'
    boot='''import json,os,time
from pathlib import Path
x=json.loads(Path(BACKUP+'/original-launch.json').read_text())
env=dict(os.environ);env.update(x['environment'])
for k in ('RRM_GUARD_TRACE','RRM_GUARD_TRACE_DELAY_S'):env.pop(k,None)
if CANDIDATE:
 env['AMENT_PREFIX_PATH']=PREFIX+':'+env.get('AMENT_PREFIX_PATH','')
 env['LD_LIBRARY_PATH']=PREFIX+'/lib:'+env.get('LD_LIBRARY_PATH','')
 env['RRM_GUARD_TRACE']='1';env['RRM_GUARD_TRACE_DELAY_S']='0'
for name,v in x['params'].items():
 assert Path(name).read_text()==v['text'],'PARAMS_NOT_RESTORABLE'
os.chdir(x['cwd'])
out=Path(x['output_dir'])
(out/(LABEL+'-exec.json')).write_text(json.dumps(dict(container_pid=os.getpid(),start_ticks=Path('/proc/self/stat').read_text().split()[21],wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),argv=x['argv'],diagnostics=CANDIDATE)))
fd=os.open(str(out/(LABEL+'.log')),os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
os.dup2(fd,1);os.dup2(fd,2);os.close(fd)
os.execve(x['argv'][0],x['argv'],env)
'''
    # Literal assignments avoid shell expansion and preserve exact original argv.
    boot='BACKUP='+repr(X['backup_dir'])+'\nPREFIX='+repr(PREFIX)+'\nLABEL='+repr(label)+'\nCANDIDATE='+repr(candidate)+'\n'+boot
    code="import base64;exec(compile(base64.b64decode("+repr(base64.b64encode(boot.encode()).decode())+"),'<r34-native-exec>','exec'))"
    record('native_launch_begin',label=label,candidate=candidate,source=boot)
    r=subprocess.run(['docker','exec','-d',ROBOT,'python3','-B','-c',code],capture_output=True,timeout=5)
    assert r.returncode==0,(r.returncode,r.stderr.decode())
    end=time.monotonic()+2
    while time.monotonic()<end:
        pids=native_instances()
        assert len(pids)<=1,'DUPLICATE_NATIVE_STOP'
        if pids:
            item=identity(pids[0]);mapped=plugin_identity(pids[0])
            if mapped:
                record('native_launch_mapped',label=label,identity=item,plugin=mapped)
                expected=X['candidate_plugin_sha256'] if candidate else X['original_plugin_sha256']
                assert mapped['sha256']==expected,'WRONG_PLUGIN_SELECTION'
                assert item['argv']==X['argv'],'WRONG_NATIVE_ARGS'
                return item
        time.sleep(.025)
    raise RuntimeError('NATIVE_START_OR_MAPPING_NOT_VERIFIED')

def main():
    os.chdir(ROOT)
    assert not (E/'deployment-record.json').exists(),'SINGLE_USE_NO_RETRY'
    assert os.uname().nodename=='731047909eaa4a4c-9518aac32121470f'
    assert sha(ROOT/'RRM/ROADMAP_MANDATE.md')=='bb08dbe25fb2fa9c597b8b844c836d79714389ff29df4d6aab0ca684955be2ac'
    assert native_instances()==[X['host_pid']]
    old=identity(X['host_pid']);assert old['start_ticks']==X['start_ticks']
    assert plugin_identity(old['pid'])['sha256']==X['original_plugin_sha256']
    assert json.loads((E/'activation-prerequisites-corrected-mount-path.stdout.txt').read_text())['result']=='PASS'
    assert json.loads((E/'preflight.json').read_text())['result']=='PASS_SELECTED_SIMULATION_CHAIN'
    # Fresh passive metadata immediately before the approved restart. READY is
    # deliberately not required: READBACK_UNVERIFIED is the diagnostic target.
    safety=(ROOT/'RRM/evidence/F00-SIL-M02-R20/prepared-safety-child.py').read_text()
    initial=safety.replace("raise SystemExit(sample('safety'))","TOPICS={k:v for k,v in TOPICS.items() if '/tasks/' not in k}\nraise SystemExit(sample('safety'))")
    pre=runner.run('immediate-predeployment-state',initial,inside_robot=True)
    assert not pre['stop_reasons'] and not pre['missing_topics'],'PREDEPLOYMENT_UNVERIFIED_STOP'
    assert pre['last']['/robot_1/behavior/drone_safety_monitor/state_health_reason']['message']['data']=='healthy'
    record('prerequisites_verified',original=old,ready=pre['last']['/robot_1/interface/actuation_ready']['message']['data'])
    stopped=False;candidate=None
    try:
        stop_exact(old,'original');stopped=True
        candidate=launch('candidate',True)
        # Both observers are passive. Safety uses existing R20 every-callback
        # checks for a full bounded eight seconds instead of early first-set exit.
        continuous=safety.replace(' and len(counts)<len(bindings)','')
        continuous=continuous.replace("reason=unsafe(topic,data,initial)","reason=unsafe(topic,data,initial)\n            if topic.endswith('/state_health_reason') and data['data']!='healthy':reason='MONITOR_NOT_HEALTHY'\n            if topic.endswith('/pause_intervention_status'):\n                state=json.loads(data['data'])\n                if any(state.get(k) for k in ('active','escalation_required','deadline_exceeded')):reason='MONITOR_INTERVENTION_ACTIVE'")
        collector=(ROOT/'RRM/engineering/F00-SIL-M02-R33/development/collect_trace.py').read_text()
        collector=collector.replace("if __name__=='__main__':main()", "import sys\nsys.argv=['collect_trace.py','--run-id','M02-R34-20261129','--output',"+repr(X['output_dir']+'/trace.jsonl')+"]\nmain()")
        with ThreadPoolExecutor(max_workers=2) as pool:
            futures=[pool.submit(runner.run,'native-trace-collector',collector,inside_robot=True),pool.submit(runner.run,'concurrent-safety',continuous,inside_robot=True)]
            done,pending=wait(futures,return_when=FIRST_EXCEPTION)
            for f in done:
                if f.exception():
                    record('capture_critical_stop',error=repr(f.exception()))
                    stop_exact(candidate,'candidate-critical-stop');candidate=None
                    raise f.exception()
            results=[f.result() for f in futures]
        assert not results[1]['stop_reasons'],'SAFETY_STOP'
        record('bounded_capture_complete',collector=results[0],safety_counts=results[1]['counts'])
        # Exact-topic owner/type discovery, no service clients or broad graph crawl.
        endpoint='''import time,json,rclpy
rclpy.init(args=[]);n=rclpy.create_node('rrm_r34_endpoint',enable_rosout=False,start_parameter_services=False,use_global_arguments=False)
topic='/robot_1/interface/actuation_readback_diagnostic';end=time.monotonic()+1.5
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.025)
rows=[dict(node_name=p.node_name,node_namespace=p.node_namespace,topic_type=p.topic_type,endpoint_gid=list(p.endpoint_gid),qos=str(p.qos_profile)) for p in n.get_publishers_info_by_topic(topic)]
print(json.dumps(dict(topic=topic,publishers=rows,wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns())))
n.destroy_node();rclpy.shutdown()
'''
        ep=runner.run('native-diagnostic-endpoint',endpoint,inside_robot=True)
        assert len(ep['publishers'])==1,'PUBLISHER_PROVENANCE_UNVERIFIED'
        pub=ep['publishers'][0]
        assert (pub['node_name'],pub['node_namespace'],pub['topic_type'])==('robot_interface','/robot_1/interface','std_msgs/msg/String')
        record('publisher_provenance_verified',publisher=pub,candidate=identity(candidate['pid']),plugin=plugin_identity(candidate['pid']))
    except BaseException as error:
        record('capture_error_no_retry',error=repr(error));raise
    finally:
        if stopped:
            try:
                if candidate is not None:stop_exact(candidate,'candidate-restoration')
                elif native_instances():
                    # A launch/mapping assertion may precede assignment. Only stop
                    # the one process whose original argv/diagnostic opt-in match.
                    pids=native_instances();assert len(pids)==1
                    item=identity(pids[0]);assert item['pid']!=old['pid']
                    env=Path('/proc',str(item['pid']),'environ').read_bytes()
                    assert b'RRM_GUARD_TRACE=1\0' in env
                    stop_exact(item,'candidate-failed-launch-restoration')
                restored=launch('restored',False)
                record('rollback_original_mapped',identity=restored,plugin=plugin_identity(restored['pid']))
                post=runner.run('restored-state',initial,inside_robot=True)
                record('rollback_state_observable',identity=identity(restored['pid']),counts=post['counts'],missing_topics=post['missing_topics'],stop_reasons=post['stop_reasons'],ready=post['last'].get('/robot_1/interface/actuation_ready'),status=post['last'].get('/robot_1/interface/actuation_status'))
                assert not post['missing_topics'] and not post['stop_reasons'],'RESTORED_STATE_UNVERIFIED_STOP'
                assert b'RRM_GUARD_TRACE=1\0' not in Path('/proc',str(restored['pid']),'environ').read_bytes()
                record('rollback_complete',original_plugin_sha256=X['original_plugin_sha256'],prior_private_state_restored=False)
            except BaseException as error:
                record('ROLLBACK_FAILED_STOP_ALL_OPERATIONS',error=repr(error));raise

if __name__=='__main__':main()
