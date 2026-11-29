"""R40 single authorized original-native recovery. MAVROS is immutable here."""
import os,sys,time,json,subprocess,threading,hashlib
from pathlib import Path
BASE=Path('/tmp/rrm-r40-original-recovery-20261129')
HELPERS=BASE/'helpers'
RUN='M02-R40-20261129'
OUT=Path('/root/AirStack/robot/ros_ws/.rrm-diagnostics')/RUN
sys.path.insert(0,str(BASE))
from recovery import Recovery,View
from importlib.util import spec_from_file_location,module_from_spec
sp=spec_from_file_location('component',HELPERS/'tools/component.py');component=module_from_spec(sp);sp.loader.exec_module(component)
snapshot=json.loads((BASE/'private/native.json').read_text())
expected=json.loads((BASE/'original-identities.json').read_text())
server=next(x for x in expected['components'] if x['role']=='server')
assert server['pid']==27734 and server['start_ticks']=='157009300'
assert snapshot['pid']==27654 and snapshot['start_ticks']=='157002977'
record_path=BASE/'recovery-record.json';assert not record_path.exists(),'SINGLE_SESSION_NO_RETRY'
records=[];critical=[];latest={};rows=[];lock=threading.Lock()
observer=None;reader=None;new_native=None;new_identity=None;failure=None;post_start=None
recovery=Recovery();server_samples=0;first_ready=None;last_check=0
required={t for t in ('/robot_1/interface/mavros/state','/robot_1/interface/mavros/extended_state','/robot_1/behavior/drone_safety_monitor/state_estimate_timed_out','/robot_1/behavior/drone_safety_monitor/state_health_reason','/robot_1/behavior/drone_safety_monitor/pause_escalation_required','/robot_1/behavior/drone_safety_monitor/pause_intervention_status')}
def rec(kind,**values):
 row=dict(kind=kind,wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),**values);records.append(row)
 record_path.write_text(json.dumps(dict(authorization='R40 one original-native stop/start; MAVROS never signaled or restarted',run=RUN,events=records),indent=2)+'\n')
 print(json.dumps(row),flush=True);return row
def server_check():
 global server_samples
 p=Path('/proc')/str(server['pid']);s=p.joinpath('stat').read_text().split()
 assert s[21]==server['start_ticks'] and s[2]!='Z','MAVROS_IDENTITY_OR_EXIT_STOP'
 assert component.identity(server['pid'])['argv']==server['argv'],'MAVROS_ARGV_CHANGED'
 assert hashlib.sha256(p.joinpath('environ').read_bytes()).hexdigest()==server['environment_sha256'],'MAVROS_ENV_CHANGED'
 assert 'librrm_matched.so' not in p.joinpath('maps').read_text(),'MAVROS_INSTRUMENTATION_UNAPPROVED'
 server_samples+=1
 rec('mavros_continuity',pid=server['pid'],start_ticks=s[21],state=s[2],environment_sha256=server['environment_sha256'])
 return View(server['pid'],s[21],True,True,True)
def fail_if_critical():
 with lock:bad=list(critical)
 if bad:raise RuntimeError('SAFETY_OR_OBSERVER_STOP:'+json.dumps(bad[0]))
 if observer is not None and observer.poll() is not None:raise RuntimeError('OBSERVER_ENDED_EARLY')
def drain():
 try:
  with (BASE/'concurrent-state.jsonl').open('x') as raw:
   for text in observer.stdout:
    if len(text)>8192:raise RuntimeError('OBSERVER_LINE_BOUND')
    raw.write(text);raw.flush();row=json.loads(text)
    with lock:
     rows.append(row)
     if row.get('kind')=='sample':latest[row['topic']]=row
     if row.get('critical'):critical.append(row)
 except BaseException as error:
  with lock:critical.append(dict(critical=repr(error)))
def fresh_safe(after):
 with lock:copy=dict(latest)
 return required.issubset(copy) and all(copy[t]['receipt_monotonic_ns']>after and not copy[t].get('critical') for t in required)
def observe(role):
 if role=='server':return server_check()
 assert role=='native'
 pid=new_native.pid if new_native is not None else snapshot['pid']
 p=Path('/proc')/str(pid)
 ticks=new_identity['start_ticks'] if new_identity else snapshot['start_ticks']
 if not p.exists():return View(pid,ticks,False,True,True)
 stat=p.joinpath('stat').read_text().split()
 if stat[21]!=ticks:return View(pid,stat[21],True,False,False,stat[2])
 if stat[2]=='Z':return View(pid,ticks,False,True,True,'Z')
 assert component.identity(pid)['argv']==snapshot['argv'],'NATIVE_ARGV_CHANGED'
 return View(pid,ticks,True,True,True)
def verify_new():
 assert new_native is not None and new_native.poll() is None,'NEW_NATIVE_EXIT'
 proc=Path('/proc')/str(new_native.pid);item=component.identity(new_native.pid)
 assert item['argv']==snapshot['argv']
 env=dict(v.decode().split('=',1) for v in proc.joinpath('environ').read_bytes().split(b'\0') if b'=' in v)
 assert env==snapshot['environment'],'ORIGINAL_ENVIRONMENT_DIFFERENCE'
 maps={line.split()[-1] for line in proc.joinpath('maps').read_text().splitlines() if line.endswith(('libmavros_interface.so','librrm_matched.so'))}
 assert maps=={component.ORIGINAL_PLUGIN},'UNAPPROVED_NATIVE_MAPPING'
 assert component.sha(component.ORIGINAL_PLUGIN)==snapshot['original_plugin_sha256']
 assert component.sha(item['argv'][0])==snapshot['executable_sha256']
 assert all(component.sha(name)==v['sha256'] for name,v in snapshot['params'].items())
 return item
def launch_original(role):
 global new_native,new_identity,post_start
 assert role=='native','MAVROS_START_FORBIDDEN'
 fail_if_critical();server_check()
 # Exactly one launch is reserved by the R39 coordinator before entering here.
 assert new_native is None,'NO_SECOND_NATIVE_START'
 argv=[sys.executable,'-B',str(HELPERS/'tools/component.py'),'exec','--authorized','--restored','--state',str(BASE/'private/native.json'),'--prefix',str(HELPERS),'--run',RUN,'--anchor',str(time.monotonic_ns())]
 rec('original_native_start_begin',argv=argv)
 with (BASE/'native-bootstrap.log').open('xb') as log:
  new_native=subprocess.Popen(argv,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 end=time.monotonic()+2
 while time.monotonic()<end:
  fail_if_critical()
  try:
   item=verify_new();new_identity=item;post_start=time.monotonic_ns()
   rec('original_native_mapped',identity=item,executable_sha256=snapshot['executable_sha256'],plugin_sha256=snapshot['original_plugin_sha256'],environment_exact=True,configurations={k:v['sha256'] for k,v in snapshot['params'].items()})
   return View(item['pid'],item['start_ticks'],True,True,True)
  except (AssertionError,FileNotFoundError,ProcessLookupError):
   if new_native.poll() is not None:raise RuntimeError('NATIVE_BOOTSTRAP_EXIT_'+str(new_native.returncode))
  time.sleep(.01)
 raise RuntimeError('ORIGINAL_NATIVE_MAPPING_NOT_VERIFIED')
try:
 assert component.sha(HELPERS/'tools/component.py')=='918a878f36edf02e9ce148e6b469efe2d6caac97a574abab45746ea41c0ab3c9'
 assert snapshot['original_plugin_sha256']=='5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b'
 assert not OUT.exists();OUT.mkdir(parents=True,mode=0o700)
 assert not (BASE/'observer-stop').exists()
 server_check()
 env=dict(os.environ,ROS_DOMAIN_ID='1',ROBOT_NAME='robot_1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
 observer=subprocess.Popen([sys.executable,'-B',str(BASE/'state_watch.py')],env=env,stdout=subprocess.PIPE,stderr=(BASE/'state-watch.stderr.txt').open('x'),text=True,bufsize=1)
 reader=threading.Thread(target=drain);reader.start();end=time.monotonic()+5
 while time.monotonic()<end:
  fail_if_critical()
  if fresh_safe(0) and {'/robot_1/interface/actuation_status','/robot_1/interface/actuation_ready'}.issubset(latest):break
  time.sleep(.01)
 else:raise RuntimeError('IMMEDIATE_SAFE_STATE_NOT_ESTABLISHED')
 rec('immediate_pre_native_stop',latest=dict(latest))
 recovery.requested_stop('native');rec('original_native_stop_begin',pid=snapshot['pid'],start_ticks=snapshot['start_ticks'],signal='SIGINT',stop_limit_s=3)
 # No server PID can be passed to this mutator.
 argv=[sys.executable,'-B',str(HELPERS/'tools/component.py'),'stop','--authorized','--pid',str(snapshot['pid']),'--state',str(BASE/'private/native.json')]
 p=subprocess.run(argv,capture_output=True,text=True,timeout=5)
 rec('original_native_stop_result',returncode=p.returncode,stdout=p.stdout,stderr=p.stderr)
 if p.returncode!=0:
  recovery.fail_capture();raise RuntimeError('NATIVE_STOP_FAILED_NO_RETRY')
 assert not observe('native').alive,'NATIVE_EXIT_NOT_CONFIRMED'
 exit_confirmed=time.monotonic_ns();rec('original_native_exit_confirmed')
 server_check();fail_if_critical()
 # Refresh server/ground/monitor observations after native exit. MAVROS stays live.
 end=time.monotonic()+8
 while time.monotonic()<end and not fresh_safe(exit_confirmed):
  fail_if_critical();server_check();time.sleep(.1)
 assert fresh_safe(exit_confirmed),'POST_STOP_SERVER_ADMISSION_NOT_VERIFIED'
 result=recovery.step(observe,launch_original,lambda view:fresh_safe(exit_confirmed))
 rec('r39_recovery_step',state=result.state,role=result.role)
 assert new_native is not None and recovery.starts=={'server':0,'native':1},'RECOVERY_START_COUNT_INVALID'
 # One bounded post-mapping observation; inspect every received state callback.
 end_ns=post_start+8000000000
 while time.monotonic_ns()<end_ns:
  fail_if_critical()
  if time.monotonic()-last_check>=.1:
   server_check();item=observe('native');assert item.alive and item.identity_verified
   last_check=time.monotonic()
  with lock:copy=dict(latest)
  status=copy.get('/robot_1/interface/actuation_status')
  ready=copy.get('/robot_1/interface/actuation_ready')
  if status and status['receipt_monotonic_ns']>=post_start:
   value=status['message']['data']
   if value in ('STARTUP_NOT_VERIFIED','STARTUP_DEADLINE','EXCEPTION','CONFIG_REJECTED','UNSAFE_BEFORE_INITIALIZATION','READBACK_UNVERIFIED'):raise RuntimeError('NATIVE_GUARD_STOP:'+value)
   if value=='READY' and first_ready is None:first_ready=status['receipt_monotonic_ns'];rec('first_READY',receipt_monotonic_ns=first_ready)
  if first_ready and ready and ready['receipt_monotonic_ns']>first_ready and not ready['message']['data']:raise RuntimeError('NATIVE_READINESS_LOSS')
  time.sleep(.01)
 assert first_ready is not None,'NO_READY_WITHIN_BOUNDED_OBSERVATION'
 final_step=recovery.step(observe,launch_original,lambda view:fresh_safe(exit_confirmed))
 assert final_step.complete,'RECOVERY_COMPONENT_VERIFICATION_INCOMPLETE'
 rec('bounded_recovery_observation_complete',first_ready_mono_ns=first_ready,observation_start_mono_ns=post_start,observation_end_mono_ns=time.monotonic_ns(),mavros_identity_samples=server_samples,native_identity=verify_new(),native_starts=recovery.starts['native'],server_starts=recovery.starts['server'])
except BaseException as error:
 failure=repr(error);recovery.fail_capture();rec('CRITICAL_STOP_NO_RETRY',error=failure,native_started=new_native is not None,server_starts=0)
finally:
 if observer:
  (BASE/'observer-stop').write_text('owned observer cleanup only\n')
  try:observer.wait(timeout=2)
  except subprocess.TimeoutExpired:rec('OBSERVER_CLEANUP_INCOMPLETE_NO_SIGNAL')
  if reader:reader.join(timeout=1)
 rec('session_finished',failure=failure,observer_returncode=observer.returncode if observer else None,mavros_identity_samples=server_samples,native_starts=recovery.starts['native'],mavros_starts=recovery.starts['server'],signals_to_MAVROS=0,native_identity=new_identity,new_startup_episode=True if new_identity else False)
