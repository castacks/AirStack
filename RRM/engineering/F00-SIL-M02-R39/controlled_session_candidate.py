"""R39 OFFLINE CANDIDATE: corrected R38 rollback, not live-authorized.
Do not run on the current target. R37 stop helper and native libraries unchanged.
"""
from pathlib import Path
import sys,os,time,json,subprocess,threading,signal,hashlib,struct
BASE=Path('/tmp/rrm-r38-session-20261129');PREFIX=BASE/'package';RUN='M02-R38-20261129'
OUT=Path('/root/AirStack/robot/ros_ws/.rrm-diagnostics')/RUN
sys.path.insert(0,str(PREFIX/'tools'))
from component import identity,sha,verify_package,ALLOWED
from recovery import Recovery,View
recovery=Recovery()
record_path=BASE/'deployment-record.json';assert not record_path.exists(),'SINGLE_USE_NO_RETRY'
snapshots={role:json.loads((BASE/'private'/(role+'.json')).read_text()) for role in ('server','native')}
records=[];children={};touched=False;latest={};critical=[];observer_rows=[];lock=threading.Lock();observer=None;reader=None
hz=os.sysconf('SC_CLK_TCK');rssmax={};cpu={};sequence=0
required={t for t in ('/robot_1/interface/mavros/state','/robot_1/interface/mavros/extended_state','/robot_1/interface/actuation_ready','/robot_1/interface/actuation_status','/robot_1/behavior/drone_safety_monitor/state_estimate_timed_out','/robot_1/behavior/drone_safety_monitor/state_health_reason','/robot_1/behavior/drone_safety_monitor/pause_escalation_required','/robot_1/behavior/drone_safety_monitor/pause_intervention_status')}
def rec(kind,**fields):
 row=dict(kind=kind,wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),**fields);records.append(row)
 record_path.write_text(json.dumps(dict(authorization='R38 one matched deployment and original restoration',run=RUN,events=records),indent=2)+'\n');print(json.dumps(row),flush=True);return row
def living(pid):
 p=Path('/proc')/str(pid)
 return p.exists() and p.joinpath('stat').read_text().split()[2]!='Z'
def helper(args):
 p=subprocess.run([sys.executable,'-B',str(PREFIX/'tools/component.py'),*args],capture_output=True,text=True,timeout=5)
 rec('helper',mode=args[0],returncode=p.returncode,stdout=p.stdout[:4096],stderr=p.stderr[:4096]);
 if p.returncode!=0:recovery.fail_capture()
 assert p.returncode==0,'HELPER_FAILED_NO_RETRY'
def fail_if_critical():
 with lock:bad=list(critical)
 if bad:raise RuntimeError('CRITICAL_PASSIVE_STATE:'+json.dumps(bad[0]))
 if observer and observer.poll() is not None:raise RuntimeError('SAFETY_OBSERVER_EXIT')
def drain_observer():
 try:
  with (BASE/'concurrent-safety.jsonl').open('x') as raw:
   for line in observer.stdout:
    if len(line)>8192:raise RuntimeError('WATCH_LINE_BOUND')
    raw.write(line);raw.flush();row=json.loads(line)
    with lock:
     observer_rows.append(row)
     if row.get('kind')=='sample':latest[row['topic']]=row
     if row.get('critical'):critical.append(row)
 except BaseException as error:
  with lock:critical.append(dict(critical=repr(error)))
def mapping(pid):
 p=Path('/proc')/str(pid);paths=sorted({line.split()[-1] for line in p.joinpath('maps').read_text().splitlines() if line.endswith(('libmavros_interface.so','librrm_matched.so'))})
 return {name:sha(name) for name in paths}
def inspect_process(role,pid,restored):
 snap=snapshots[role];item=identity(pid);assert item['argv']==snap['argv'];assert sha(item['argv'][0])==snap['executable_sha256']
 env=dict(v.decode().split('=',1) for v in Path('/proc',str(pid),'environ').read_bytes().split(b'\0') if b'=' in v)
 assert env['ROS_DOMAIN_ID']=='1' and not env.get('RRM_MATCHED_OFFLINE_TEST') and not env.get('RRM_GUARD_TRACE')
 maps=mapping(pid)
 expected_lib='5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b' if restored else '0af97206fb0e03c4226835739dc44d9c17b1ad5ce186bc227dd9d141b23022d3'
 if restored:assert env==snap['environment'] and not any('librrm_matched' in name for name in maps)
 else:assert env.get('RRM_MATCHED_READBACK')=='1' and maps.get(str(PREFIX/'lib/librrm_matched.so'))=='76eb3c783ed94ceb5eb1fc026b18ba19da290f2331ef9488bca68bda06670a41'
 if role=='native':
  libs=[digest for name,digest in maps.items() if name.endswith('libmavros_interface.so')];assert libs==[expected_lib]
 assert all(sha(name)==v['sha256'] for name,v in snap['params'].items())
 return dict(identity=item,role=role,restored=restored,maps=maps,executable_sha256=snap['executable_sha256'],parameter_hashes={k:v['sha256'] for k,v in snap['params'].items()},exact_original_environment=restored)
def launch(role,restored,anchor):
 args=[sys.executable,'-B',str(PREFIX/'tools/component.py'),'exec','--authorized','--state',str(BASE/'private'/(role+'.json')),'--prefix',str(PREFIX),'--run',RUN,'--anchor',str(anchor)]
 if restored:args.append('--restored')
 log=(BASE/(role+('-restored' if restored else '-instrumented')+'-bootstrap.log')).open('xb')
 proc=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);log.close();children[(role,restored)]=proc
 end=time.monotonic()+2;last_error=None
 while time.monotonic()<end:
  if not restored:fail_if_critical()
  if proc.poll() is not None:raise RuntimeError('NEW_COMPONENT_EXIT_'+role+'_'+str(proc.returncode))
  try:
   item=inspect_process(role,proc.pid,restored);rec('component_mapped',**item);return proc
  except (AssertionError,FileNotFoundError,ProcessLookupError) as error:last_error=repr(error)
  time.sleep(.01)
 raise RuntimeError('MAPPING_NOT_VERIFIED_'+role+'_'+str(last_error))
def stop_original(role):
 recovery.requested_stop(role)
 snap=snapshots[role];rec('original_stop_begin',role=role,identity={k:snap[k] for k in ('pid','start_ticks','argv')})
 helper(['stop','--authorized','--pid',str(snap['pid']),'--state',str(BASE/'private'/(role+'.json'))]);rec('original_stopped',role=role)
def stop_candidate(role):
 proc=children.get((role,False))
 if proc is None:return
 state=OUT/(role+'-instrumented-exec.json')
 if living(proc.pid):
  assert state.exists(),'CANDIDATE_EXEC_IDENTITY_MISSING'
  helper(['stop','--authorized','--pid',str(proc.pid),'--state',str(state)])
 proc.wait(timeout=1);rec('diagnostic_stopped',role=role,pid=proc.pid,returncode=proc.returncode)
def resources():
 global sequence
 sequence+=1;rows=[]
 for role in ('server','native'):
  p=children.get((role,False))
  if not p:continue
  assert p.poll() is None,'DIAGNOSTIC_EXIT'
  stat=Path('/proc',str(p.pid),'stat').read_text().split();rss=int(stat[23])*os.sysconf('SC_PAGE_SIZE');ticks=int(stat[13])+int(stat[14]);rssmax[role]=max(rssmax.get(role,0),rss);cpu[role]=ticks/hz
  rows.append(dict(role=role,pid=p.pid,rss_bytes=rss,cpu_total_s=ticks/hz,threads=int(stat[19])))
 for p in OUT.glob('*.log'):assert p.stat().st_size<=2097152,'BOUNDED_LOG_EXCEEDED'
 for role,cap in (('native',1024),('server',512)):
  path=OUT/(role+'.bin')
  if path.exists():
   assert path.stat().st_size==256+160*cap,'JOURNAL_SIZE'
   b=path.read_bytes()[:256]
   if b[:8]==b'RRM37V1\0':
    h=struct.unpack('<8s4I13Q64s64s',b)
    assert not h[13] and not h[14] and not h[16],'JOURNAL_LOSS_FAILURE_CLOCK'
 if sequence%5==0:rec('resource_sample',processes=rows)
def interrupted(sig,frame):raise RuntimeError('ORCHESTRATOR_INTERRUPTED_'+str(sig))
signal.signal(signal.SIGTERM,interrupted);signal.signal(signal.SIGINT,interrupted)
try:
 verify_package(PREFIX);assert not OUT.exists();OUT.mkdir(mode=0o700,parents=True)
 for role,snap in snapshots.items():assert identity(snap['pid'])=={k:snap[k] for k in ('pid','start_ticks','argv')}
 assert sha(BASE/'private/libmavros_interface.original.so')=='5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b'
 obsenv=dict(os.environ,ROS_DOMAIN_ID='1',ROBOT_NAME='robot_1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
 observer=subprocess.Popen([sys.executable,'-B',str(BASE/'safety_watch.py')],env=obsenv,stdout=subprocess.PIPE,stderr=(BASE/'safety-watch.stderr.txt').open('x'),text=True,bufsize=1,start_new_session=True)
 reader=threading.Thread(target=drain_observer);reader.start();end=time.monotonic()+5
 while time.monotonic()<end:
  fail_if_critical()
  with lock:admitted=required.issubset(latest)
  if admitted:break
  time.sleep(.01)
 assert admitted,'IMMEDIATE_STATE_MISSING'
 rec('immediate_predeployment_state',latest=dict(latest),authority='Task silence does not establish absence; actual State disarmed/ON_GROUND and healthy monitor observed; no diagnostic command clients')
 fail_if_critical();touched=True;stop_original('native');fail_if_critical();stop_original('server');fail_if_critical()
 anchor=time.monotonic_ns();rec('capture_anchor',start_ns=anchor,duration_ns=8000000000)
 for role in ('server','native'):launch(role,False,anchor)
 rec('diagnostic_started')
 next_resource=0
 while time.monotonic_ns()<anchor+8000000000:
  fail_if_critical()
  if time.monotonic()>=next_resource:resources();next_resource=time.monotonic()+.1
  with lock:state=latest.get('/robot_1/interface/actuation_status')
  native=children[('native',False)];started=json.loads((OUT/'native-instrumented-exec.json').read_text())['monotonic_ns']
  if state and state['receipt_monotonic_ns']>started+100000000 and state['message']['data'] in ('STARTUP_NOT_VERIFIED','STARTUP_DEADLINE','EXCEPTION','CONFIG_REJECTED','UNSAFE_BEFORE_INITIALIZATION'):
   raise RuntimeError('NATIVE_STARTUP_FAILED_NO_RETRY:'+state['message']['data'])
  time.sleep(.01)
 # At most200ms bounded drain tail, still under the same safety observation.
 end=time.monotonic()+.25
 while time.monotonic()<end:fail_if_critical();time.sleep(.01)
 resources()
 from journal import read,correlate
 n=read(OUT/'native.bin');s=read(OUT/'server.bin');analysis=correlate(n,s)
 assert any(v['kind']=='GUARD' for v in n['events']),'GUARD_HOOK_MISSING'
 assert analysis['matched_transactions']>0,'NO_MATCHED_REQUESTS'
 (BASE/'matched-analysis.json').write_text(json.dumps(dict(native=n,server=s,analysis=analysis),indent=2)+'\n')
 rec('capture_complete',native_events=n['count'],server_events=s['count'],matched=analysis['matched_transactions'],complete=analysis['complete_native_attempts'],timeouts=sum(t['timeout'] for t in analysis['transactions']),rss_max_bytes=rssmax,process_cpu_total_s=cpu)
except BaseException as error:
 recovery.fail_capture()
 rec('critical_or_capture_stop_no_retry',error=repr(error))
finally:
 if touched:
  try:
   for role in ('native','server'):stop_candidate(role)
   # Pending shutdown is not restoration, even while original PID is alive.
   def observe_original(role):
    child=children.get((role,True));snap=snapshots[role]
    pid=child.pid if child else snap['pid']
    expected_ticks=snap['start_ticks'] if child is None else recovery.started_identity[role][1]
    proc=Path('/proc')/str(pid)
    if not proc.exists():return View(pid,expected_ticks,False,True,True)
    stat=proc.joinpath('stat').read_text().split()
    if stat[21]!=expected_ticks:return View(pid,stat[21],True,False,False,stat[2])
    if stat[2]=='Z':return View(pid,stat[21],False,True,True,'Z')
    actual=identity(pid)
    if child is None and actual!={k:snap[k] for k in ('pid','start_ticks','argv')}:
     return View(pid,actual['start_ticks'],True,False,False)
    inspect_process(role,pid,True)
    return View(pid,actual['start_ticks'],True,True,True)
   def start_original(role):
    global restore_boundary
    child=launch(role,True,time.monotonic_ns());actual=identity(child.pid)
    restore_boundary=time.monotonic_ns()
    return View(child.pid,actual['start_ticks'],True,True,True)
   def server_safe(view):
    # Existing observer; require fresh State/ground/monitor AFTER the current
    # restoration observation boundary, not old pre-stop or queued safe data.
    with lock:copy=dict(latest)
    needed={t for t in required if '/actuation_' not in t}
    if any(t not in copy or copy[t]['receipt_monotonic_ns']<=restore_boundary for t in needed):return False
    if any(copy[t].get('critical') for t in needed):return False
    return True
   restore_boundary=time.monotonic_ns();restore_end=time.monotonic()+8
   while True:
    result=recovery.step(observe_original,start_original,server_safe)
    rec('restoration_step',state=result.state,role=result.role,complete=result.complete)
    if result.complete:
     rec('original_components_restored',rss_max_bytes=rssmax,process_cpu_total_s=cpu,prior_private_latch_restored=False);break
    if recovery.halted:raise RuntimeError(result.state+'_'+result.role)
    if time.monotonic()>=restore_end:raise RuntimeError('RESTORATION_OBSERVATION_INCOMPLETE_NO_RETRY')
    time.sleep(.01)
  except BaseException as error:rec('RESTORATION_INCOMPLETE_STOP',error=repr(error))
 if observer:
  if observer.poll() is None:os.killpg(observer.pid,signal.SIGINT)
  try:observer.wait(timeout=2)
  except subprocess.TimeoutExpired:
   rec('OBSERVER_CLEANUP_FAILURE');os.killpg(observer.pid,signal.SIGTERM);observer.wait(timeout=1)
  if reader:reader.join(timeout=1)
 rec('session_finished',observer_returncode=observer.returncode if observer else None,critical_samples=len(critical),task_status_messages=sum(row.get('kind')=='sample' and '/tasks/' in row.get('topic','') for row in observer_rows))
