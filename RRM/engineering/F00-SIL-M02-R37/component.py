"""Reviewed process snapshot/plan/exec/stop helpers. NEVER invoked operationally in R37.

No flight/parameter/ROS service API. Mutating modes require explicit future scope.
Private snapshots contain original full environment: keep local0600, never commit.
"""
import argparse,base64,hashlib,json,os,signal,time,shutil
from pathlib import Path
ALLOWED={'server':'/opt/ros/jazzy/lib/mavros/mavros_node','native':'/root/AirStack/robot/ros_ws/install/robot_interface/lib/robot_interface/robot_interface_node'}
ORIGINAL_PLUGIN='/root/AirStack/robot/ros_ws/install/mavros_interface/lib/libmavros_interface.so'

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def identity(pid):
 p=Path('/proc')/str(pid);return dict(pid=pid,start_ticks=p.joinpath('stat').read_text().split()[21],argv=p.joinpath('cmdline').read_bytes().decode().strip('\0').split('\0'))
def private_write(path,obj):
 fd=os.open(path,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
 with os.fdopen(fd,'w') as f:json.dump(obj,f,indent=2);f.write('\n')
def verify_package(prefix):
 for line in (prefix/'SHA256SUMS').read_text().splitlines():
  digest,name=line.split('  ',1);p=(prefix/name).resolve();assert prefix.resolve() in p.parents and sha(p)==digest,'PACKAGE_HASH'
 for name,digest in json.loads((prefix/'DEPENDENCIES.json').read_text())['sha256'].items():assert sha(name)==digest,'ABI_DIFFERENCE_'+name

def plan(snapshot,prefix,run,anchor,restored=False):
 role=snapshot['role'];assert snapshot['argv'][0]==ALLOWED[role]
 assert snapshot['environment']['ROS_DOMAIN_ID']=='1'
 assert run and len(run)<=63 and all(c.isascii() and (c.isalnum() or c in '-_') for c in run)
 env=dict(snapshot['environment'])
 if not restored:
  assert not any(k.startswith('RRM_MATCHED') for k in env),'SNAPSHOT_IS_INSTRUMENTED'
  env.update(RRM_MATCHED_READBACK='1',RRM_MATCHED_ROLE=role,RRM_MATCHED_RUN=run,RRM_MATCHED_START_NS=str(anchor),RRM_MATCHED_FILE=f'/root/AirStack/robot/ros_ws/.rrm-diagnostics/{run}/{role}.bin')
  env['LD_PRELOAD']=str(prefix/'lib/librrm_matched.so')+(':'+env['LD_PRELOAD'] if env.get('LD_PRELOAD') else '')
  if role=='native':
   env['AMENT_PREFIX_PATH']=str(prefix)+':'+env.get('AMENT_PREFIX_PATH','');env['LD_LIBRARY_PATH']=str(prefix/'lib')+':'+env.get('LD_LIBRARY_PATH','')
 return dict(argv=list(snapshot['argv']),environment=env,cwd=snapshot['cwd'],role=role,restored=restored)

def main():
 p=argparse.ArgumentParser();p.add_argument('mode',choices=['snapshot','plan','exec','stop']);p.add_argument('--pid',type=int);p.add_argument('--role',choices=ALLOWED);p.add_argument('--state',type=Path,required=True);p.add_argument('--prefix',type=Path);p.add_argument('--run');p.add_argument('--anchor',type=int);p.add_argument('--restored',action='store_true');p.add_argument('--authorized',action='store_true');a=p.parse_args()
 if a.mode=='snapshot':
  assert a.pid and a.role;row=identity(a.pid);assert row['argv'][0]==ALLOWED[a.role]
  proc=Path('/proc')/str(a.pid);env=dict(v.decode().split('=',1) for v in proc.joinpath('environ').read_bytes().split(b'\0') if b'=' in v)
  assert env.get('ROS_DOMAIN_ID')=='1' and not any(k.startswith('RRM_MATCHED') for k in env)
  assert not env.get('RRM_GUARD_TRACE')
  row.update(role=a.role,environment=env,cwd=os.readlink(proc/'cwd'),executable_sha256=sha(row['argv'][0]),params={})
  for i,arg in enumerate(row['argv'][:-1]):
   if arg=='--params-file':
    name=row['argv'][i+1];b=Path(name).read_bytes();assert len(b)<=1024*1024;row['params'][name]=dict(sha256=hashlib.sha256(b).hexdigest(),bytes_base64=base64.b64encode(b).decode())
  backup=a.state.parent/(a.role+'-original-binary');assert not backup.exists();shutil.copy2(row['argv'][0],backup);assert sha(backup)==row['executable_sha256']
  extra=env.get('FASTRTPS_DEFAULT_PROFILES_FILE');row['extra_config_sha256']={extra:sha(extra)} if extra else {}
  if a.role=='native':
   mapped={v.split()[-1] for v in proc.joinpath('maps').read_text().splitlines() if v.endswith('/libmavros_interface.so')}
   assert mapped=={ORIGINAL_PLUGIN},'BASELINE_PLUGIN_MAPPING_UNVERIFIED'
   row['original_plugin_sha256']=sha(ORIGINAL_PLUGIN);dest=a.state.parent/'libmavros_interface.original.so';assert not dest.exists();shutil.copy2(ORIGINAL_PLUGIN,dest);assert sha(dest)==row['original_plugin_sha256']
  private_write(a.state,row);print(json.dumps(dict(snapshot=str(a.state),role=a.role,pid=a.pid,start_ticks=row['start_ticks'],private_environment='RETAIN_LOCAL_NEVER_COMMIT')));return
 if a.mode=='stop':
  assert a.authorized and a.pid;row=json.loads(a.state.read_text())
  expected=row.get('identity',row);expected_argv=row.get('expected_argv',row.get('argv'))
  assert a.pid==expected['pid'] and expected_argv[0] in ALLOWED.values()
  proc=Path('/proc')/str(a.pid)
  if not proc.exists():return
  stat=proc.joinpath('stat').read_text();assert stat.split()[21]==expected['start_ticks']
  if stat.split()[2]=='Z':return
  current=identity(a.pid);assert current['argv']==expected_argv
  os.kill(a.pid,signal.SIGINT);end=time.monotonic()+3
  while time.monotonic()<end:
   proc=Path('/proc')/str(a.pid)
   if not proc.exists() or proc.joinpath('stat').read_text().split()[2]=='Z':return
   time.sleep(.025)
  raise RuntimeError('STOP_FAILED_NO_KILL_NO_RETRY')
 snapshot=json.loads(a.state.read_text());assert a.prefix and a.run and a.anchor;launch=plan(snapshot,a.prefix.resolve(),a.run,a.anchor,a.restored)
 if a.mode=='plan':print(json.dumps(dict(argv=launch['argv'],role=launch['role'],restored=launch['restored'],environment_delta={k:v for k,v in launch['environment'].items() if snapshot['environment'].get(k)!=v},requires='fresh authenticated lightweight simulation/safety preflight and explicit PD scope; private snapshots retained locally'),indent=2));return
 assert a.authorized,'NOT_AUTHORIZED_BY_R37'
 if not a.restored:verify_package(a.prefix.resolve())
 assert sha(launch['argv'][0])==snapshot['executable_sha256']
 assert all(sha(name)==meta['sha256'] for name,meta in snapshot['params'].items()),'ORIGINAL_PARAMETERS_CHANGED_OR_MISSING'
 assert all(sha(name)==digest for name,digest in snapshot.get('extra_config_sha256',{}).items()),'ORIGINAL_DDS_PROFILE_CHANGED'
 if launch['role']=='native':assert sha(ORIGINAL_PLUGIN)==snapshot['original_plugin_sha256']
 # Refuse overlapping original or diagnostic instances. No reset/kill fallback.
 for proc in Path('/proc').iterdir():
  if not proc.name.isdigit() or int(proc.name)==os.getpid():continue
  try:args=proc.joinpath('cmdline').read_bytes().split(b'\0')
  except (FileNotFoundError,PermissionError,ProcessLookupError):continue
  assert not args or args[0].decode(errors='replace')!=launch['argv'][0],'CONFLICTING_INSTANCE'
 directory=Path('/root/AirStack/robot/ros_ws/.rrm-diagnostics')/a.run
 assert directory.is_dir() and directory.resolve().parent==directory.parent.resolve()
 kind='restored' if a.restored else 'instrumented'
 private_write(directory/(launch['role']+'-'+kind+'-exec.json'),dict(identity=identity(os.getpid()),expected_argv=launch['argv'],wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),role=launch['role'],restored=a.restored))
 fd=os.open(directory/(launch['role']+'-'+kind+'.log'),os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600);os.dup2(fd,1);os.dup2(fd,2);os.close(fd)
 os.chdir(launch['cwd']);os.execve(launch['argv'][0],launch['argv'],launch['environment'])

if __name__=='__main__':main()
