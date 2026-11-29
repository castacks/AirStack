"""Docker-internal offline runner. Never uses domain1 or operational executables."""
import argparse,json,os,subprocess,time,hashlib,resource,signal
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--case',required=True);p.add_argument('--full-window',action='store_true');p.add_argument('--tag',default='');a=p.parse_args();root=a.root.resolve()
assert str(root).startswith('/tmp/rrm-r37-')
case=a.case;out=root/'tests'/(case+a.tag);out.mkdir(parents=True,exist_ok=False)
base=dict(os.environ,ROS_DOMAIN_ID='197',ROS_LOCALHOST_ONLY='1',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',FASTRTPS_DEFAULT_PROFILES_FILE=str(root/'source/loopback.xml'),RMW_IMPLEMENTATION='rmw_fastrtps_cpp',RRM_MATCHED_READBACK='1',RRM_MATCHED_OFFLINE_TEST='1',RRM_MATCHED_RUN='r37-'+case+a.tag,FIXTURE_CASE=case,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
for key in ('RRM_GUARD_TRACE','RRM_GUARD_TRACE_DELAY_S','FASTDDS_DEFAULT_PROFILES_FILE'):base.pop(key,None)
base['RRM_MATCHED_START_NS']=str(time.monotonic_ns());lib=root/'package/lib/librrm_matched.so';race=root/'build/librrm_race_fixture.so';exe=root/'build/rrm_ros_fixture';plugin=root/'package/lib/libmavros_interface.so'
base['LD_PRELOAD']=(str(race)+':' if case in ('race','sink_failure') else '')+str(lib)
server_env=dict(base,RRM_MATCHED_ROLE='server',RRM_MATCHED_FILE=str(out/'server.bin'),FIXTURE_DURATION='10' if a.full_window else '5')
native_env=dict(base,RRM_MATCHED_ROLE='native',RRM_MATCHED_FILE=str(out/'native.bin'),FIXTURE_DURATION='8.5' if a.full_window else '3')
commands=[];children=[];start=time.monotonic()
try:
 for role,env,argv in [('server',server_env,[str(exe),'server']),('native',native_env,[str(exe),'raw' if case in ('legacy','reordered') else 'native',str(plugin),'--ros-args','-r','__ns:=/robot_1/interface']+(['-p','use_sim_time:=True'] if case=='sim_clock' else []))]:
  fout=(out/(role+'.stdout.txt')).open('wb');ferr=(out/(role+'.stderr.txt')).open('wb')
  child=subprocess.Popen(argv,env=env,stdout=fout,stderr=ferr,start_new_session=True);fout.close();ferr.close();children.append(child);commands.append(dict(role=role,argv=argv,pid=child.pid,environment={k:env[k] for k in ('ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','FASTRTPS_DEFAULT_PROFILES_FILE','RRM_MATCHED_FILE','RRM_MATCHED_ROLE','RRM_MATCHED_RUN','RRM_MATCHED_START_NS','LD_PRELOAD','FIXTURE_CASE','FIXTURE_DURATION')}))
  if role=='server':time.sleep(.35)
 for child in reversed(children):child.wait(timeout=12)
finally:
 for child in children:
  if child.poll() is None:os.killpg(child.pid,signal.SIGTERM);child.wait(timeout=3)
record=dict(case=case,offline_only=True,commands=commands,exit_codes=[c.returncode for c in children],elapsed_s=time.monotonic()-start,child_rusage=dict(cpu_s=resource.getrusage(resource.RUSAGE_CHILDREN).ru_utime+resource.getrusage(resource.RUSAGE_CHILDREN).ru_stime,maxrss_kib=resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss),binaries={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (lib,plugin,exe,race)})
(out/'run.json').write_text(json.dumps(record,indent=2)+'\n');print(json.dumps(record));assert all(c.returncode==0 for c in children)
if case!='sink_failure':
 from journal import read,correlate
 n=read(out/'native.bin',not a.full_window);s=read(out/'server.bin',not a.full_window);result=dict(native=n,server=s,analysis=correlate(n,s));(out/'analysis.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result['analysis'].items() if k!='transactions'}))
