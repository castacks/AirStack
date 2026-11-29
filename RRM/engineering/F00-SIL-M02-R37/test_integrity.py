"""Tests the built core with real mmap/drain/dynamic loading, then raw validators."""
import argparse,subprocess,json,os,struct,hashlib,copy
from pathlib import Path
from journal import read,correlate,H,E
p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--tag',default='');p.add_argument('--suite-suffix',default='-release');p.add_argument('--fault-suffix',default='');a=p.parse_args();root=a.root
out=root/('integrity-tests'+a.tag);out.mkdir(exist_ok=False)
base=dict(os.environ,ROS_DOMAIN_ID='197',RRM_MATCHED_OFFLINE_TEST='1',RRM_MATCHED_READBACK='1',RRM_MATCHED_ROLE='native',OPENBLAS_NUM_THREADS='1')
core=root/'package/lib/librrm_matched.so';fixture=root/'build/librrm_race_fixture.so';exe=root/'build/rrm_stress';results=[]
def note(name,**extra):results.append(dict(case=name,result='PASS',**extra));print('PASS',name,flush=True)
for mode in ('healthy','concurrent_small','overflow','concurrent','clock_regression','abrupt_acquisition','abrupt_exit','interrupted_write','preexisting'):
 f=out/(mode+'.bin');env=dict(base,RRM_MATCHED_FILE=str(f),RRM_MATCHED_RUN='integrity-'+mode,LD_PRELOAD=str(fixture)+':'+str(core) if mode=='interrupted_write' else str(core),FIXTURE_CASE=mode)
 if mode=='preexisting':f.write_bytes(b'KEEP')
 actual='healthy' if mode in ('interrupted_write','preexisting') else mode
 r=subprocess.run([str(exe),actual],env=env,capture_output=True,timeout=4)
 (out/(mode+'.stdout.txt')).write_bytes(r.stdout);(out/(mode+'.stderr.txt')).write_bytes(r.stderr)
 expected={'abrupt_acquisition':23,'abrupt_exit':25,'interrupted_write':24}.get(mode,0)
 assert r.returncode==expected,(mode,r.returncode,r.stderr)
 if mode=='preexisting':assert f.read_bytes()==b'KEEP';note(mode,exit_code=r.returncode);continue
 if mode in ('healthy','concurrent_small'):
  j=read(f,True);assert j['count']==(100 if mode=='healthy' else 400);note(mode,count=j['count'],exit_code=r.returncode)
 else:
  try:read(f,True)
  except ValueError as e:note(mode,rejected=str(e),exit_code=r.returncode)
  else:raise AssertionError('FALSE_HEALTHY_'+mode)
source=(out/'healthy.bin').read_bytes()
def rejected(name,data):
 f=out/(name+'.bin');f.write_bytes(data)
 try:read(f,True)
 except ValueError as e:note(name,rejected=str(e))
 else:raise AssertionError('ACCEPTED_CORRUPTION_'+name)
rejected('truncated_header',source[:40]);rejected('truncated_record',source[:-80]);bad=bytearray(source);bad[H.size+24]^=4;rejected('corrupt_record',bad)
bad=bytearray(source);struct.pack_into('<Q',bad,120,999);rejected('bad_last_event',bad)
bad=bytearray(source);struct.pack_into('<Q',bad,104,0);rejected('missing_seal',bad)
try:read(out/'healthy.bin')
except ValueError as e:assert str(e)=='EARLY_END';note('live_rejects_early_offline_window')
else:raise AssertionError('EARLY_LIVE_SUCCESS')
# Correlate actual final-library ROS records, not synthetic proximity-only input.
nh=read(root/'tests'/('healthy'+a.suite_suffix)/'native.bin');sh=read(root/'tests'/('healthy'+a.suite_suffix)/'server.bin');analysis=correlate(nh,sh)
assert analysis['matched_transactions']>=25
for t in analysis['transactions']:
 times=t['times'];assert all(k in times for k in ('SEND_BEGIN','SEND_END','SERVER_TAKE','CALLBACK_BEGIN','CALLBACK_END','RESPONSE_BEGIN','RESPONSE_END','CLIENT_TAKE','HANDLE_ENTER','PENDING_FOUND','PROMISE_BEFORE','PROMISE_AFTER','WAIT_BEGIN','WAIT_END'))
 assert t['mechanism']=='NO_TIMEOUT'
note('actual_full_lifecycle',matched=analysis['matched_transactions'])
for name,key,value in [('clock_mismatch','clock_namespace','time:[other]'),('epoch_mismatch','run','other')]:
 wrong=copy.deepcopy(sh);wrong[key]=value
 try:correlate(nh,wrong)
 except ValueError as e:assert str(e)=='CLOCK_OR_RUN_MISMATCH';note(name)
 else:raise AssertionError('INVALID_MATCH')
wrong=copy.deepcopy(sh)
for e in wrong['events']:
 if e['guid']:e['guid']='00'*16
try:correlate(nh,wrong)
except ValueError as e:assert str(e)=='GUID_MAPPING_UNVERIFIED';note('same_sequence_wrong_client')
else:raise AssertionError('SEQUENCE_ONLY_JOIN')
wrong=copy.deepcopy(nh);dispatch=next(e for e in wrong['events'] if e['kind']=='SEND_END');wrong['events'].append(dict(dispatch))
try:correlate(wrong,sh)
except ValueError as e:assert str(e)=='DUPLICATE_TRANSACTION_KEY';note('duplicated_dispatch_key')
else:raise AssertionError('DUPLICATE_KEY_ACCEPTED')
# Loss of an individual server phase is unknown, not non-arrival or a fabricated latency.
wrong=copy.deepcopy(sh);wrong['events']=[e for e in wrong['events'] if e['kind']!='CALLBACK_END']
partial=correlate(nh,wrong);assert all('server_callback_ns' not in t['latencies'] for t in partial['transactions']);note('missing_phase_remains_unknown')
# Verify actual deterministic fault outcomes, and that wrong values leave the latch closed.
for case in ('delayed','missing','race','wrong_type','wrong_value','set_failure'):
 directory=root/'tests'/(case+(a.fault_suffix if case=='race' and a.fault_suffix else a.suite_suffix));n=read(directory/'native.bin',True);s=read(directory/'server.bin',True);r=correlate(n,s)
 row=next((t for t in r['transactions'] if t['service']==1),r['transactions'][0]);native=json.loads((directory/'native.stdout.txt').read_text().splitlines()[-1]);assert native['ready']==0 and native['startup_failed']>0
 if case=='delayed':assert row['mechanism']=='SERVER_CALLBACK_INTERVAL_EXCEEDS_WAIT_BUDGET' and row['remove_result']==1 and row['late_unmatched']
 if case=='race':assert row['mechanism']=='OBSERVED_PENDING_OWNERSHIP_FUTURE_COMPLETION_RACE' and row['remove_result']==0
 if case=='missing':assert row['timeout'] and not row['late_unmatched'] and not row['server_matched']==False
 if case=='set_failure':assert all(t['service']==2 for t in r['transactions'])
 if case=='wrong_type':assert any(e['kind']=='GUARD' and e['code']==9 for e in n['events'])
 if case=='wrong_value':assert any(e['kind']=='GUARD' and e['code']==11 for e in n['events'])
 note('actual_'+case,mechanism=row['mechanism'])
sink=root/'tests'/('sink_failure'+(a.fault_suffix or a.suite_suffix));native=json.loads((sink/'native.stdout.txt').read_text().splitlines()[-1]);assert native['ready']>0 and native['startup_failed']==0
try:read(sink/'native.bin',True)
except ValueError:note('sink_failure_preserves_actual_guard_ready')
else:raise AssertionError('FALSE_SINK_SUCCESS')
for case in ('legacy','reordered','duplicate'):
 directory=root/'tests'/(case+(a.fault_suffix if case=='race' and a.fault_suffix else a.suite_suffix));n=read(directory/'native.bin',True);s=read(directory/'server.bin',True);r=correlate(n,s)
 if case=='legacy':assert len(r['transactions'])==1 and r['transactions'][0]['client_take_count']==1
 if case=='reordered':
  replies=[e['wire'] for e in s['events'] if e['kind']=='RESPONSE_END'];assert replies[:2]==[2,1]
 if case=='duplicate':assert any(t['response_dispatch_count']==2 for t in r['transactions'])
 note('actual_'+case,transactions=r['total_dispatches'])
for case in ('native_parameter_server','sim_clock','periodic_timeout'):
 directory=root/'tests'/(case+(a.fault_suffix if case=='race' and a.fault_suffix else a.suite_suffix));n=read(directory/'native.bin',case!='native_parameter_server');s=read(directory/'server.bin',case!='native_parameter_server');r=correlate(n,s)
 if case=='native_parameter_server':
  assert r['matched_transactions']>=25 and all(all(k in t['times'] for k in ('CALLBACK_BEGIN','CALLBACK_END','PROMISE_BEFORE','PROMISE_AFTER')) for t in r['transactions'])
 if case=='sim_clock':assert any(e['kind']=='GUARD' and e['code']==13 for e in n['events'])
 if case=='periodic_timeout':
  assert any(t['timeout'] and t['late_unmatched'] for t in r['transactions'])
  assert any(e['kind']=='GUARD' and e['code']==15 for e in n['events'])
  assert sum(e['kind']=='GUARD' and e['code']==13 for e in n['events'])>3
 note('actual_'+case,transactions=r['matched_transactions'])
(out/'results.json').write_text(json.dumps(dict(result='PASS',tests=len(results),cases=results),indent=2)+'\n');print('TOTAL',len(results),'PASS')
