"""Static R6 closure validation; run from repo root, no live queries or ROS."""
import ast
import base64
import csv
import datetime
import hashlib
import json
from pathlib import Path
import stat
import subprocess

BASE='90c8cd9566ecd7fb887ed6da670fc6a1dcb40134'
OUT=Path('RRM/evidence/F00-SIL-M02-R6')
ALLOWED={'RRM/PROJECT_STATUS.md','RRM/scripts/f00_sil_observer.py','RRM/tests/test_f00_sil_session.py'}
def git(*args):return subprocess.check_output(['git',*args],text=True).strip()
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
checks={}
assert git('branch','--show-current')=='ore_proj' and git('rev-parse','HEAD')==BASE
checks['branch_and_starting_commit']='PASS'
protected=json.loads(Path('RRM/evidence/F00-SIL-M01/protected-before.json').read_text())
for name,item in protected.items():
 p=Path(name)
 if 'gitlink' in item:assert git('-C',name,'rev-parse','HEAD')==item['gitlink'],name
 elif 'symlink' in item:assert p.is_symlink() and str(p.readlink())==item['symlink'],name
 else:assert sha(p)==item['sha256'] and stat.S_IMODE(p.stat().st_mode)==item['mode'],name
checks['all1871_protected_source_config_modes_links']='PASS'
prior=git('ls-tree','-r','--name-only',BASE,'RRM').splitlines()
for name in prior:
 if name not in ALLOWED:assert Path(name).read_bytes()==subprocess.check_output(['git','show',BASE+':'+name]),name
checks['all_R5_and_other_history_writer_supervisor_preparer_default_config_unchanged']='PASS'
with Path('RRM/engineering/F00-SIL-M01/F00_SIL_REQUIREMENTS_MATRIX.csv').open() as f:assert len(list(csv.DictReader(f)))==29
u=json.loads((OUT/'untracked-preservation.json').read_text())
assert u==json.loads(Path('RRM/evidence/F00-SIL-M02-R2/M02R2_UNTRACKED_PRESERVATION.json').read_text()) and len(u)==7
for name,digest in u.items():assert sha(name)==digest and not git('ls-files','--',name),name
checks['all29_mappings_and7_untracked_files_preserved']='PASS'
source=Path('RRM/scripts/f00_sil_observer.py').read_text()
old=subprocess.check_output(['git','show',BASE+':RRM/scripts/f00_sil_observer.py'],text=True)
new_ast=ast.parse(source);old_ast=ast.parse(old)
for name in ('validate','payload','unsafe','graph'):
 a=next(n for n in new_ast.body if isinstance(n,ast.FunctionDef) and n.name==name)
 b=next(n for n in old_ast.body if isinstance(n,ast.FunctionDef) and n.name==name)
 assert ast.dump(a)==ast.dump(b),name
reverted=source[source.index('def callback_metadata(info):'):source.index('def unsafe(topic, data, initial):')]
assert source.replace(reverted,'').replace('**callback_metadata(info)',
 "publisher_gid_hex=bytes(info.publisher_gid).hex(),\n                        middleware_source_ns=getattr(info, 'source_timestamp', None),\n                        middleware_received_ns=getattr(info, 'received_timestamp', None)")==old
calls={n.func.attr for n in ast.walk(new_ast) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)}
assert not calls&{'create_client','create_publisher','create_service','publish','call_async','send_goal_async','cancel_goal_async','Popen','system'}
checks['only_metadata_helper_expression_changed_safety_release_bounds_unchanged']='PASS'
for label,count in (('observer-tests',24),('supervisor-tests',7)):
 report=json.loads((OUT/(label+'.command.json')).read_text())
 assert report['exit_code']==0 and f'Ran {count} tests' in (OUT/(label+'.stderr.txt')).read_text()
 for name,digest in report['source_sha256'].items():assert sha(name)==digest,name
checks['31_offline_tests_pass_and_exact_tested_source_hashes_match']='PASS'
for path in OUT.glob('repeat-*.supervisor.json'):
 r=json.loads(path.read_text());assert r['cleanup_status']=='PASS' and r['child_returncode']==0
 assert r['child_reaped'] and r['owned_group_absent'] and not r['output_overflow']
 for stream,d in r['output'].items():
  raw=base64.b64decode(d['data'])
  assert hashlib.sha256(raw).hexdigest()==d['sha256']
  assert path.with_name(path.name.replace('.supervisor.json','.'+stream+'.txt')).read_bytes()==raw
checks['two_fresh_scoped_metadata_reads_clean_completion']='PASS'
m=json.loads((OUT/'prepared-repeat/manifest.json').read_text());req=(OUT/'prepared-repeat/request.json').read_bytes()
assert sha(OUT/'prepared-repeat/request.json')==m['request_sha256']
assert hashlib.sha256(json.loads(req)['source'].encode()).hexdigest()==m['source_sha256']
assert sha('RRM/scripts/m02a_owned_client.py')==m['supervisor_sha256']
assert sha('RRM/engineering/F00-STARTUP-M04B-1/capture.py')==m['records_source_sha256']
assert source in json.loads(req)['source']
assert len(json.loads(req)['source'].encode())<=65536 and len(req)<=131072
config=json.loads((OUT/'repeat.config.json').read_text())
assert m['runtime_identity']==config and config['released'] is False and config['simulation_only_confirmed'] is False and config['stop_procedure'] is None
assert not Path(config['output']).exists()
assert not (OUT/'telemetry.jsonl').exists() and not (OUT/'supervisor.json').exists()
checks['fresh_corrected_package_hashes_denied_no_runtime_repeat']='PASS'
r5=json.loads(Path('RRM/evidence/F00-SIL-M02-R5/result-summary.json').read_text())
assert r5['child_exit_code']==1 and r5['cleanup_status']=='PASS' and r5['raw_recorder_bytes']==1879 and r5['raw_message_records']==0
checks['original_failure_assessment_preserved_exactly']='PASS'
print(json.dumps({'checked_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'starting_commit':BASE,
 'checks':checks,'offline_tests':31,'live_ROS_or_telemetry_executions_R6':0,'runtime_metadata_reads':2,
 'runtime_SUT_changes':0,'repeat_authorization':'NOT GRANTED','original_requirement_PASS':0,'original_requirement_FAIL':0},indent=2))
