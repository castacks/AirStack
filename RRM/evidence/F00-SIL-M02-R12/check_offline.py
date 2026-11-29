"""Static R12 closure: no live ROS queries/observation or SUT access."""
import ast
import csv
import datetime
import hashlib
import json
from pathlib import Path
import stat
import subprocess
BASE='0975a144cc514826afed0b4ea7feca8fc8583f09'
OUT=Path('RRM/evidence/F00-SIL-M02-R12')
ALLOWED={'RRM/PROJECT_STATUS.md','RRM/scripts/f00_sil_observer.py','RRM/scripts/f00_sil_session.py','RRM/tests/test_f00_sil_session.py'}
def git(*a):return subprocess.check_output(['git',*a],text=True).strip()
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
checks={}
assert git('rev-parse','HEAD')==BASE and git('branch','--show-current')=='ore_proj'
protected=json.loads(Path('RRM/evidence/F00-SIL-M01/protected-before.json').read_text())
for name,r in protected.items():
 p=Path(name)
 if 'gitlink' in r:assert git('-C',name,'rev-parse','HEAD')==r['gitlink']
 elif 'symlink' in r:assert p.is_symlink() and str(p.readlink())==r['symlink']
 else:assert sha(p)==r['sha256'] and stat.S_IMODE(p.stat().st_mode)==r['mode'],name
checks['baseline_branch1871_protected_paths']='PASS'
for name in git('ls-tree','-r','--name-only',BASE,'RRM').splitlines():
 if name not in ALLOWED:assert Path(name).read_bytes()==subprocess.check_output(['git','show',BASE+':'+name]),name
checks['R5_R7_R9_R11_and_other_history_writer_supervisor_defaults_unchanged']='PASS'
with Path('RRM/engineering/F00-SIL-M01/F00_SIL_REQUIREMENTS_MATRIX.csv').open() as f:assert len(list(csv.DictReader(f)))==29
u=json.loads((OUT/'untracked-preservation.json').read_text())
assert u==json.loads(Path('RRM/evidence/F00-SIL-M02-R2/M02R2_UNTRACKED_PRESERVATION.json').read_text()) and len(u)==7
for name,d in u.items():assert sha(name)==d and not git('ls-files','--',name)
checks['29_original_mappings_and7_untracked_preserved']='PASS'
source=Path('RRM/scripts/f00_sil_observer.py').read_text();new=ast.parse(source)
old=ast.parse(subprocess.check_output(['git','show',BASE+':RRM/scripts/f00_sil_observer.py'],text=True))
for name in ('validate','payload','callback_metadata','unsafe','graph_identity'):
 a=next(n for n in new.body if isinstance(n,ast.FunctionDef) and n.name==name)
 b=next(n for n in old.body if isinstance(n,ast.FunctionDef) and n.name==name)
 assert ast.dump(a)==ast.dump(b),name
new_callback=next(n for n in ast.walk(new) if isinstance(n,ast.FunctionDef) and n.name=='callback')
old_callback=next(n for n in ast.walk(old) if isinstance(n,ast.FunctionDef) and n.name=='callback')
assert ast.dump(new_callback)==ast.dump(old_callback)
calls={n.func.attr for n in ast.walk(new) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)}
assert not calls & {'create_client','create_publisher','create_service','publish','call_async','send_goal_async','cancel_goal_async','Popen','system'}
checks['telemetry_callback_safety_metadata_payload_release_AST_unchanged_no_control_APIs']='PASS'
for label,count in [('race-tests',11),('graph-tests',12),('observer-tests',27),('supervisor-tests',7),('callback-contract-tests',1)]:
 r=json.loads((OUT/(label+'.command.json')).read_text())
 assert r['exit_code']==0 and f'Ran {count} test' in (OUT/(label+'.stderr.txt')).read_text()
 for name,d in r['source_sha256'].items():assert sha(name)==d,name
checks['58_offline_tests_exact_tested_source_hashes']='PASS'
contract=json.loads((OUT/'installed-api-contract.json').read_text())
assert contract['exception_alias']=='rclpy.node.NodeNameNonExistentError = _rclpy.NodeNameNonExistentError'
# Retained installed-source hash is provenance, not a live API exercise.
assert len(contract['sha256'])==64
checks['exact_installed_Jazzy_exception_alias_provenance']='PASS'
m=json.loads((OUT/'prepared-repeat/manifest.json').read_text());req=json.loads((OUT/'prepared-repeat/request.json').read_text())
assert hashlib.sha256(req['source'].encode()).hexdigest()==m['source_sha256']
assert sha(OUT/'prepared-repeat/request.json')==m['request_sha256']
assert source in req['source'] and len(req['source'].encode())<=65536 and (OUT/'prepared-repeat/request.json').stat().st_size<=131072
assert sha('RRM/scripts/m02a_owned_client.py')==m['supervisor_sha256']
assert sha('RRM/engineering/F00-STARTUP-M04B-1/capture.py')==m['records_source_sha256']
c=json.loads((OUT/'repeat.config.json').read_text());assert c==m['runtime_identity']
assert c['released'] is False and c['simulation_only_confirmed'] is False and c['stop_procedure'] is None
assert not Path(c['output']).exists() and not (OUT/'telemetry.jsonl').exists() and not (OUT/'supervisor.json').exists()
checks['fresh_corrected_denied_package_bounds_hashes_no_live_repeat']='PASS'
for p in OUT.glob('*.py'):compile(p.read_text(),str(p),'exec')
print(json.dumps({'checked_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'baseline':BASE,'checks':checks,
 'offline_tests':58,'live_ROS_observations_R12':0,'SUT_changes':0,'original_requirement_PASS':0,'original_requirement_FAIL':0,
 'readiness':'READY FOR SEPARATE PD RELEASE REVIEW; no observation authorized/executed'},indent=2))
