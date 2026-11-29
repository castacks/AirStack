"""Static R8 closure; no network, installed runtime execution or live queries."""
import ast
import csv
import datetime
import hashlib
import json
from pathlib import Path
import stat
import subprocess

BASE='b18791b9ad942093979269b34bcf7d0a35cf2bcc'
OUT=Path('RRM/evidence/F00-SIL-M02-R8')
ALLOWED={'RRM/PROJECT_STATUS.md','RRM/scripts/f00_sil_observer.py','RRM/tests/test_f00_sil_session.py'}
def git(*a):return subprocess.check_output(['git',*a],text=True).strip()
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
checks={}
assert git('branch','--show-current')=='ore_proj' and git('rev-parse','HEAD')==BASE
protected=json.loads(Path('RRM/evidence/F00-SIL-M01/protected-before.json').read_text())
for name,item in protected.items():
 p=Path(name)
 if 'gitlink' in item:assert git('-C',name,'rev-parse','HEAD')==item['gitlink'],name
 elif 'symlink' in item:assert p.is_symlink() and str(p.readlink())==item['symlink'],name
 else:assert sha(p)==item['sha256'] and stat.S_IMODE(p.stat().st_mode)==item['mode'],name
checks['baseline_branch_and1871_protected_files']='PASS'
for name in git('ls-tree','-r','--name-only',BASE,'RRM').splitlines():
 if name not in ALLOWED:assert Path(name).read_bytes()==subprocess.check_output(['git','show',BASE+':'+name]),name
checks['all_R5_R7_other_history_supervisor_preparer_default_unchanged']='PASS'
with Path('RRM/engineering/F00-SIL-M01/F00_SIL_REQUIREMENTS_MATRIX.csv').open() as f:assert len(list(csv.DictReader(f)))==29
u=json.loads((OUT/'untracked-preservation.json').read_text())
assert u==json.loads(Path('RRM/evidence/F00-SIL-M02-R2/M02R2_UNTRACKED_PRESERVATION.json').read_text()) and len(u)==7
for name,d in u.items():assert sha(name)==d and not git('ls-files','--',name)
checks['29_original_mappings_and7_untracked_files_preserved']='PASS'
new=Path('RRM/scripts/f00_sil_observer.py').read_text()
old=subprocess.check_output(['git','show',BASE+':RRM/scripts/f00_sil_observer.py'],text=True)
a=ast.parse(new);b=ast.parse(old)
assert [ast.dump(n) for n in a.body if not isinstance(n,ast.FunctionDef) or n.name!='callback_metadata']==[ast.dump(n) for n in b.body if not isinstance(n,ast.FunctionDef) or n.name!='callback_metadata']
calls={n.func.attr for n in ast.walk(a) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)}
assert not calls & {'create_client','create_publisher','create_service','publish','call_async','send_goal_async','cancel_goal_async','Popen','system'}
checks['only_optional_metadata_helper_changed_payload_safety_release_cleanup_intact']='PASS'
counts={'observer-tests':27,'supervisor-tests':7,'installed-contract-tests':1}
for label,count in counts.items():
 r=json.loads((OUT/(label+'.command.json')).read_text())
 assert r['exit_code']==0 and f'Ran {count} test' in (OUT/(label+'.stderr.txt')).read_text()
 for name,d in r['source_sha256'].items():assert sha(name)==d,name
checks['35_offline_tests_exact_source_hashes']='PASS'
contract=json.loads((OUT/'callback-contract.json').read_text())
assert contract['official_binding']['dictionary_fields']==['source_timestamp','received_timestamp','publication_sequence_number','reception_sequence_number']
assert contract['official_binding']['publisher_gid_in_return_dictionary'] is False
provenance=json.loads((OUT/'installed-source-provenance.json').read_text())
source_tree=ast.parse((OUT/'installed_executor_take_subscription.py').read_text())
installed=ast.parse(Path(provenance['path']).read_text())
extracted=next(n for n in source_tree.body if isinstance(n,ast.FunctionDef))
original=next(n for n in ast.walk(installed) if isinstance(n,ast.FunctionDef) and n.name=='_take_subscription')
assert ast.dump(extracted)==ast.dump(original)
checks['installed_executor_extract_exact_contract_provenance_explicit']='PASS'
m=json.loads((OUT/'prepared-repeat/manifest.json').read_text())
req=json.loads((OUT/'prepared-repeat/request.json').read_text())
assert sha(OUT/'prepared-repeat/request.json')==m['request_sha256']
assert hashlib.sha256(req['source'].encode()).hexdigest()==m['source_sha256']
assert new in req['source'] and len(req['source'].encode())<=65536
assert (OUT/'prepared-repeat/request.json').stat().st_size<=131072
c=json.loads((OUT/'repeat.config.json').read_text())
assert c==m['runtime_identity'] and c['released'] is False and c['simulation_only_confirmed'] is False and c['stop_procedure'] is None
assert not Path(c['output']).exists() and not (OUT/'telemetry.jsonl').exists()
checks['fresh_corrected_package_hashes_denied_no_live_repeat']='PASS'
print(json.dumps({'checked_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'starting_commit':BASE,'checks':checks,
 'tests':35,'live_ROS_observations_R8':0,'requirement_PASS':0,'requirement_FAIL':0,
 'repeat_readiness':'READY FOR SEPARATE PD RELEASE REVIEW; not executed or authorized'},indent=2))
