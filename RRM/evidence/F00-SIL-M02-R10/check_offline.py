"""Static R10 closure validation only; no graph/telemetry runtime calls."""
import ast
import base64
import csv
import datetime
import hashlib
import json
from pathlib import Path
import stat
import subprocess
BASE='a8fc84db15a0d9c60726d96c765b73567995b460'
OUT=Path('RRM/evidence/F00-SIL-M02-R10')
ALLOWED={'RRM/PROJECT_STATUS.md','RRM/scripts/f00_sil_observer.py','RRM/scripts/f00_sil_session.py'}
def git(*a):return subprocess.check_output(['git',*a],text=True).strip()
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
checks={};assert git('rev-parse','HEAD')==BASE and git('branch','--show-current')=='ore_proj'
protected=json.loads(Path('RRM/evidence/F00-SIL-M01/protected-before.json').read_text())
for name,r in protected.items():
 p=Path(name)
 if 'gitlink' in r:assert git('-C',name,'rev-parse','HEAD')==r['gitlink']
 elif 'symlink' in r:assert p.is_symlink() and str(p.readlink())==r['symlink']
 else:assert sha(p)==r['sha256'] and stat.S_IMODE(p.stat().st_mode)==r['mode'],name
checks['baseline_branch_and1871_protected_paths']='PASS'
for name in git('ls-tree','-r','--name-only',BASE,'RRM').splitlines():
 if name not in ALLOWED:assert Path(name).read_bytes()==subprocess.check_output(['git','show',BASE+':'+name]),name
checks['R9_raw_other_history_tests_supervisor_writer_defaults_unchanged']='PASS'
with Path('RRM/engineering/F00-SIL-M01/F00_SIL_REQUIREMENTS_MATRIX.csv').open() as f:assert len(list(csv.DictReader(f)))==29
u=json.loads((OUT/'untracked-preservation.json').read_text())
assert u==json.loads(Path('RRM/evidence/F00-SIL-M02-R2/M02R2_UNTRACKED_PRESERVATION.json').read_text()) and len(u)==7
for name,d in u.items():assert sha(name)==d and not git('ls-files','--',name)
checks['all29_mappings_and7_untracked_files_preserved']='PASS'
new=Path('RRM/scripts/f00_sil_observer.py').read_text();a=ast.parse(new)
old=ast.parse(subprocess.check_output(['git','show',BASE+':RRM/scripts/f00_sil_observer.py'],text=True))
for name in ('validate','payload','callback_metadata','unsafe','observe'):
 x=next(n for n in a.body if isinstance(n,ast.FunctionDef) and n.name==name)
 y=next(n for n in old.body if isinstance(n,ast.FunctionDef) and n.name==name)
 assert ast.dump(x)==ast.dump(y),name
checks['existing_callback_payload_safety_capture_release_cleanup_AST_unchanged']='PASS'
for label,count in [('graph-tests',12),('observer-tests',27),('supervisor-tests',7),('callback-contract-tests',1)]:
 r=json.loads((OUT/(label+'.command.json')).read_text())
 assert r['exit_code']==0 and f'Ran {count} test' in (OUT/(label+'.stderr.txt')).read_text()
 for name,d in r['source_sha256'].items():assert sha(name)==d,name
checks['47_offline_tests_exact_tested_source_hashes']='PASS'
r=json.loads((OUT/'endpoints.supervisor.json').read_text())
assert r['child_returncode']==0 and r['cleanup_status']=='PASS' and r['child_reaped'] and r['owned_group_absent']
assert not r['output_overflow'] and not r['signals_to_owned_group_only']
for stream,d in r['output'].items():assert base64.b64decode(d['data'])==(OUT/('endpoints.'+stream+'.txt')).read_bytes()
rows=json.loads((OUT/'endpoints.stdout.txt').read_text())['endpoints']
bad=[e for e in rows if not e['node_namespace'].startswith('/')]
assert len(bad)==2 and {(e['node_name'],e['node_namespace']) for e in bad}=={('_CREATED_BY_BARE_DDS_APP_','_CREATED_BY_BARE_DDS_APP_')}
checks['one_endpoint_only_probe_exact_current_pair_recorded_clean_termination']='PASS'
r9=json.loads(Path('RRM/evidence/F00-SIL-M02-R9/result-summary.json').read_text())
assert r9['message_records']==26 and r9['recorder_bytes']==16964 and r9['readiness_observed'] is False and r9['guard_status_observed']=='STARTUP_DEADLINE'
checks['R9_measurements_preserved_without_acceptance_upgrade']='PASS'
m=json.loads((OUT/'prepared-repeat/manifest.json').read_text());req=json.loads((OUT/'prepared-repeat/request.json').read_text())
assert sha(OUT/'prepared-repeat/request.json')==m['request_sha256']
assert hashlib.sha256(req['source'].encode()).hexdigest()==m['source_sha256'] and new in req['source']
assert len(req['source'].encode())<=65536 and (OUT/'prepared-repeat/request.json').stat().st_size<=131072
c=json.loads((OUT/'repeat.config.json').read_text());assert c==m['runtime_identity']
assert c['released'] is False and c['simulation_only_confirmed'] is False and c['stop_procedure'] is None
assert not Path(c['output']).exists() and not (OUT/'telemetry.jsonl').exists()
checks['fresh_corrected_package_denied_no_telemetry_repeat']='PASS'
print(json.dumps({'checked_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'baseline':BASE,'checks':checks,
 'offline_tests':47,'endpoint_only_diagnostics':1,'telemetry_observations_R10':0,'original_requirement_PASS':0,'original_requirement_FAIL':0,
 'repeat_status':'READY FOR SEPARATE PD RELEASE REVIEW; not authorized/executed'},indent=2))
