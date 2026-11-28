"""Static closure checks only; never rerun run_identity_query.py or a ROS client."""
import csv
import datetime
import hashlib
import json
from pathlib import Path
import stat
import subprocess

BASE='e460e19be7e4adaffbae11aad1bb3591c8c2fe0a'
OUT=Path('RRM/evidence/F00-SIL-M02-R3')
def git(*args): return subprocess.check_output(['git',*args],text=True).strip()
def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
checks={}
assert git('branch','--show-current')=='ore_proj' and git('rev-parse','HEAD')==BASE
checks['expected_branch_and_starting_commit']='PASS'
protected=json.loads(Path('RRM/evidence/F00-SIL-M01/protected-before.json').read_text())
for name,item in protected.items():
 p=Path(name)
 if 'gitlink' in item: assert git('-C',name,'rev-parse','HEAD')==item['gitlink'],name
 elif 'symlink' in item: assert p.is_symlink() and str(p.readlink())==item['symlink'],name
 else: assert sha(p)==item['sha256'] and stat.S_IMODE(p.stat().st_mode)==item['mode'],name
checks['1871_protected_paths_content_modes_links']='PASS'
for name in git('ls-tree','-r','--name-only',BASE,'RRM').splitlines():
 if name!='RRM/PROJECT_STATUS.md':
  assert Path(name).read_bytes()==subprocess.check_output(['git','show',BASE+':'+name]),name
checks['all_prior_RRM_records_tools_inputs_roadmap_unchanged']='PASS'
u=json.loads((OUT/'untracked-preservation.json').read_text())
assert u==json.loads(Path('RRM/evidence/F00-SIL-M02-R2/M02R2_UNTRACKED_PRESERVATION.json').read_text())
assert len(u)==7
for name,digest in u.items(): assert sha(name)==digest and not git('ls-files','--',name),name
checks['seven_M04B2_files_original_hashes_and_untracked']='PASS'
with Path('RRM/engineering/F00-SIL-M01/F00_SIL_REQUIREMENTS_MATRIX.csv').open(newline='') as f:
 r=csv.DictReader(f); original_fields=r.fieldnames;original=list(r)
with Path('RRM/engineering/F00-SIL-M02-R3/M02R3_REQUIREMENT_ASSESSMENT.csv').open(newline='') as f: assessed=list(csv.DictReader(f))
assert len(original)==len(assessed)==29
for a,b in zip(original,assessed):
 assert a=={k:b[k] for k in original_fields},a['mapping_id']
 assert b['r3_verdict']==('OUT_OF_SCOPE' if a['mapping_id']=='MAP-027' else 'NOT TESTED')
checks['29_original_mapping_fields_exactly_preserved_and_no_PASS_FAIL']='PASS'
record=json.loads((OUT/'workflow-identity.command.json').read_text())
raw=(OUT/'workflow-identity.stdout.txt').read_bytes()
assert record['exit_code']==2 and record['retry_count']==0
assert record['child_reaped'] and record['owned_group_absent'] and not record['signals_to_owned_client_only']
assert record['stop_reason'] is None and record['elapsed_monotonic_s']<record['timeout_s']==10
assert json.loads(raw)=={'message':'Must login first with "login" command','code':1}
for stream in ('stdout','stderr'):
 p=OUT/('workflow-identity.'+stream+'.txt')
 assert sha(p)==record['outputs'][stream]['sha256']
 assert p.stat().st_size==record['outputs'][stream]['bytes']<=record['per_stream_limit_bytes'][stream]
assert not (OUT/'telemetry.jsonl').exists() and not (OUT/'supervisor.json').exists()
checks['single_identity_attempt_bounds_raw_hashes_exit_cleanup_no_observation']='PASS'
for name in ('M02R3_PREFLIGHT_RESULT.md','M02R3_OBSERVATION_RESULT.md','M02R3_REQUIREMENT_ASSESSMENT.csv'):
 assert Path('RRM/engineering/F00-SIL-M02-R3',name).is_file()
assert 'M01-SF01' in Path('RRM/engineering/F00-SIL-M02-R3/M02R3_OBSERVATION_RESULT.md').read_text()
assert 'M02-R3 current result — preflight BLOCKED' in Path('RRM/PROJECT_STATUS.md').read_text()
assert Path('RRM/handoffs/F00_SIL_M02_R3_HANDOFF.md').is_file()
for p in OUT.glob('*.py'):compile(p.read_text(),str(p),'exec')
checks['required_results_status_handoff_SF01_and_syntax']='PASS'
print(json.dumps({'checked_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),
 'starting_commit':BASE,'checks':checks,'protected_paths':len(protected),'original_requirements':29,
 'preflight':'BLOCKED A: actual run identity/access','metadata_CLI_attempts':1,
 'actual_OSMO_run':'UNVERIFIED','ROS_observation_sessions':0,'ROS_telemetry_bytes':0,
 'ROS_observation_duration_s':None,'Docker_commands':0,'SUT_lifecycle_or_control_actions':0,
 'new_F00_software_defects_established':0,'requirement_PASS':0,'requirement_FAIL':0,
 'in_scope_NOT_TESTED':28,'original_OUT_OF_SCOPE':1,'scope':'Static closure only, no further runtime calls'},indent=2))
