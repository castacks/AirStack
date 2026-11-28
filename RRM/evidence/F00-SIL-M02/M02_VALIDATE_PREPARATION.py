"""Offline evidence/procedure validation; never executes a runtime observer.

Writes a new validation result exclusively; does not overwrite sealed results.
"""
import ast
import builtins
import csv
import datetime
import hashlib
import json
from pathlib import Path
import re
import stat
import subprocess

ROOT=Path(__file__).resolve().parents[3]
ENG=ROOT/'RRM/engineering/F00-SIL-M02'
OUT=ROOT/'RRM/evidence/F00-SIL-M02'
BASE='65e10542f58ce69d74be6be85023e7733ec0175f'
checks={}

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
assert subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()==BASE
assert subprocess.check_output(['git','branch','--show-current'],cwd=ROOT,text=True).strip()=='ore_proj'
assert subprocess.check_output(['git','remote','get-url','origin'],cwd=ROOT,text=True).strip()=='https://github.com/castacks/AirStack.git'
checks['repository_expected_HEAD_and_branch']='PASS'
required=['M02_WORKTREE_DISPOSITION.md','M02_SUT_CONFIGURATION.md','M02_EXECUTION_ARCHITECTURE.md','M02_INITIAL_TEST_PROCEDURES.md','M02_EXECUTION_AUTHORIZATION_REQUEST.md']
assert all((ENG/p).is_file() for p in required)
proc=(ENG/'M02_INITIAL_TEST_PROCEDURES.md').read_text()
for i in range(1,7):assert f'## SIL-0{i} ' in proc
assert 'SIL-04 — Grounded' in proc and 'SIL-05 — Controlled 5m AUT17' in proc and 'SIL-06 — AUT16' in proc
checks['required_documents_and_new_test_number_crosswalk']='PASS'
with (ROOT/'RRM/engineering/F00-SIL-M01/F00_SIL_REQUIREMENTS_MATRIX.csv').open(newline='') as file:rows=list(csv.DictReader(file))
assert len(rows)==29
for row in rows:
    assert row['mapping_id']+' / '+row['requirement_id'] in proc
    criterion=row['quantitative_acceptance_criterion'].replace('\\|','|').replace('|','\\|').replace('\n',' ')
    assert criterion in proc,row['mapping_id']
assert 'M01-SF01' in proc and 'ON_GROUND' in proc and 'armed=false' in proc
checks['all29_mapping_IDs_original_criteria_and_SF01']='PASS'
request=json.loads((OUT/'M02_OBSERVATION_REQUESTS.json').read_text())
assert request['supervisor_sha256']==sha(ROOT/request['supervisor_path'])
for key,obj in request['requests'].items():
    compile(obj['source'],key,'exec');assert 0<obj['deadline_s']<=12 and len(obj['source'].encode())<=65536
    assert hashlib.sha256(obj['source'].encode()).hexdigest()==request['request_source_sha256'][key]
    assert len(json.dumps(obj).encode())<=131072
for name in ('capture.py','record_ros.py'):
    source=(ROOT/'RRM/engineering/F00-STARTUP-M04B-1'/name).read_text()
    assert repr(source) in request['requests']['capture']['source']
graph=request['requests']['interface_graph']['source'];sensor=request['sensor_header_template']['source']
for label,source in [('graph',graph),('sensor',sensor),('retained_recorder',(ROOT/'RRM/engineering/F00-STARTUP-M04B-1/record_ros.py').read_text())]:
    tree=ast.parse(source);compile(source,label,'exec')
    calls={n.func.attr for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)}
    assert not calls & {'create_client','create_publisher','create_service','publish','call_async','send_goal_async','cancel_goal_async','Popen','system'},label
# Deliberately unbound sensor template must refuse before importing ROS.
imports=[];orig_import=builtins.__import__
def track(name,*args,**kwargs):
    imports.append(name)
    assert not name.startswith('rclpy'),'Unexpected ROS import during default-refusal test'
    return orig_import(name,*args,**kwargs)
try:exec(compile(sensor,'sensor-default-offline','exec'),{'__builtins__':dict(vars(builtins),__import__=track)})
except RuntimeError as error:assert str(error)=='REVIEWED_SENSOR_TOPICS_REQUIRED'
else:raise AssertionError('unbound sensor did not refuse')
checks['request_source_bounds_hashes_syntax_readonly_and_default_refusal']='PASS'
# API source inspected passively, no ROS imports.
api_root=Path('/proc/37776/root/opt/ros/jazzy/lib/python3.12/site-packages/rclpy')
a=ast.parse((api_root/'action/graph.py').read_bytes());assert any(isinstance(n,ast.FunctionDef) and n.name=='get_action_names_and_types' for n in ast.walk(a))
a=ast.parse((api_root/'node.py').read_bytes());methods={n.name for n in ast.walk(a) if isinstance(n,ast.FunctionDef)}
assert {'get_publishers_info_by_topic','get_service_names_and_types','get_topic_names_and_types'}<=methods
checks['graph_API_exists_in_inspected_Jazzy_source_not_runtime_execution']='PASS'
ident=json.loads((OUT/'M02_IDENTITIES.json').read_text());assert len(ident['commands'])==7
assert all(c['exit_code']==0 and c['timeout_s']==8 for c in ident['commands'])
assert all(c['argv'][0]=='docker' and c['argv'][1] in ('inspect','info','image','top') for c in ident['commands'])
for c in ident['commands']:
    label=c['label'];suffix='.txt' if label=='isaac-processes' else '.json'
    assert sha(OUT/(label+'.stdout'+suffix))==c['stdout_sha256']
    assert sha(OUT/(label+'.stderr.txt'))==c['stderr_sha256']
assert ident['workflow_id'].startswith('UNVERIFIED') and ident['vehicle_state'].startswith('NOT OBSERVED')
for item in ident['source_files']:
    assert sha(ROOT/item['path'] if not Path(item['path']).is_absolute() else item['path'])==item['sha256']
checks['passive_command_types_bounds_exits_raw_hashes_and_source_identity']='PASS'
# Old seven untracked files are inspected, hashed and preserved, never staged/adopted.
text=(ENG/'M02_WORKTREE_DISPOSITION.md').read_text()
old_files={str(p.relative_to(ROOT)):p for folder in ['RRM/engineering/F00-STARTUP-M04B-2','RRM/evidence/F00-STARTUP-M04B-2'] for p in (ROOT/folder).rglob('*') if p.is_file()}
assert len(old_files)==7
for name,p in old_files.items():
    assert name in text and sha(p) in text
    assert not subprocess.check_output(['git','ls-files','--',name],cwd=ROOT,text=True).strip()
checks['seven_M04B2_files_original_bytes_untracked']='PASS'
protected=json.loads((ROOT/'RRM/evidence/F00-SIL-M01/protected-before.json').read_text())
for name,item in protected.items():
    p=ROOT/name
    if 'gitlink' in item:assert subprocess.check_output(['git','-C',str(p),'rev-parse','HEAD'],text=True).strip()==item['gitlink']
    elif 'symlink' in item:assert p.is_symlink() and str(p.readlink())==item['symlink']
    else:assert sha(p)==item['sha256'] and stat.S_IMODE(p.stat().st_mode)==item['mode'],name
assert subprocess.check_output(['git','diff','--name-only',BASE],cwd=ROOT,text=True).splitlines()==['RRM/PROJECT_STATUS.md']
assert (ROOT/'RRM/ROADMAP_MANDATE.md').read_bytes()==subprocess.check_output(['git','show',BASE+':RRM/ROADMAP_MANDATE.md'],cwd=ROOT)
checks['1871_protected_and_all_prior_tracked_evidence_unchanged_roadmap_unchanged']='PASS'
tests=json.loads((OUT/'M02_OFFLINE_TESTS.json').read_text());assert tests['exit_code']==0
assert 'Ran 32 tests' in (OUT/'M02_OFFLINE_TESTS.stderr.txt').read_text()
checks['existing_32_pure_offline_tests']='PASS'
report=dict(timestamp_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),source_revision=BASE,checks=checks,
    protected_paths=len(protected),original_requirement_rows=29,offline_tests=32,passive_commands=7,
    live_ROS_observers_executed=0,container_execs=0,runtime_starts_stops_modifications=0,
    original_requirement_acceptance_passes=0,SIL_runtime_verdicts={f'F00-M02-SIL-{i:02}':'NOT TESTED' for i in range(1,7)},
    first_session_execution_entry='BLOCKED — specific PD identity/stop/containment/authority/physical-exclusion and release inputs',
    qualification='Preparation/offline evidence only; no system/historical equivalence/zero-loss/flight qualification')
with (OUT/'M02_OFFLINE_VALIDATION.json').open('x') as file:json.dump(report,file,indent=2);file.write('\n')
print(json.dumps(report,indent=2))
