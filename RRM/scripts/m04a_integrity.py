#!/usr/bin/env python3
"""Read-only integrity/traceability checks for M04A before sealing/commit."""
import ast
import csv
import datetime
import hashlib
import json
from pathlib import Path
import stat
import subprocess

ROOT = Path(__file__).resolve().parents[2]
BASE = '243ba67f1a481c676010b6beaee35d49b40ae54b'
ENG = ROOT/'RRM/engineering/F00-STARTUP-M04A'
EVID = ROOT/'RRM/evidence/F00-STARTUP-M04A'
DEV = ENG/'development'
REL = Path('robot/ros_ws/src/interface/interface_bringup')


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def rows(p):
    with p.open(newline='') as f:
        return list(csv.DictReader(f))


protected = json.loads((ROOT/'RRM/evidence/F00-SIL-M01/protected-before.json').read_text())
failures = []
for path, expected in protected.items():
    p = ROOT/path
    if 'gitlink' in expected:
        actual = subprocess.check_output(['git','-C',str(p),'rev-parse','HEAD'],text=True).strip()
        okay = actual == expected['gitlink']
    elif 'symlink' in expected:
        okay = p.is_symlink() and str(p.readlink()) == expected['symlink']
    else:
        okay = p.is_file() and sha(p) == expected['sha256'] and stat.S_IMODE(p.stat().st_mode) == expected['mode']
    if not okay:
        failures.append(path)
assert not failures, failures
changed = subprocess.check_output(['git','diff','--name-only',BASE], cwd=ROOT,text=True).splitlines()
base_files = set(subprocess.check_output(['git','ls-tree','-r','--name-only',BASE], cwd=ROOT, text=True).splitlines())
assert [p for p in changed if p in base_files] == ['RRM/PROJECT_STATUS.md'], changed
assert all(p.startswith('RRM/') for p in changed), changed
old = ROOT/'RRM/engineering/F00-STARTUP-M03'
original, new = rows(old/'M03_REQUIREMENTS_TRACEABILITY.csv'), rows(ENG/'M04A_REQUIREMENTS_TRACEABILITY.csv')
assert len(original) == len(new) == 29
assert all(all(n[k] == v for k,v in o.items()) for o,n in zip(original,new))
previous_issues, issues = rows(old/'M03_VV_ISSUES.csv'), rows(ENG/'M04A_VV_ISSUES.csv')
by_id = {r['issue_id']:r for r in issues}
assert all(all(by_id[o['issue_id']][k] == v for k,v in o.items()) for o in previous_issues)
assert 'M01-SF01' in by_id
manifest = json.loads((EVID/'BUILD_MANIFEST.json').read_text())
assert all(sha(DEV/r['target']) == r['implemented_sha256'] for r in manifest['patch_targets'])
assert all((sha(ROOT/r['target']) if (ROOT/r['target']).is_file() else None) == r['base_sha256'] for r in manifest['patch_targets'])
files = {str(p.relative_to(DEV/REL)) for p in (DEV/REL).rglob('*') if p.is_file() and '__pycache__' not in p.parts}
basefiles = {str(p.relative_to(ROOT/REL)) for p in (ROOT/REL).rglob('*') if p.is_file() and '__pycache__' not in p.parts}
assert files == basefiles | {'scripts/wait_for_mavros.py'}
actual_changed = {str(REL/f) for f in files if not (ROOT/REL/f).exists() or sha(DEV/REL/f) != sha(ROOT/REL/f)}
assert actual_changed == {r['target'] for r in manifest['patch_targets']}
helper = DEV/REL/'scripts/wait_for_mavros.py'
tree = ast.parse(helper.read_text())
calls = sorted({n.func.attr if isinstance(n.func,ast.Attribute) else n.func.id if isinstance(n.func,ast.Name) else '' for n in ast.walk(tree) if isinstance(n,ast.Call)})
assert not set(calls) & {'create_publisher','create_client','create_service','publish','send_goal_async','call_async','get_clock','system','reset'}
guard = ROOT/'robot/ros_ws/src/interface/mavros_interface/include/mavros_interface/px4_actuation_guard.hpp'
assert sha(guard) == 'e522a5f6ac10e293e6985b1aaca52d59fad7d80f91a5d5eed0aca0876f785ea2'
summary = json.loads((EVID/'ROS_FIXTURE_SUMMARY.json').read_text())
assert len(summary)==11 and all(r['exit_code']==0 for r in summary)
for item in summary:
    record = json.loads((EVID/('fixture-'+item['case']+'.log')).read_text().splitlines()[-1])
    assert record['counters']['service_calls'] == 0 and record['thread_joined']
    expected = item['case'] in ['normal','delayed']
    assert record['gate_exits'] == ([0] if expected else [2])
    assert record['sentinel_starts'] == int(expected)
record = dict(timestamp_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
    base_commit=BASE, protected_files_checked=len(protected), protected_changes=failures,
    changed_paths_relative_base=changed, historical_RRM_unchanged=True,
    original_requirement_rows_preserved=29, all_prior_requirement_cells_preserved=True,
    all_prior_issue_cells_preserved=True, M01_SF01_preserved=True,
    exact_four_modified_package_targets=sorted(actual_changed),
    native_guard_sha256=sha(guard), helper_call_names=calls,
    fixture_cases=11, zero_fixture_service_requests=True, final_manifest_targets_match=True)
(EVID/'INTEGRITY.json').write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps(record,indent=2))
