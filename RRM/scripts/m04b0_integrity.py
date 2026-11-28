#!/usr/bin/env python3
"""M04B-0 preservation check; writes only new milestone evidence."""
import csv
import datetime
import hashlib
import json
from pathlib import Path
import stat
import subprocess

ROOT=Path(__file__).resolve().parents[2]
ENG=ROOT/'RRM/engineering/F00-STARTUP-M04B-0'
OUT=ROOT/'RRM/evidence/F00-STARTUP-M04B-0'
BASE='897adda5f6d53b77971d3fffd6a6a9d05a811c2a'

def rows(p):
    with p.open(newline='') as f:return list(csv.DictReader(f))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
protected=json.loads((ROOT/'RRM/evidence/F00-SIL-M01/protected-before.json').read_text())
for name,item in protected.items():
    p=ROOT/name
    if 'gitlink' in item:
        assert subprocess.check_output(['git','-C',str(p),'rev-parse','HEAD'],text=True).strip()==item['gitlink'],name
    elif 'symlink' in item:assert p.is_symlink() and str(p.readlink())==item['symlink'],name
    else:assert sha(p)==item['sha256'] and stat.S_IMODE(p.stat().st_mode)==item['mode'],name
changed=subprocess.check_output(['git','diff','--name-only',BASE],cwd=ROOT,text=True).splitlines()
basefiles=set(subprocess.check_output(['git','ls-tree','-r','--name-only',BASE],cwd=ROOT,text=True).splitlines())
assert [p for p in changed if p in basefiles]==['RRM/PROJECT_STATUS.md'],changed
assert all(p.startswith('RRM/') for p in changed)
old=ROOT/'RRM/engineering/F00-STARTUP-M04A'
before=rows(old/'M04A_REQUIREMENTS_TRACEABILITY.csv');after=rows(ENG/'M04B0_REQUIREMENTS_TRACEABILITY.csv')
assert len(before)==len(after)==29
assert all(all(n[k]==v for k,v in o.items()) for o,n in zip(before,after))
prior=rows(old/'M04A_VV_ISSUES.csv');issues={r['issue_id']:r for r in rows(ENG/'M04B0_VV_ISSUES.csv')}
assert all(all(issues[o['issue_id']][k]==v for k,v in o.items()) for o in prior)
assert 'M01-SF01' in issues
manifest=json.loads((OUT/'DEPLOYMENT_MANIFEST.json').read_text())
for key in ['accepted_source_patch','configuration_patch','qualified_supervisor','unapproved_diagnostic_bound_extension']:
    item=manifest[key];assert sha(ROOT/item['path'])==item['sha256']
m04a=json.loads((ROOT/'RRM/evidence/F00-STARTUP-M04A/BUILD_MANIFEST.json').read_text())
assert manifest['accepted_source_patch']['sha256']==m04a['review_patch_sha256']
commands=json.loads((OUT/'PASSIVE_COMMANDS.json').read_text())
assert len(commands)==6 and all(c['exit_code']==0 for c in commands)
assert all(c['argv'][0]=='docker' and c['argv'][1] in ('inspect','info','image','top') for c in commands)
assert 'not 0 < deadline <= 12' in (ROOT/'RRM/scripts/m02a_owned_client.py').read_text()
guard=ROOT/'robot/ros_ws/src/interface/mavros_interface/include/mavros_interface/px4_actuation_guard.hpp'
assert sha(guard)=='e522a5f6ac10e293e6985b1aaca52d59fad7d80f91a5d5eed0aca0876f785ea2'
assert '40.212123920' in (ROOT/'RRM/evidence/M00-C/startup-source-records.json').read_text()
record=dict(timestamp_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),base_commit=BASE,
    protected_paths_checked=len(protected),protected_changes=0,historical_RRM_changes=0,
    prior_requirement_rows=29,all_prior_requirement_cells_preserved=True,all_prior_issue_cells_preserved=True,
    M01_SF01_preserved=True,accepted_M04A_source_patch_unchanged=True,qualified_supervisor_unchanged=True,
    native_guard_sha256=sha(guard),passive_commands=6,all_passive_commands_exit_zero=True,
    ROS_queries=0,OSMO_actions=0,deployment_actions=0,image_builds=0,container_starts_or_restarts=0,
    offline_validation='Exact patch roundtrip/hash/XML/source-semantic checks; no new ROS/full-stack/native runtime validation')
(OUT/'INTEGRITY.json').write_text(json.dumps(record,indent=2)+'\n');print(json.dumps(record,indent=2))
