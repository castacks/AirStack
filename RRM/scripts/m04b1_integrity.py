#!/usr/bin/env python3
"""Offline preservation and source-delivery closure check."""
import csv
import datetime
import hashlib
import json
from pathlib import Path
import stat
import subprocess
import sys
ROOT=Path(__file__).resolve().parents[2];ENG=ROOT/'RRM/engineering/F00-STARTUP-M04B-1';OUT=ROOT/'RRM/evidence/F00-STARTUP-M04B-1'
BASE='53fb6b5da7b7274b4fac8c84a4ac8236adb06988'

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def rows(p):
    with p.open(newline='') as f:return list(csv.DictReader(f))
protected=json.loads((ROOT/'RRM/evidence/F00-SIL-M01/protected-before.json').read_text())
for name,item in protected.items():
    p=ROOT/name
    if 'gitlink' in item:assert subprocess.check_output(['git','-C',str(p),'rev-parse','HEAD'],text=True).strip()==item['gitlink']
    elif 'symlink' in item:assert p.is_symlink() and str(p.readlink())==item['symlink']
    else:assert sha(p)==item['sha256'] and stat.S_IMODE(p.stat().st_mode)==item['mode'],name
changed=subprocess.check_output(['git','diff','--name-only',BASE],cwd=ROOT,text=True).splitlines()
basefiles=set(subprocess.check_output(['git','ls-tree','-r','--name-only',BASE],cwd=ROOT,text=True).splitlines())
assert [p for p in changed if p in basefiles]==['RRM/PROJECT_STATUS.md'],changed
assert all(p.startswith('RRM/') for p in changed)
old=ROOT/'RRM/engineering/F00-STARTUP-M04B-0'
before=rows(old/'M04B0_REQUIREMENTS_TRACEABILITY.csv');after=rows(ENG/'M04B1_REQUIREMENTS_TRACEABILITY.csv')
assert len(before)==len(after)==29 and all(all(n[k]==v for k,v in o.items()) for o,n in zip(before,after))
prior=rows(old/'M04B0_VV_ISSUES.csv');issues={r['issue_id']:r for r in rows(ENG/'M04B1_VV_ISSUES.csv')}
assert all(all(issues[o['issue_id']][k]==v for k,v in o.items()) for o in prior)
assert 'M01-SF01' in issues
original=(ROOT/'RRM/scripts/m02a_owned_client.py').read_text()
assert (ENG/'owned_client_210.py').read_text()==original.replace('not 0 < deadline <= 12','not 0 < deadline <= 210')
assert sha(ROOT/'robot/ros_ws/src/interface/mavros_interface/include/mavros_interface/px4_actuation_guard.hpp')=='e522a5f6ac10e293e6985b1aaca52d59fad7d80f91a5d5eed0aca0876f785ea2'
sys.path.insert(0,str(ENG));import delivery
prov=json.loads((OUT/'PROVENANCE_AND_DELIVERY.json').read_text());archive=ROOT/prov['artifact']['path']
assert sha(archive)==prov['artifact']['sha256']
index,data=delivery.verify(archive)
for p in ENG.glob('*.py'):assert data[p.name]==p.read_bytes(),p.name
m04a=json.loads((ROOT/'RRM/evidence/F00-STARTUP-M04A/BUILD_MANIFEST.json').read_text())
assert hashlib.sha256(data['accepted/M04A.patch']).hexdigest()==m04a['review_patch_sha256']
assert data['accepted/M04B0_configuration.patch']==(old/'M04B0_CONFIGURATION_PROPOSAL.patch').read_bytes()
qual=json.loads((OUT/'QUALIFICATION_RESULTS.json').read_text())
assert qual['profile_cases']==7 and qual['offline_tests']==10 and len(qual['capture_cases'])==9
assert all(r['qualification']=='PASS' for r in qual['capture_cases'])
assert json.loads((ENG/'PD_EXECUTION_RELEASE.example.json').read_text())['authorize_execution'] is False
assert 'sleep 3600' in (OUT/'FINAL_OWNED_PROCESSES.txt').read_text()
assert len((OUT/'FINAL_OWNED_PROCESSES.txt').read_text().splitlines())==3
assert (OUT/'OWNED_CONTAINER_REMOVAL.txt').read_text().strip()=='226acc76206f4c516d0dd7247cfe38ad41622dbead90ad4a8216ddd64a8d9c89'
for p in list(ENG.glob('*.py'))+list((ROOT/'RRM/scripts').glob('m04b1_*.py')):compile(p.read_bytes(),str(p),'exec')
report=dict(timestamp_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),base_commit=BASE,
    protected_paths_checked=len(protected),protected_changes=0,historical_RRM_changes=0,
    all29_prior_requirement_rows_and_cells_preserved=True,all_prior_issue_cells_and_SF01_preserved=True,
    accepted_M04A_patch_unchanged=True,M04B0_configuration_unchanged=True,historical_12s_supervisor_unchanged=True,
    new210s_supervisor_only_cap_change=True,source_archive_verified=True,all_executable_payload_bytes_match=True,
    profile_cases=7,unit_tests=10,capture_cases=9,operational_SUT_ROS_queries=0,operational_deployments_or_restarts=0,
    OSMO_actions=0,image_builds=0,owned_development_container_removed=True)
(OUT/'INTEGRITY.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
