#!/usr/bin/env python3
"""Offline proposal/argument trace, exact patch round trip, no ROS execution."""
import datetime
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[2]
ENG=ROOT/'RRM/engineering/F00-STARTUP-M04B-0'
OUT=ROOT/'RRM/evidence/F00-STARTUP-M04B-0'
CORRECTION=ROOT/'RRM/engineering/F00-STARTUP-M04A/M04A_REVIEW_CORRECTION.patch'
config_targets=['osmo/workflows/airstack-live-replan-ore-proj.yaml','stacks/full_default/launch/f00_m04b.launch.xml']
m04a=json.loads((ROOT/'RRM/evidence/F00-STARTUP-M04A/BUILD_MANIFEST.json').read_text())
with tempfile.TemporaryDirectory(prefix='.roundtrip-',dir=OUT) as tmp:
    tmp=Path(tmp)
    for target in [r['target'] for r in m04a['patch_targets']]+config_targets+['RRM/scripts/m02a_owned_client.py']:
        source=ROOT/target;dest=tmp/target
        if source.is_file():
            dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,dest)
    commands=[]
    for patch in [CORRECTION,ENG/'M04B0_CONFIGURATION_PROPOSAL.patch',ENG/'PROPOSED_DIAGNOSTIC_BOUND_EXTENSION.patch']:
        command=['git','apply','--directory='+str(tmp.relative_to(ROOT)),str(patch)]
        result=subprocess.run(command,cwd=ROOT,capture_output=True,text=True,timeout=8)
        commands.append(dict(argv=command,exit_code=result.returncode,stdout=result.stdout,stderr=result.stderr))
        assert result.returncode==0,result.stderr
    for r in m04a['patch_targets']:
        assert hashlib.sha256((tmp/r['target']).read_bytes()).hexdigest()==r['implemented_sha256']
    for target in config_targets:
        assert (tmp/target).read_bytes()==(ENG/'proposal'/target).read_bytes()
    original=(ROOT/'RRM/scripts/m02a_owned_client.py').read_text()
    extended=(tmp/'RRM/scripts/m02a_owned_client.py').read_text()
    assert extended==original.replace('not 0 < deadline <= 12','not 0 < deadline <= 210')
    compile(extended,'proposed-supervisor','exec')
baseline=(ROOT/config_targets[0]).read_text()
expected=baseline.replace('        AUTOLAUNCH: "true"','        AUTOLAUNCH: "false"').replace('        AIRSTACK_BRANCH: "ore_proj"','        AIRSTACK_BRANCH: "ore_proj"\n        AIRSTACK_STACK_ENTRY: "f00_m04b"\n        OSMO_AIRSTACK_UP: "false"\n        AIRSTACK_NO_IMAGE_BUILD: "1"')
assert (ENG/'proposal'/config_targets[0]).read_text()==expected
# Static ancestry proof. The launch runtime implementation is independently identified below;
# this test does not claim a real full-stack launch or qualifier for the new210s bound.
wrapper=ET.parse(ENG/'proposal/stacks/full_default/launch/f00_m04b.launch.xml').getroot()
include=wrapper.find('include')
assert include.attrib['file']=='/root/AirStack/stacks/full_default/launch/stack.launch.xml'
forwarded={a.attrib['name']:a.attrib['value'] for a in include.findall('arg')}
assert forwarded==dict(interface_defer_until_mavros_ready='true',interface_startup_dependency_timeout_s='180.0')
stack=ET.parse(ROOT/'stacks/full_default/launch/stack.launch.xml').getroot()
interface=next(a for a in stack.findall('include') if 'interface_bringup' in a.attrib['file'])
assert not interface.findall('arg')
# Genuine Jazzy Include.execute sets configurations before returning the included description;
# DeclareLaunchArgument executes defaults only when a variable is absent.
ros=Path('/proc/37776/root/opt/ros/jazzy/lib/python3.12/site-packages/launch/actions')
identity=[]
for name,needle in [('include_launch_description.py','return [*set_launch_configuration_actions, launch_description]'),('declare_launch_argument.py','if self.name not in context.launch_configurations:')]:
    p=ros/name;raw=p.read_bytes();assert needle in raw.decode()
    identity.append(dict(path=str(p),sha256=hashlib.sha256(raw).hexdigest(),verified_semantic_line=needle))
# Native/plugin identities are explicitly pinned by process maps; not source-build attestation.
record=dict(timestamp_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),patch_roundtrip_commands=commands,
    exact_m04a_four_file_candidate=True,exact_two_file_configuration_proposal=True,
    proposed_diagnostic_extension_only_one_bound=True,diagnostic_extension_applied=False,
    native_guard_changed=False,static_forwarded_arguments=forwarded,jazzy_launch_semantic_sources=identity,
    validation_scope='PASS offline structural/hash/patch checks only; no ROS execution or full-stack launch;210s diagnostic profile not qualified')
(OUT/'OFFLINE_VALIDATION.json').write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps(record,indent=2))
