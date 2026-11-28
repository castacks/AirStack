#!/usr/bin/env python3
"""Deterministic source-only delivery artifact and retained provenance reconciliation."""
import datetime
import gzip
import hashlib
import io
import json
from pathlib import Path
import sys
import tarfile
import tempfile

ROOT=Path(__file__).resolve().parents[2]
ENG=ROOT/'RRM/engineering/F00-STARTUP-M04B-1';OUT=ROOT/'RRM/evidence/F00-STARTUP-M04B-1'
sys.path.insert(0,str(ENG))
import delivery

def sha(raw):return hashlib.sha256(raw).hexdigest()

files={p.name:p.read_bytes() for p in ENG.glob('*.py')}
files['PD_EXECUTION_RELEASE.example.json']=(ENG/'PD_EXECUTION_RELEASE.example.json').read_bytes()
files['accepted/M04A.patch']=(ROOT/'RRM/engineering/F00-STARTUP-M04A/M04A_REVIEW_CORRECTION.patch').read_bytes()
files['accepted/M04B0_configuration.patch']=(ROOT/'RRM/engineering/F00-STARTUP-M04B-0/M04B0_CONFIGURATION_PROPOSAL.patch').read_bytes()
m04a=json.loads((ROOT/'RRM/evidence/F00-STARTUP-M04A/BUILD_MANIFEST.json').read_text())
assert sha(files['accepted/M04A.patch'])==m04a['review_patch_sha256']
files['accepted/M04A_target_hashes.json']=json.dumps(m04a['patch_targets'],sort_keys=True,indent=2).encode()+b'\n'
index=dict(base_commit='53fb6b5da7b7274b4fac8c84a4ac8236adb06988',files={k:sha(v) for k,v in sorted(files.items())},scope='Source delivery only; no native binaries or images; default execution release false')
files['DELIVERY_INDEX.json']=json.dumps(index,sort_keys=True,indent=2).encode()+b'\n'

def archive():
    raw=io.BytesIO()
    with gzip.GzipFile(fileobj=raw,mode='wb',mtime=0,filename='') as compressed:
        with tarfile.open(fileobj=compressed,mode='w',format=tarfile.USTAR_FORMAT) as tar:
            for name,content in sorted(files.items()):
                item=tarfile.TarInfo(name);item.size=len(content);item.mode=0o644;item.mtime=0;item.uid=item.gid=0
                tar.addfile(item,io.BytesIO(content))
    return raw.getvalue()
a=archive();b=archive();assert a==b
path=OUT/'m04b1-source-delivery.tar.gz';path.write_bytes(a)
with tempfile.TemporaryDirectory(prefix='.delivery-',dir=OUT) as temp:
    dest=Path(temp)/'new';delivery.extract(path,dest)
    assert all((dest/k).read_bytes()==v for k,v in files.items() if k!='DELIVERY_INDEX.json')
# Accepted installed development artifact is reconciled OFFLINE, never deployed SUT reads.
installed=ROOT/'RRM/evidence/F00-STARTUP-M04A/install/interface_bringup'
identities=[]
for target,rel in [('scripts/wait_for_mavros.py','lib/interface_bringup/wait_for_mavros.py'),('launch/interface.launch.py','share/interface_bringup/launch/interface.launch.py'),('package.xml','share/interface_bringup/package.xml')]:
    expected=next(r['implemented_sha256'] for r in m04a['patch_targets'] if r['target'].endswith('/'+target))
    actual=sha((installed/rel).read_bytes());assert actual==expected
    identities.append(dict(installed_development_path=str((installed/rel).relative_to(ROOT)),sha256=actual,accepted_match=True))
record=dict(timestamp_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),artifact=dict(path=str(path.relative_to(ROOT)),sha256=sha(a),bytes=len(a)),
    deterministic_two_builds_identical=True,safe_extract_roundtrip=True,payload_files=len(index['files']),delivery_index=index,
    accepted_development_install=identities,
    cached_image_id=m04a['image_id'],qualifying_container_image=json.loads((OUT/'CONTAINER.json').read_text())[0]['Image'],
    operational_install='Retained M04B-0 source/overlay identity: original ungated interface, not accepted deployed package. No current operational query.',
    native_executable_sha256='5badb2bb1c660e64012d88e09f695181e8ec7132fee91b9bdd9e85a7d34e52ab',
    native_plugin_sha256='5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b',
    native_source_build_attestation='UNVERIFIED; retained loaded-file identities do not prove compiler inputs',
    workflow_id='UNVERIFIED — actual OSMO run record required',submitted_specification_revision='UNVERIFIED — actual OSMO run record required',outer_workspace_image_digest='UNVERIFIED — actual OSMO run record required')
assert record['cached_image_id']==record['qualifying_container_image']
(OUT/'PROVENANCE_AND_DELIVERY.json').write_text(json.dumps(record,indent=2)+'\n');print(json.dumps(record['artifact'],indent=2))
