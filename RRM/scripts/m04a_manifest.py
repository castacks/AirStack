#!/usr/bin/env python3
"""Seal candidate identity/build inventory; verify exact review-patch round trip."""
import datetime
import difflib
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
ENG = ROOT/'RRM/engineering/F00-STARTUP-M04A'
EVID = ROOT/'RRM/evidence/F00-STARTUP-M04A'
DEV = ENG/'development'
REL = Path('robot/ros_ws/src/interface/interface_bringup')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def inventory(root):
    return [dict(path=str(p.relative_to(root)), sha256=sha(p), bytes=p.stat().st_size,
                 mode=oct(p.stat().st_mode & 0o777))
            for p in sorted(root.rglob('*')) if p.is_file() and '__pycache__' not in p.parts]


records = json.loads((ROOT/'RRM/engineering/F00-STARTUP-M03/M03_PATCH_FILES.json').read_text())
patch = ''
for record in records:
    target = record['target']
    old, new = ROOT/target, DEV/target
    record['implemented_sha256'] = sha(new)
    patch += f'diff --git a/{target} b/{target}\n'
    if not old.exists():
        patch += 'new file mode 100644\n'
    patch += ''.join(difflib.unified_diff(old.read_text().splitlines(True) if old.exists() else [],
        new.read_text().splitlines(True), fromfile='a/'+target if old.exists() else '/dev/null', tofile='b/'+target))
patch = patch.replace('\n \n', '\n\n')
(ENG/'M04A_REVIEW_CORRECTION.patch').write_text(patch)
with tempfile.TemporaryDirectory(prefix='.patch-check-', dir=EVID) as tmp:
    for record in records:
        src, dest = ROOT/record['target'], Path(tmp)/record['target']
        if src.exists():
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dest)
    command = ['git', 'apply', '--directory='+str(Path(tmp).relative_to(ROOT)), str(ENG/'M04A_REVIEW_CORRECTION.patch')]
    result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr
    assert all(sha(Path(tmp)/r['target']) == r['implemented_sha256'] for r in records)

archive = shutil.make_archive(str(EVID/'candidate-install'), 'gztar', root_dir=EVID/'install')
installed = EVID/'install/interface_bringup'
assert sha(installed/'lib/interface_bringup/wait_for_mavros.py') == sha(DEV/REL/'scripts/wait_for_mavros.py')
assert (installed/'lib/interface_bringup/wait_for_mavros.py').stat().st_mode & 0o111
assert sha(installed/'share/interface_bringup/launch/interface.launch.py') == sha(DEV/REL/'launch/interface.launch.py')
manifest = dict(created_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
    branch='ore_proj', source_base='243ba67f1a481c676010b6beaee35d49b40ae54b',
    package_name='interface_bringup', package_version='0.0.0',
    image_id='sha256:77e4cfc05630e9897b4146b50b8230bc0bd34efe9b363271e812e19dfedc5c33',
    source_files=inventory(DEV/REL), patch_targets=records,
    review_patch_sha256=sha(ENG/'M04A_REVIEW_CORRECTION.patch'),
    patch_roundtrip=dict(command=command,exit_code=result.returncode, exact_target_match=True),
    installed_files=inventory(EVID/'install'),
    artifact_archive=dict(path=str(Path(archive).relative_to(ROOT)),sha256=sha(Path(archive)),bytes=Path(archive).stat().st_size),
    package_versions_evidence='environment.log', build_commands=['build.json','build-final.json'],
    fixture_summary='ROS_FIXTURE_SUMMARY.json',
    limitations=['No deployed-image build or loaded-binary equivalence',
                'BUILD_TESTING=OFF; no package lint-suite claim',
                'Native guard unchanged; model tests, no compiled-native execution',
                'Fixture test budgets are not approved runtime budgets'])
(EVID/'BUILD_MANIFEST.json').write_text(json.dumps(manifest,indent=2)+'\n')
print(json.dumps(dict(patch_roundtrip=True, package_files=len(manifest['source_files']),
                     installed_files=len(manifest['installed_files']), archive=manifest['artifact_archive']),indent=2))
