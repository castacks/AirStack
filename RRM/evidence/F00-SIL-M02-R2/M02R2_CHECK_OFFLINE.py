"""Run from repository root; static files/local Git only. Prints validation JSON."""
import ast
import csv
import datetime
import hashlib
import importlib.util
import json
from pathlib import Path
import stat
import subprocess

BASE = '73aa6034d763cd4ac0198b787486ec567168f1dc'
OUT = Path('RRM/evidence/F00-SIL-M02-R2')
def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def git(*args): return subprocess.check_output(['git', *args], text=True).strip()
checks = {}
assert git('branch', '--show-current') == 'ore_proj'
assert git('rev-parse', 'HEAD') == BASE
checks['expected_branch_and_parent'] = 'PASS'
protected = json.loads(Path('RRM/evidence/F00-SIL-M01/protected-before.json').read_text())
for name, item in protected.items():
    p = Path(name)
    if 'gitlink' in item: assert git('-C', name, 'rev-parse', 'HEAD') == item['gitlink'], name
    elif 'symlink' in item: assert p.is_symlink() and str(p.readlink()) == item['symlink'], name
    else: assert sha(p) == item['sha256'] and stat.S_IMODE(p.stat().st_mode) == item['mode'], name
checks['all_1871_protected_paths'] = 'PASS'
for name in git('ls-tree', '-r', '--name-only', BASE, 'RRM').splitlines():
    if name != 'RRM/PROJECT_STATUS.md':
        assert Path(name).read_bytes() == subprocess.check_output(['git', 'show', BASE+':'+name]), name
checks['all_prior_RRM_evidence_roadmap_supervisor_writer_matrix_unchanged'] = 'PASS'
u = json.loads((OUT/'M02R2_UNTRACKED_PRESERVATION.json').read_text())
assert len(u) == 7
for name, digest in u.items():
    assert sha(name) == digest and not git('ls-files', '--', name), name
checks['seven_untracked_M04B2_unchanged_excluded'] = 'PASS'
with Path('RRM/engineering/F00-SIL-M01/F00_SIL_REQUIREMENTS_MATRIX.csv').open() as f:
    assert len(list(csv.DictReader(f))) == 29
checks['all_29_original_mappings'] = 'PASS'
for name in ('M02R2_WORKFLOW_STARTUP_MAP.md','M02R2_F00_INTEGRATION.md',
             'M02R2_SIL_TEST_INTEGRATION.md','M02R2_FIRST_TEST_RUNBOOK.md'):
    assert Path('RRM/engineering/F00-SIL-M02-R2', name).is_file()
assert Path('RRM/handoffs/F00_SIL_M02_R2_HANDOFF.md').is_file()
assert 'M01-SF01' in Path('RRM/engineering/F00-SIL-M02-R2/M02R2_F00_INTEGRATION.md').read_text()
checks['required_deliverables_and_SF01'] = 'PASS'
for p in [Path('RRM/scripts/f00_sil_observer.py'), Path('RRM/scripts/f00_sil_session.py'),
          Path('RRM/tests/test_f00_sil_session.py')]:
    compile(p.read_text(), str(p), 'exec')
    assert all(l.rstrip() == l for l in p.read_text().splitlines()), p
req = json.loads((OUT/'prepared/request.json').read_text())
manifest = json.loads((OUT/'prepared/manifest.json').read_text())
compile(req['source'], 'prepared-child', 'exec')
assert sha(OUT/'prepared/request.json') == manifest['request_sha256']
assert hashlib.sha256(req['source'].encode()).hexdigest() == manifest['source_sha256']
assert sha('RRM/scripts/m02a_owned_client.py') == manifest['supervisor_sha256']
assert len(req['source'].encode()) <= 65536 and (OUT/'prepared/request.json').stat().st_size <= 131072
assert manifest['runtime_identity']['released'] is False
assert manifest['execution_authorized_by_preparation'] is False
checks['syntax_bounded_default_denied_prepared_source_and_hashes'] = 'PASS'
unit = json.loads((OUT/'unit.command.json').read_text())
assert unit['exit_code'] == 0 and 'Ran 18 tests' in (OUT/'unit.stderr.txt').read_text()
for p, digest in unit['implementation_sha256'].items(): assert sha(p) == digest, p
checks['18_deterministic_offline_regressions'] = 'PASS'
workflow = Path('RRM/inputs/osmo/airstack-live-replan-ore-proj-one-gpu.yaml')
assert sha(workflow) == manifest['workflow_sha256']
text = workflow.read_text()
config_text = '\n'.join(line for line in text.splitlines() if not line.lstrip().startswith('#'))
assert 'cosmos' not in config_text.lower() and 'gpu: 1' in text and 'cpu: 10' in text
assert text.count('- name: workspace') == 1 and 'BEGIN ' not in text
checks['supplied_workflow_content_hash_and_reviewed_selection'] = 'PASS (text inspection; not YAML/schema validation)'
refs = ['airstack.sh', 'docs/tutorials/airstack_on_osmo.md', 'osmo/workspace/entrypoint.sh',
 'osmo/workspace/Dockerfile', '.env', 'robot/docker/robot-base-docker-compose.yaml',
 'robot/docker/docker-compose.yaml', 'robot/docker/.bashrc', 'common/ros_packages/desktop_bringup/launch/robot.launch.xml',
 'robot/ros_ws/src/autonomy_bringup/launch/robot.launch.xml', 'stacks/full_default/launch/stack.launch.xml',
 'robot/ros_ws/src/interface/interface_bringup/launch/interface.launch.py',
 'robot/ros_ws/src/interface/interface_bringup/config/px4_config.yaml', 'simulation/isaac-sim/docker/docker-compose.yaml',
 'simulation/isaac-sim/docker/Dockerfile.isaac-ros', 'simulation/isaac-sim/docker/px4-params/default.env',
 'simulation/isaac-sim/launch_scripts/example_one_px4_pegasus_launch_script.py',
 'simulation/isaac-sim/launch_scripts/pegasus_app.py', 'common/fastdds.xml',
 'robot/ros_ws/src/autonomy_bringup/config/dds_router.yaml']
print(json.dumps({'checked_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
 'starting_commit': BASE, 'checks': checks, 'source_reference_sha256': {p: sha(p) for p in refs},
 'selected_workflow': {'path': str(workflow), 'sha256': sha(workflow),
   'provenance': 'PD-supplied Mac-local YAML content transcribed unchanged; not submitted run export',
   'embedded_secret_values': 'none observed; credential names/field aliases only',
   'original_Mac_byte_equivalence': 'UNVERIFIED', 'workflow_modifications': 0},
 'yaml_parser_available': importlib.util.find_spec('yaml') is not None,
 'yaml_service_schema_admission': 'NOT TESTED', 'live_runtime_queries': 0, 'runtime_actions': 0,
 'actual_ROS_fixture_runs': 0, 'flight_authorization': 'NONE', 'runtime_entry': 'BLOCKED',
 'requirement_acceptance_passes': 0}, indent=2))
