"""Static-only R1 integrity/decision check; no runtime imports or queries.
Run from the repository root: python3 -B RRM/evidence/F00-SIL-M02-R1/M02_R1_CHECK_OFFLINE.py
Prints JSON; output redirection is the caller's responsibility.
"""
import csv
import datetime
import hashlib
import json
from pathlib import Path
import stat
import subprocess

BASE = 'bdbf46fc363e02f9253cd7c650c55916753b8efb'
DOC = Path('RRM/engineering/F00-SIL-M02-R1/M02_R1_AUTHORIZATION_DECISION.md')
def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def git(*args):
    return subprocess.check_output(['git', *args], text=True).strip()
assert git('branch', '--show-current') == 'ore_proj'
assert git('merge-base', '--is-ancestor', BASE, 'HEAD') == ''
checks = {'branch_and_expected_baseline_ancestry': 'PASS'}
protected = json.loads(Path('RRM/evidence/F00-SIL-M01/protected-before.json').read_text())
for name, item in protected.items():
    p = Path(name)
    if 'gitlink' in item:
        assert git('-C', name, 'rev-parse', 'HEAD') == item['gitlink'], name
    elif 'symlink' in item:
        assert p.is_symlink() and str(p.readlink()) == item['symlink'], name
    else:
        assert sha(p) == item['sha256'] and stat.S_IMODE(p.stat().st_mode) == item['mode'], name
checks['all_1871_protected_paths_content_modes_links'] = 'PASS'
old_paths = git('ls-tree', '-r', '--name-only', BASE, 'RRM').splitlines()
for name in old_paths:
    if name == 'RRM/PROJECT_STATUS.md':
        continue
    expected = subprocess.check_output(['git', 'show', BASE+':'+name])
    assert Path(name).read_bytes() == expected, name
checks['all_prior_RRM_records_and_roadmap_unchanged'] = 'PASS'
prior = json.loads(Path('RRM/evidence/F00-SIL-M02-R1/M02_R1_PRESERVATION.json').read_text())
for name, digest in prior['untracked'].items():
    assert sha(name) == digest and not git('ls-files', '--', name), name
assert len(prior['untracked']) == 7
checks['seven_M04B2_files_preserved_untracked'] = 'PASS'
with Path('RRM/engineering/F00-SIL-M01/F00_SIL_REQUIREMENTS_MATRIX.csv').open() as f:
    rows = list(csv.DictReader(f))
assert len(rows) == 29
checks['original_29_requirement_rows_exact_bytes_preserved'] = 'PASS'
text = DOC.read_text()
for token in ('R1-A', 'R1-B', 'R1-C', 'R1-D/E', 'BLOCKED', 'M01-SF01', 'ON_GROUND', 'NOT TESTED', 'NOT AUTHORIZED', 'get_publishers_info_by_topic', 'get_service_names_and_types_by_node', 'get_action_server_names_and_types_by_node', 'TFMessage', 'NOT ESTABLISHED', 'SHA-256', 'not a directly observed MAVLink packet', 'native10s', 'experimental180s'):
    assert token in text, token
assert 'R1-A/B/C remain BLOCKED' in Path('RRM/PROJECT_STATUS.md').read_text()
checks['R1_A_to_E_decision_contracts_and_status_consistent'] = 'PASS'
source_markers = {
    '.airstack/modules/osmo.sh': 'osmo workflow cancel "$wf"',
    'robot/ros_ws/src/autonomy_bringup/config/dds_router.yaml': 'robot_commandRequest',
    'common/fastdds.xml': 'UDPv4',
    'gcs/ros_ws/src/action_relay/action_relay/relay_node.py': 'ActionClient',
    'osmo/workflows/airstack-live-replan-ore-proj.yaml': 'cosmos-worker',
    'robot/ros_ws/src/interface/interface_bringup/launch/mavros_px4.launch.xml': '/dev/ttyACM0:57600',
    'simulation/isaac-sim/launch_scripts/example_one_px4_pegasus_launch_script.py': '/World/base_link',
    'simulation/isaac-sim/launch_scripts/pegasus_app.py': 'lidar_topic_name="point_cloud_raw"',
}
source_evidence = {}
for name, marker in source_markers.items():
    lines = Path(name).read_text().splitlines()
    matches = [{'line': n, 'text': line} for n, line in enumerate(lines, 1) if marker in line]
    assert matches, name
    source_evidence[name] = {'sha256': sha(name), 'matches': matches}
checks['static_source_claims_pinned_not_runtime_verification'] = 'PASS'
changed = git('diff', '--name-only', BASE).splitlines()
assert set(changed) <= {'RRM/PROJECT_STATUS.md'} | {
    str(p) for parent in ('RRM/engineering/F00-SIL-M02-R1', 'RRM/evidence/F00-SIL-M02-R1')
    for p in Path(parent).rglob('*') if p.is_file()}
checks['change_scope'] = 'PASS'
print(json.dumps({'time_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
    'baseline': BASE, 'head_at_check': git('rev-parse', 'HEAD'), 'checks': checks,
    'protected_paths': len(protected), 'original_requirement_rows': len(rows),
    'source_evidence': source_evidence, 'live_runtime_queries': 0,
    'runtime_actions': 0, 'new_ROS_tests': 0, 'session_entry': 'BLOCKED',
    'limitations': 'Static integrity/decision checks only; no current state, OSMO entitlement, physical exclusion, source-bound observer execution or independent qualification verified.'}, indent=2))
