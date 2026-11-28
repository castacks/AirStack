"""Validate M01 traceability, inspected-source identity and protected-file control.

Offline repository validation only. This does not execute ROS or establish SIL
readiness, requirement compliance, runtime containment or qualification.
"""
import csv
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess

BASELINE = '57a7e900959eb3a79b734ae5816425267be7dcfe'
ROOT = Path(__file__).resolve().parents[2]
ENG = ROOT/'RRM/engineering/F00-SIL-M01'
EVIDENCE = ROOT/'RRM/evidence/F00-SIL-M01'


def git(*args):
    return subprocess.check_output(['git', *args], cwd=ROOT)


def validate():
    errors = []

    def check(condition, message):
        if not condition:
            errors.append(message)

    check(git('remote', 'get-url', 'origin').decode().strip() ==
          'https://github.com/castacks/AirStack.git', 'repository identity differs')
    check(git('branch', '--show-current').decode().strip() == 'ore_proj', 'branch differs')
    baseline_rows = list(csv.DictReader((ROOT/'RRM/engineering/M00-N/M00N_RECONSTRUCTED_BASELINE.csv').open()))[:29]
    rows = list(csv.DictReader((ENG/'F00_SIL_REQUIREMENTS_MATRIX.csv').open()))
    check([r['mapping_id'] for r in rows] == [r['requirement_id'] for r in baseline_rows],
          'missing, duplicate or reordered original mappings')
    allowed = {'SIL-verifiable', 'Partially SIL-verifiable', 'HIL-dependent',
               'Physical-validation-dependent', 'Requires clarification'}
    campaign = (ENG/'F00_SIL_TEST_CAMPAIGN.md').read_text()
    for row, original in zip(rows, baseline_rows):
        key = row['mapping_id']
        check(row['requirement_id'] == original['requirement_label'], key+' label changed')
        check(row['quantitative_acceptance_criterion'] == original['acceptance_criterion'],
              key+' criterion changed')
        check(row['classification'] in allowed, key+' invalid classification')
        check(all(v for k, v in row.items() if k != 'component_source_paths'),
              key+' empty required field')
        for name in filter(None, row['component_source_paths'].split(';')):
            check((ROOT/name).is_file(), key+' component not found: '+name)
        for test in re.findall(r'SIL-\d+[A-Z]?', row['test_id']):
            check(test in campaign, key+' test missing from campaign: '+test)
        check('PASS' not in row['current_verification_status'], key+' new acceptance PASS')
    check(rows[26]['test_id'] == 'NONE_EXCLUDED' and
          rows[26]['current_verification_status'].startswith('OUT_OF_SCOPE'), 'survey exclusion changed')
    required = ['F00_SOFTWARE_INTEGRATION_MAP.md', 'F00_SIL_REQUIREMENTS_MATRIX.csv',
                'F00_SIL_ENVIRONMENT_READINESS.md', 'F00_SIL_TEST_CAMPAIGN.md',
                'F00_G0_APPLICABILITY.md', 'F00_SIL_HIL_SIMREAL_ROADMAP.md']
    for name in required:
        check((ENG/name).is_file(), 'missing deliverable: '+name)
    for name in ['RRM/handoffs/F00_SIL_M01_HANDOFF.md', 'RRM/PROJECT_STATUS.md']:
        check((ROOT/name).is_file(), 'missing '+name)
    for row in csv.DictReader((EVIDENCE/'source-index.csv').open()):
        name = row['path']
        raw = git('show', BASELINE+':'+name) if name == 'RRM/PROJECT_STATUS.md' else (ROOT/name).read_bytes()
        check(hashlib.sha256(raw).hexdigest() == row['sha256'], 'inspected source changed: '+name)
        check(len(raw) == int(row['bytes']), 'inspected source size changed: '+name)
    protected = json.loads((EVIDENCE/'protected-before.json').read_text())
    for name, expected in protected.items():
        p = ROOT/name
        if 'symlink' in expected:
            check(p.is_symlink() and os.readlink(p) == expected['symlink'], 'protected symlink: '+name)
        elif 'sha256' in expected:
            check(p.is_file() and hashlib.sha256(p.read_bytes()).hexdigest() == expected['sha256'] and
                  p.stat().st_mode & 0o777 == expected['mode'], 'protected file: '+name)
        else:
            check(git('-C', str(p), 'rev-parse', 'HEAD').decode().strip() == expected['gitlink'],
                  'protected gitlink: '+name)
    original_paths = set(git('ls-tree', '-r', '--name-only', BASELINE, 'RRM/').decode().splitlines())
    changed = git('diff', '--name-only', BASELINE).decode().splitlines()
    for name in changed:
        check(name.startswith('RRM/'), 'change outside RRM: '+name)
        check(name not in original_paths or name == 'RRM/PROJECT_STATUS.md',
              'sealed prior RRM file changed: '+name)
    tests = json.loads((EVIDENCE/'offline-test-results.json').read_text())
    check(tests['all_pass'] and tests['total_tests'] == 99, 'offline tests incomplete/failed')
    # Check actual launch/action bindings, rather than relying on map prose alone.
    launch = (ROOT/'robot/ros_ws/src/local/planners/takeoff_landing_planner/launch/takeoff_landing_planner.launch.xml').read_text()
    for token in ['tasks/takeoff', 'tasks/land', 'mavros/extended_state', 'interface/robot_command']:
        check(token in launch, 'task interface source mismatch: '+token)
    return {'status': 'PASS' if not errors else 'FAIL', 'errors': errors,
            'baseline_commit': BASELINE, 'requirement_mappings': len(rows),
            'classification_counts_including_excluded_row': dict(Counter(r['classification'] for r in rows)),
            'excluded_rows': ['MAP-027'], 'protected_entries_checked': len(protected),
            'offline_tests_passed': tests['total_tests'],
            'runtime_readiness': 'NOT_ESTABLISHED', 'qualification': 'NOT_ESTABLISHED'}


if __name__ == '__main__':
    report = validate()
    (EVIDENCE/'M01_VALIDATION_RESULTS.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    raise SystemExit(0 if report['status'] == 'PASS' else 1)
