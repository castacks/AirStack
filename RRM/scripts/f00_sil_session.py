"""Offline preparation/evaluation only. No Docker, OSMO, ROS or launch invocation."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]
MATRIX = ROOT/'RRM/engineering/F00-SIL-M01/F00_SIL_REQUIREMENTS_MATRIX.csv'
SELECTED = 'airstack-live-replan-ore-proj-one-gpu.yaml'

def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def prepare(config, output):
    """Write source and request; never execute it. Missing selected YAML refuses."""
    workflow = Path(config['workflow_path'])
    if workflow.name != SELECTED:
        raise ValueError('SELECTED_WORKFLOW_REQUIRED; no template substitution')
    workflow_raw = workflow.read_bytes()  # absent exact selection is explicit failure
    observer = (ROOT/'RRM/scripts/f00_sil_observer.py').read_text()
    capture = (ROOT/'RRM/engineering/F00-STARTUP-M04B-1/capture.py').read_text()
    supervisor = (ROOT/'RRM/scripts/m02a_owned_client.py').read_bytes()
    # Reuse the exact Records implementation without modifying historical files.
    boot = 'import sys,types\nm=types.ModuleType("capture")\nsys.modules["capture"]=m\n'
    source = boot+'exec('+repr(capture)+',m.__dict__)\nCONFIG='+repr(config)+'\n'+observer
    compile(source, 'prepared-f00-observer', 'exec')
    request = {'source': source, 'deadline_s': 12}
    request_raw = (json.dumps(request, allow_nan=False)+'\n').encode()
    if len(source.encode()) > 65536 or len(request_raw) > 131072:
        raise ValueError('SUPERVISOR_INPUT_LIMIT')
    manifest = {'schema': 'F00-M02-R2-PREPARED-1', 'source_commit': subprocess.check_output(
        ['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
        'workflow_path': str(workflow), 'workflow_sha256': digest(workflow_raw),
        'workflow_run_id': config.get('run_id'), 'runtime_identity': config,
        'workflow_association': 'DECLARED; verify actual submitted record before execution',
        'source_sha256': digest(source.encode()), 'request_sha256': digest(request_raw),
        'supervisor_sha256': digest(supervisor), 'records_source_sha256': digest(capture.encode()),
        'matrix_sha256': digest(MATRIX.read_bytes()), 'execution_authorized_by_preparation': False}
    output = Path(output); output.mkdir(exist_ok=False)
    (output/'request.json').write_bytes(request_raw)
    (output/'observer.py').write_text(source)
    (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    return manifest


def evaluate(directory):
    """Assess capture completeness/observations; never award original compliance."""
    directory = Path(directory)
    from f00_sil_observer import TOPICS, SERVICES
    result = {'schema': 'F00-M02-R2-RESULT-1', 'entry': 'BLOCKED', 'evidence_errors': [],
        'observations': {}, 'startup': 'NOT TESTED; short existing-SUT snapshot has no full startup window',
        'truth': 'NOT TESTED; no independent simulator truth activated',
        'typed_parameter_transaction': 'NOT OBSERVED', 'exclusive_authority': 'UNVERIFIED'}
    files = {}
    for name in ('telemetry.jsonl', 'manifest.json', 'supervisor.json'):
        p = directory/name
        if not p.is_file():
            result['evidence_errors'].append('MISSING:'+name)
            continue
        raw = p.read_bytes()
        if len(raw) > (4194304 if name == 'telemetry.jsonl' else 262144):
            result['evidence_errors'].append('OVERSIZE:'+name)
            continue
        files[name] = raw
    result['evidence_sha256'] = {n: digest(b) for n, b in files.items()}
    messages = {}; identities = []; end = None; graph = None
    try:
        manifest = json.loads(files.get('manifest.json', b'{}'))
        supervisor = json.loads(files.get('supervisor.json', b'{}'))
        if supervisor.get('cleanup_status') != 'PASS' or supervisor.get('child_returncode') != 0:
            result['evidence_errors'].append('CLIENT_EXIT_OR_CLEANUP_UNVERIFIED')
        if supervisor.get('child_source_sha256') != manifest.get('source_sha256') or not manifest.get('source_sha256'):
            result['evidence_errors'].append('CHILD_SOURCE_IDENTITY_MISMATCH')
        previous_receipt = None
        for n, line in enumerate(files.get('telemetry.jsonl', b'').splitlines()):
            row = json.loads(line)
            if row['sequence'] != n:
                raise ValueError('SEQUENCE_GAP')
            if type(row['receipt_monotonic_ns']) is not int or type(row['receipt_wall_ns']) is not int:
                raise ValueError('RECEIPT_TIMES')
            if previous_receipt is not None and row['receipt_monotonic_ns'] < previous_receipt:
                raise ValueError('RECEIPT_CLOCK_REGRESSION')
            previous_receipt = row['receipt_monotonic_ns']
            if row['kind'] == 'observer_identity': identities.append(row['data'])
            if row['kind'] == 'message':
                messages.setdefault(row['data']['topic'], []).append(row)
            if row['kind'] == 'graph': graph = row['data']
            if row['kind'] == 'observation_end': end = row['data']
        if len(identities) != 1 or identities[0] != manifest.get('runtime_identity'):
            result['evidence_errors'].append('CONFIG_IDENTITY_MISMATCH')
        if not end or end['stop_reasons'] or not end['discovery_complete']:
            result['evidence_errors'].append('INCOMPLETE_OR_STOPPED_CAPTURE')
        if manifest.get('schema') != 'F00-M02-R2-PREPARED-1':
            result['evidence_errors'].append('PREPARATION_MANIFEST_REQUIRED')
        if manifest.get('matrix_sha256') != digest(MATRIX.read_bytes()):
            result['evidence_errors'].append('MATRIX_IDENTITY_MISMATCH')
        for topic, kind in TOPICS.items():
            samples = messages.get(topic, [])
            result['observations'][topic] = {'status': 'OBSERVED' if samples else 'NOT TESTED',
                'samples': len(samples), 'expected_type': kind}
            if any(s['data']['type'] != kind for s in samples):
                result['evidence_errors'].append('MESSAGE_TYPE_CONFLICT:'+topic)
        from f00_sil_observer import unsafe
        initial = {}; reasons = []
        for topic, samples in messages.items():
            for sample in samples:
                reason = unsafe(topic, sample['data']['message'], initial)
                if reason: reasons.append(reason)
        result['unsafe_observations'] = sorted(set(reasons))
        if reasons: result['evidence_errors'].append('UNSAFE_OR_CONTRADICTORY_OBSERVATIONS')
        if end is not None:
            if end.get('counts') != {topic: len(samples) for topic, samples in messages.items()}:
                result['evidence_errors'].append('END_COUNTS_MISMATCH')
        state = messages.get('/robot_1/interface/mavros/state', [])
        landed = messages.get('/robot_1/interface/mavros/extended_state', [])
        result['current_state'] = {'status': 'SAMPLED_ONLY' if state and landed else 'BLOCKED',
            'state': state[-1]['data']['message'] if state else None,
            'extended_state': landed[-1]['data']['message'] if landed else None,
            'freshness': 'Receipt in bounded window; source freshness/clock association needs review',
            'authority': 'UNVERIFIED; no automatic entry decision'}
        if graph is None:
            result['evidence_errors'].append('MISSING_TARGETED_GRAPH')
        else:
            result['graph_discovery'] = {
                'service_discovery_complete': graph.get('service_discovery_complete', False),
                'unavailable_service_discovery': graph.get('unavailable_service_discovery', []),
                'discovery_limitations': graph.get('discovery_limitations', [])}
            result['services'] = {s: 'OBSERVED' if graph['services'].get(s) == [k] else 'NOT TESTED'
                                  for s, k in SERVICES.items()}
        # Clock/header deltas are characterization, not acceptance tolerances.
        progression = {}
        for topic, samples in messages.items():
            values = []; frames = set()
            for row in samples:
                data = row['data']['message']
                stamp = data.get('clock', data.get('header', {}).get('stamp'))
                if stamp is not None: values.append(stamp['sec']*10**9+stamp['nanosec'])
                if 'header' in data: frames.add(data['header'].get('frame_id', ''))
            progression[topic] = {'timestamps_ns': values, 'frames': sorted(frames),
                'nonpositive_steps': sum(b <= a for a, b in zip(values, values[1:]))}
        result['timestamp_characterization'] = progression
        result['tf_edges'] = sorted({(t['header']['frame_id'], t['child_frame_id'])
            for topic, samples in messages.items() if topic in ('/tf', '/tf_static')
            for row in samples for t in row['data']['message']['transforms']})
    except (ValueError, KeyError, TypeError) as exc:
        result['evidence_errors'].append('INVALID_EVIDENCE:'+str(exc))
    with MATRIX.open() as f:
        result['requirements'] = [{'mapping_id': r['mapping_id'], 'requirement_id': r['requirement_id'],
            'evidence_cards': ['SIL-01', 'SIL-02', 'SIL-03'] if r['mapping_id'] == 'MAP-023' else
                ['SIL-04'] if r['mapping_id'] in ('MAP-016', 'MAP-022', 'MAP-029') else
                ['SIL-01', 'SIL-02', 'SIL-03', 'SIL-04'] if r['mapping_id'] in ('MAP-018', 'MAP-021') else
                ['SIL-05'] if int(r['mapping_id'][-3:]) <= 6 else
                ['SIL-06'] if int(r['mapping_id'][-3:]) <= 11 else [],
            'status': 'OUT_OF_SCOPE' if r['mapping_id'] == 'MAP-027' else 'NOT TESTED',
            'limitation': 'Observation does not establish original acceptance; original matrix unchanged'}
            for r in csv.DictReader(f)]
    result['cards'] = {k: {'status': 'NOT TESTED', 'reason': reason} for k, reason in {
        'SIL-01': result['startup'], 'SIL-02': 'Scoped interface observations only; no functional service verification',
        'SIL-03': 'Clock/header/TF characterization; truth/calibration/tolerances unresolved',
        'SIL-04': 'Current-state samples are not complete safety/interlock qualification',
        'SIL-05': 'Flight unauthorized', 'SIL-06': 'Trajectory unauthorized'}.items()}
    # Explicitly separate successfully parsed capture from entry/requirement decisions.
    required_current = ('/robot_1/interface/mavros/state', '/robot_1/interface/mavros/extended_state',
        '/robot_1/odometry_conversion/odometry', '/robot_1/interface/actuation_ready',
        '/robot_1/interface/actuation_status', '/clock')
    missing = [t for t in required_current if not messages.get(t)]
    result['test_evidence_entry'] = 'BLOCKED' if missing or result['evidence_errors'] else 'REVIEW_REQUIRED'
    result['missing_critical_topics'] = missing
    result['selected_checks'] = {}
    for topic, key in [('/robot_1/interface/mavros/state', 'connected'),
                       ('/robot_1/interface/actuation_ready', 'data')]:
        samples = messages.get(topic, [])
        values = [r['data']['message'].get(key) for r in samples]
        result['selected_checks'][topic] = {'verdict': 'BLOCKED' if not values else
            'OBSERVED_TRUE' if all(v is True for v in values) else 'OBSERVED_FALSE_OR_INVALID',
            'values': values, 'qualification': 'No original requirement verdict'}
    log = directory/'startup.log'
    if log.is_file():
        raw = log.read_bytes()
        if len(raw) > 1048576:
            result['evidence_errors'].append('STARTUP_LOG_BOUND')
            result['test_evidence_entry'] = 'BLOCKED'
        else:
            result['evidence_sha256']['startup.log'] = digest(raw)
            result['startup_log_markers'] = [{'line': i, 'text': line[:2048]}
                for i, line in enumerate(raw.decode(errors='replace').splitlines(), 1)
                if any(marker in line for marker in ('STARTUP_DEADLINE', 'actuation_ready',
                    'mavros', 'Connected', 'READY', 'robot_interface'))][:128]
            result['startup_log_limitations'] = 'Bounded retained log markers; ordering/epoch/coverage needs review; no transaction proof'
    if not result['evidence_errors']:
        result['entry'] = 'CAPTURE_COMPLETE; runtime/requirement acceptance requires review'
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    p = sub.add_parser('prepare'); p.add_argument('--config', required=True); p.add_argument('--out', required=True)
    p = sub.add_parser('evaluate'); p.add_argument('--input', required=True)
    args = parser.parse_args()
    if args.command == 'prepare':
        value = prepare(json.loads(Path(args.config).read_text()), args.out)
    else:
        value = evaluate(args.input)
    print(json.dumps(value, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
