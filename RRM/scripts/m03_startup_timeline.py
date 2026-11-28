"""Recompute M03 chronology from retained files only; writes M03 outputs only."""
import base64
import csv
from decimal import Decimal
import hashlib
import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/'RRM/evidence/F00-STARTUP-M03'


def analyze():
    spec = importlib.util.spec_from_file_location('m03_m00c_analysis', ROOT/'RRM/scripts/m00c_analyze_startup.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    original = json.loads((ROOT/'RRM/evidence/M00-C/startup-source-records.json').read_text())
    prior = json.loads((ROOT/'RRM/evidence/M00-B/startup-log-extract.json').read_text())
    old_rows, old_summary = module.analyze(original, prior)
    rows = []
    for row in old_rows:
        rows.append({'episode': 'E1_2026-11-27', 'event': row['event'],
                     'evidence_kind': row['evidence_kind'], 'clock_domain': row['clock_domain'],
                     'timestamp_s': row['timestamp_s'], 'source': row['source_reference'],
                     'limits': row['uncertainty_and_missing_observations']})
    metadata_path = ROOT/'RRM/evidence/F00-SIL-M02A-R2/target-preflight.json'
    metadata = json.loads(metadata_path.read_text())
    starts = {}
    for container in metadata['containers']:
        value = module.utc_stamp(container['state']['StartedAt'])
        starts[container['name']] = value
        rows.append({'episode': 'E2_2026-11-28',
                     'event': container['name']+' container started',
                     'evidence_kind': 'OBSERVED', 'clock_domain': 'DOCKER_STATE_UTC',
                     'timestamp_s': str(value), 'source': str(metadata_path.relative_to(ROOT)),
                     'limits': 'Container start is not PX4/guard process or readiness time'})
    archive = ROOT/'RRM/evidence/F00-SIL-M02A/isaac-sim-livestream-logs.stdout.json'
    wrapper = json.loads(archive.read_text())
    raw = base64.b64decode(wrapper['data'], validate=True)
    if hashlib.sha256(raw).hexdigest() != wrapper['sha256']:
        raise ValueError('retained raw startup archive checksum mismatch')
    lines = raw.decode().splitlines()
    stamps = {}
    for event, needle in [
        ('app_ready', '] app ready'),
        ('application_complete', 'Simulation App Startup Complete'),
        ('vehicle_graph', 'PX4 node at'),
        ('px4_start', 'px4 starting.'),
        ('simulator_tcp', 'Simulator connected on TCP port'),
        ('pegasus_heartbeat', 'Received first hearbeat'),
        ('onboard_udp', 'on udp port 14581 remote port 14541'),
        ('px4_script_complete', 'Startup script returned successfully'),
        ('px4_commander_ready', 'Ready for takeoff!')]:
        n, line = module.first_line(lines, needle)
        stamp = module.utc_stamp(line)
        stamps[event] = stamp
        rows.append({'episode': 'E2_2026-11-28', 'event': event, 'evidence_kind': 'OBSERVED',
                     'clock_domain': 'DOCKER_RECEIPT_UTC', 'timestamp_s': str(stamp),
                     'source': str(archive.relative_to(ROOT))+':decoded-line-'+str(n),
                     'limits': 'Receipt timestamp; not producer/guard monotonic time; retained bounded archive'})
    for event in ['guard_construction_steady_origin', 'guard_deadline_transition',
                  'mavros_first_connected_callback', 'first_fresh_safe_pair',
                  'first_parameter_transaction']:
        rows.append({'episode': 'E2_2026-11-28', 'event': event, 'evidence_kind': 'MISSING',
                     'clock_domain': 'UNVERIFIED', 'timestamp_s': '',
                     'source': 'Not retained in M02 robot tail/current-state probe',
                     'limits': 'Do not infer origin by subtracting timeout or borrow E1 chronology'})
    probe_path = ROOT/'RRM/evidence/F00-SIL-M02A-R2/current-state-child.stdout.json'
    probe = json.loads(probe_path.read_text())
    for topic, channel in probe['channels'].items():
        samples = channel['first']+channel['last']
        if not samples:
            continue
        last = samples[-1]
        rows.append({'episode': 'E2_2026-11-28', 'event': 'current observation '+topic,
                     'evidence_kind': 'OBSERVED', 'clock_domain': 'OBSERVER_RECEIPT_UTC',
                     'timestamp_s': str(Decimal(last['receipt_wall_ns'])/Decimal(10**9)),
                     'source': str(probe_path.relative_to(ROOT))+'#/channels/'+topic.replace('~', '~0').replace('/', '~1'),
                     'limits': 'Later current-state observation, not original startup transition; header/steady clocks retained separately'})
        if last['source_header_stamp_ns'] is not None:
            rows.append({'episode': 'E2_2026-11-28', 'event': 'source header '+topic,
                         'evidence_kind': 'OBSERVED', 'clock_domain': 'ROS_SIM_HEADER',
                         'timestamp_s': str(Decimal(last['source_header_stamp_ns'])/Decimal(10**9)),
                         'source': str(probe_path.relative_to(ROOT))+'#/channels/'+topic.replace('~', '~0').replace('/', '~1'),
                         'limits': 'No conversion to guard steady origin or UTC; no new freshness tolerance'})
    summary = {'E1_primary_recomputation': old_summary,
               'E2_docker_log_intervals_s': {
                   'application_complete_to_graph': str(stamps['vehicle_graph']-stamps['application_complete']),
                   'graph_to_px4_start': str(stamps['px4_start']-stamps['vehicle_graph']),
                   'px4_start_to_onboard_udp': str(stamps['onboard_udp']-stamps['px4_start'])},
               'E2_robot_after_sim_container_start_s': str(starts['/airstack-robot-desktop-1']-starts['/isaac-sim-livestream']),
               'episodes_are_distinct': True,
               'E2_guard_transition_chronology_recovered': False,
               'limits': 'One historical episode supports dependency/latch causality; later episode has partial startup/current-state evidence. No pooled trials or statistical startup budget inferred.'}
    return rows, summary


if __name__ == '__main__':
    rows, summary = analyze()
    with (OUT/'M03_STARTUP_TIMELINE.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    (OUT/'M03_TIMELINE_RECOMPUTATION.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(summary, indent=2))
