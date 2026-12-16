"""Check each LVLM robot's transmitted and received state during search."""
import json
import os
from pathlib import Path

root = Path('/root/.cache/raven_results')
robot = os.environ['ROBOT_NAME']
result = json.loads((root / f'{robot}.json').read_text())
assert result['method'] == 'lvlm' and result['num_odom_samples'] > 10 and result['path_length_m'] > 1
clock = json.loads((root / f'lvlm_window_{robot}.json').read_text())
assert clock['end'] - clock['start'] >= 300
rows = [json.loads(line) for line in Path(f'/tmp/gossip_bandwidth_{robot}.jsonl').read_text().splitlines()]
rows = [r for r in rows if r['sim_ns'] is not None and
        clock['start'] <= r['sim_ns']/1e9 <= clock['start'] + 300 and r['transport']=='dds_gossip']
for i in range(1, int(os.getenv('NUM_ROBOTS','3')) + 1):
    source = f'robot_{i}'
    direction = 'tx' if source == robot else 'rx'
    traffic = [r for r in rows if r['source']==source and r['direction']==direction]
    assert any(r['profile_fields']['valid_fix'] for r in traffic), (source, 'missing GPS')
    assert any(r['profile_fields']['valid_waypoint'] for r in traffic), (source, 'missing waypoint')
    print(robot, direction, source, len(traffic), 'profiles with GPS and waypoint evidence')
