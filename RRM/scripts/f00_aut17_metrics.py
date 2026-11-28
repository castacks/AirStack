"""Offline AUT17 sampled checks; no runtime, interpolation, or acceptance authority.

Input is normalized JSON, not a direct ROS/ULog decoder. Conversion, provenance,
clock/frame registration, window selection and telemetry admission need review.
See F00_SIL_TEST_CAMPAIGN.md for the schema and evidence limitations.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('finite numeric values required; Boolean is not numeric')
    return value


def assess(data):
    if data.get('schema') != 'f00-aut17-normalized/v1':
        raise ValueError('unsupported schema')
    for key in ('run_id', 'clock_id', 'epoch_id', 'frame_id', 'provenance_note'):
        if not isinstance(data.get(key), str) or not data[key].strip():
            raise ValueError('explicit identity/provenance required: ' + key)
    # Ground height and all events must already be registered in these axes/time.
    ground = number(data['ground_z_m'])
    windows = data['windows_s']
    command, liftoff, hover_start, hover_end, end = [
        number(windows[k]) for k in ('command', 'liftoff', 'hover_start', 'hover_end', 'end')]
    if not command <= liftoff < hover_start < hover_end < end:
        raise ValueError('ordered, nonempty declared windows required')
    samples = data['samples']
    if not isinstance(samples, list) or len(samples) < 2:
        raise ValueError('at least two samples required')
    previous = None
    for row in samples:
        for k in ('t_s', 'x_m', 'y_m', 'z_m', 'tilt_deg', 'body_yaw_rate_rad_s'):
            number(row[k])
        if not 0 <= row['tilt_deg'] <= 180:
            raise ValueError('tilt must be in degrees in [0,180]')
        if previous is not None and row['t_s'] <= previous:
            raise ValueError('strictly increasing sample times required')
        previous = row['t_s']
        for key in ('clock_id', 'epoch_id', 'frame_id'):
            if row.get(key) != data[key]:
                raise ValueError('mixed or unregistered sample ' + key)
    selected = [r for r in samples if command <= r['t_s'] <= end]
    if not selected:
        raise ValueError('no samples in declared episode')
    hover = [r for r in selected if hover_start <= r['t_s'] <= hover_end]
    climb = [r for r in selected if liftoff <= r['t_s'] <= hover_start]
    to_hover = [r for r in selected if liftoff <= r['t_s'] <= hover_end]
    result = {'scope': 'OFFLINE_SAMPLED_CRITERION_CHECK_ONLY',
              'system_acceptance': 'NOT_ESTABLISHED', 'runtime_executed': False,
              'input_samples': len(samples), 'episode_samples': len(selected),
              'maximum_observed_gap_s': max(b['t_s']-a['t_s'] for a, b in zip(samples, samples[1:])),
              'coverage': 'UNVERIFIED; no gap tolerance, interpolation or continuity assumed',
              'criteria': {}}

    def emit(label, evidence, within=None):
        result['criteria'][label] = {'observation': evidence,
            'status': 'INCOMPLETE' if within is None else (
                'WITHIN_SAMPLED_LIMITS' if within else 'EXCEEDS_LIMIT')}

    action = data.get('takeoff_result')
    if action is not None:
        if type(action.get('success')) is not bool:
            raise ValueError('action success must preserve Boolean type')
        if not command <= number(action['t_s']) <= end:
            raise ValueError('action result outside episode')
    emit('AUT17-K1', action, action['success'] if action else None)
    if hover and to_hover:
        heights = [r['z_m']-ground for r in hover]
        peak = max(r['z_m']-ground for r in to_hover)
        emit('AUT17-K2', {'hover_min_agl_m': min(heights), 'hover_max_agl_m': max(heights),
                         'peak_to_hover_agl_m': peak},
             min(r['z_m'] for r in hover) >= ground + 4.7 and
             max(r['z_m'] for r in to_hover) <= ground + 5.3)
    else:
        emit('AUT17-K2', None)
    origins = [r for r in to_hover if r['t_s'] == liftoff]
    if origins:
        origin = origins[0]
        drift = max(math.hypot(r['x_m']-origin['x_m'], r['y_m']-origin['y_m']) for r in to_hover)
        emit('AUT17-K3', {'max_horizontal_from_liftoff_m': drift}, drift <= 0.5)
    else:
        emit('AUT17-K3', {'reason': 'exact liftoff sample missing; no origin extrapolation'})
    if climb:
        tilt = max(r['tilt_deg'] for r in climb)
        yaw = max(abs(r['body_yaw_rate_rad_s']) for r in climb)
        emit('AUT17-K4', {'max_tilt_deg': tilt, 'max_abs_body_yaw_rate_rad_s': yaw}, tilt <= 15 and yaw <= 1)
    else:
        emit('AUT17-K4', None)
    reached = [r['t_s']-command for r in selected if r['z_m'] >= ground + 4.5]
    # First observed crossing is an upper bound, not interpolated crossing time.
    # A late/missing sample cannot prove that the physical crossing was late.
    result['criteria']['AUT17-K5'] = {
        'observation': {'first_observed_90pct_after_command_s': reached[0] if reached else None},
        'status': 'WITHIN_SAMPLED_LIMITS' if reached and reached[0] <= 15 else 'INCOMPLETE'}
    terminal = data.get('terminal_state')
    if terminal is not None:
        if type(terminal.get('armed')) is not bool or type(terminal.get('landed_state')) is not int:
            raise ValueError('terminal fields must preserve Boolean/enum types')
        if terminal['landed_state'] not in range(5):
            raise ValueError('unknown MAVROS landed_state')
        if number(terminal['t_s']) != end:
            raise ValueError('terminal state must identify declared end; freshness not inferred')
    emit('AUT17-K6', terminal, (not terminal['armed'] and terminal['landed_state'] == 1)
         if terminal and terminal['landed_state'] != 0 else None)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    raw = args.input.read_bytes()
    result = assess(json.loads(raw))
    result['input_sha256'] = hashlib.sha256(raw).hexdigest()
    result['tool_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()
