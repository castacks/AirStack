"""Offline compatibility proposal. Never launches ROS or alters observer policy.

Inputs contain retained raw records plus externally registered copies. This
validator cannot attest provenance, calculate transforms or calibrate clocks.
"""
import importlib.util
import math
from pathlib import Path

path = Path(__file__).resolve().parents[1]/'F00-SIL-M02-R14/stationarity_reference.py'
spec = importlib.util.spec_from_file_location('r14_stationarity', path)
criterion = importlib.util.module_from_spec(spec)
spec.loader.exec_module(criterion)
ODOMETRY = ('/robot_1/interface/mavros/local_position/odom',
            '/robot_1/odometry_conversion/odometry')


def analyze(rows, contract, evidence):
    """Require two paired odometry channels and registered independent truth."""
    def blocked(reason):
        return dict(status='UNRESOLVED', reason=reason,
                    runtime_release=False, observer_policy_changed=False)

    try:
        if not contract['common_frame'] or not contract['common_clock']:
            return blocked('MISSING_FRAME_OR_CLOCK_REGISTRATION')
        if not contract['truth_source_identity']:
            return blocked('MISSING_SOURCE_IDENTITY')
        if type(contract['max_age_s']) not in (int, float) or not math.isfinite(contract['max_age_s']) or contract['max_age_s'] < 0:
            return blocked('INVALID_FRESHNESS_BUDGET')
        if not rows:
            return blocked('MISSING_TRUTH')
        samples = []
        for row in rows:
            truth = row['truth']
            if truth['source_identity'] != contract['truth_source_identity']:
                return blocked('TRUTH_IDENTITY_MISMATCH')
            if truth['kind'] != 'simulator_rigid_body':
                return blocked('ESTIMATOR_IS_NOT_INDEPENDENT_TRUTH')
            paired = row['odometry']
            if set(paired) != set(ODOMETRY):
                return blocked('MISSING_ODOMETRY_BINDING')
            for record in [truth, *paired.values()]:
                if type(record['t']) not in (int, float) or not math.isfinite(record['t']):
                    return blocked('INVALID_REGISTERED_TIMESTAMP')
                if record['registered_frame'] != contract['common_frame']:
                    return blocked('INCONSISTENT_FRAME')
                if record['registered_clock'] != contract['common_clock']:
                    return blocked('INCONSISTENT_CLOCK')
                age = record['age_in_registered_domain_s']
                if type(age) not in (int, float) or not math.isfinite(age) or not 0 <= age <= contract['max_age_s']:
                    return blocked('STALE_OR_UNREGISTERED_RECORD')
            for odom in paired.values():
                if abs(truth['t']-odom['t']) > contract['max_alignment_s']:
                    return blocked('UNALIGNED_PAIR')
                # Missing or corrupt estimator payload is never hidden by truth.
                values = (*odom['position'], *odom['velocity'])
                if len(odom['position']) != 3 or len(odom['velocity']) != 3 or any(type(x) not in (int, float) or not math.isfinite(x) for x in values):
                    return blocked('CORRUPT_ODOMETRY')
            sample = dict(truth)
            sample.update(row['vehicle_state'])
            # Both channels were aligned above; retain the first for R14 schema.
            sample['odom_t'] = paired[ODOMETRY[0]]['t']
            samples.append(sample)
        return criterion.assess(samples, contract, evidence)
    except (KeyError, TypeError, ValueError, OverflowError):
        return blocked('MISSING_OR_MALFORMED_PAIR')
