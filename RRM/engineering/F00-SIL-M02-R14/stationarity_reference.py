"""Offline proposal only. Never imported by the runtime observer.

Callers must supply externally reviewed limits and conservative truth uncertainty
bounds (including frame and time registration errors). Synthetic acceptance here
neither qualifies those inputs nor releases any runtime observation.
"""
import math


def assess(samples, contract, evidence):
    """Classify sampled truth over a specified window; unresolved is fail-closed."""
    def result(status, reason):
        return {'status': status, 'reason': reason,
                'runtime_release': False, 'observer_policy_changed': False}

    unresolved = lambda why: result('UNRESOLVED', why)
    try:
        keys = ('duration_s', 'max_gap_s', 'max_alignment_s', 'max_state_age_s',
                'max_displacement_m', 'max_speed_m_s')
        limits = {k: contract[k] for k in keys}
        if any(type(v) not in (int, float) or not math.isfinite(v) or v < 0
               for v in limits.values()):
            return unresolved('INVALID_CONTRACT')
        if limits['duration_s'] <= 0 or limits['max_gap_s'] <= 0:
            return unresolved('INVALID_CONTRACT')
        if not isinstance(contract['basis'], str) or not contract['basis'].strip():
            return unresolved('UNJUSTIFIED_CONTRACT')
        for key in ('independent_truth', 'same_vehicle', 'frame_registered',
                    'clock_registered', 'uncertainty_includes_registration'):
            if evidence[key] is not True:
                return unresolved('UNVERIFIED_' + key.upper())
        if evidence['contradiction'] is not False:
            return unresolved('CONTRADICTORY_EVIDENCE')
        if not samples or len(samples) < 2:
            return unresolved('MISSING_TRUTH_WINDOW')
        for s in samples:
            values = [s[k] for k in ('t', 'odom_t', 'state_t', 'position_error_m', 'speed_error_m_s')]
            for key in ('position', 'velocity'):
                if len(s[key]) != 3:
                    return unresolved('MALFORMED_TRUTH')
                values += list(s[key])
            if any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
                return unresolved('NONFINITE_OR_MALFORMED_TRUTH')
            if s['position_error_m'] < 0 or s['speed_error_m_s'] < 0:
                return unresolved('INVALID_UNCERTAINTY')
            if s['armed'] is not False or s['connected'] is not True or s['landed_state'] != 1:
                return unresolved('UNSAFE_OR_UNKNOWN_VEHICLE_STATE')
            if abs(s['t'] - s['odom_t']) > limits['max_alignment_s']:
                return unresolved('UNALIGNED_ODOMETRY')
            if not 0 <= s['t'] - s['state_t'] <= limits['max_state_age_s']:
                return unresolved('STALE_OR_FUTURE_VEHICLE_STATE')
        times = [s['t'] for s in samples]
        if any(b <= a or b-a > limits['max_gap_s'] for a, b in zip(times, times[1:])):
            return unresolved('STALE_OR_NONPROGRESSING_TRUTH')
        if times[-1] - times[0] < limits['duration_s']:
            return unresolved('INSUFFICIENT_DURATION')
        first = samples[0]
        uncertain = False
        moving = False
        for s in samples:
            displacement = math.dist(first['position'], s['position'])
            # Conservative norm bounds; independent errors are not cancelled.
            error = first['position_error_m'] + s['position_error_m']
            speed = math.hypot(*s['velocity'])
            for value, uncertainty, limit in (
                (displacement, error, limits['max_displacement_m']),
                (speed, s['speed_error_m_s'], limits['max_speed_m_s'])):
                moving |= max(0, value-uncertainty) > limit
                uncertain |= value+uncertainty > limit
        if moving:
            return result('MOTION_SUPPORTED', 'TRUTH_LOWER_BOUND_EXCEEDS_CONTRACT')
        if uncertain:
            return unresolved('UNCERTAINTY_OVERLAPS_LIMIT')
        return result('STATIONARY_WITHIN_CONTRACT', 'SAMPLED_TRUTH_UPPER_BOUNDS_WITHIN_LIMITS')
    except (KeyError, TypeError, ValueError, OverflowError):
        return unresolved('MISSING_OR_MALFORMED_INPUT')
