"""AirStack flight constraints for RAVEN's map-frame routes."""

import itertools
import math


def constrain(poses, minimum, maximum):
    if not poses or not all(math.isfinite(c) for p in poses for c in (p.x, p.y, p.z)):
        return False
    for point in poses:
        point.z = max(minimum, min(maximum, point.z))
    return True


def face_motion(waypoints, yaw, rate):
    """Keep the forward RGB-D camera looking along the planned trajectory.

    MIGHTY's sampled XYZ trajectories can carry all-zero yaw. Preserve the
    dynamics and interpolate the shortest turn using the segment duration.
    """
    for a, b in itertools.pairwise(waypoints):
        a.yaw = yaw
        dx, dy, dz = (getattr(b.position, k) - getattr(a.position, k) for k in "xyz")
        if math.hypot(dx, dy) < 1e-4:
            continue
        dt = math.hypot(dx, dy, dz) / max(0.1, (a.velocity + b.velocity) * 0.5)
        delta = math.remainder(math.atan2(dy, dx) - yaw, math.tau)
        yaw += max(-rate * dt, min(rate * dt, delta))
    if waypoints:
        waypoints[-1].yaw = yaw


def yaw_change(previous, current):
    """AirSim reports NED yaw, positive rotation in ROS map is counterclockwise."""
    return math.remainder(previous - current, math.tau)


SCAN_SECONDS = 30.0


def scan_reference(seconds, turn):
    """Yaw relative to the initial pose, in radians. Limit tracking error."""
    return min(
        math.tau + math.radians(20),
        seconds * math.tau / SCAN_SECONDS,
        turn + math.radians(8),
    )


def scan_complete(seconds, turn):
    return seconds >= SCAN_SECONDS and turn >= math.tau


def start_correction(actual, start):
    """Correct takeoff drift via AirStack before scoring. NED error to ENU metres."""
    north, east, down = (goal - pos for goal, pos in zip(start, actual))
    gain = min(1.0, 0.65 / max(1.0e-6, math.hypot(north, east, down)))
    return gain * east, gain * north, -gain * down
