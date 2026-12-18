"""Limit AirStack tracking errors on the forward-looking AirSim vehicle."""

import math

import numpy as np


def local_obstacles(points, position):
    # Store nearby map coordinates. Recheck relative to current pose at PID rate.
    delta = points - position
    return points[np.einsum("ij,ij->i", delta, delta) < 16.0]


def limit_tracking(position, target, heading, obstacles, fresh, speed):
    """Limit the PID setpoint along the requested segment. Never steer around MIGHTY."""
    delta = target - position
    distance = float(np.linalg.norm(delta))
    if distance < 1e-4:
        return position, heading, "hold"
    yaw = heading
    if math.hypot(*delta[:2]) > 0.18:
        error = math.remainder(math.atan2(delta[1], delta[0]) - heading, math.tau)
        yaw += max(-0.55, min(0.55, error))
        if abs(error) > math.radians(30):
            return position, yaw, "turn"
    if not fresh:
        return position, yaw, "stale"
    direction = delta / distance
    # Position-only PID has a gain of 1/s. A distant trajectory replacement
    # otherwise requests up to 3 m/s on each horizontal axis.
    step = min(distance, speed)
    if len(obstacles):
        rel = obstacles - position
        along = rel @ direction
        radial2 = np.einsum("ij,ij->i", rel, rel) - along**2
        # A 0.6 m measured rotor reach plus map and tracking uncertainty.
        radius = 1.05
        hits = (along > 0) & (radial2 < radius**2)
        if np.any(hits):
            free = np.min(along[hits] - np.sqrt(radius**2 - radial2[hits]))
            # Leave braking distance before entering the inflated cells.
            step = min(step, max(0.0, float(free) * 0.7))
    status = "brake" if step < min(speed, distance) else "track"
    return position + direction * step, yaw, status


def rotate_to_map(body, q):
    axis = np.array([q.x, q.y, q.z])
    cross = 2 * np.cross(axis, body)
    return body + q.w * cross + np.cross(axis, cross)


def damp_approach(position, target, velocity, obstacles):
    """Resist closing speed before a turn or descent carries the Iris into a surface."""
    command = target - position
    # Keep blind vertical travel slow relative to horizontal camera motion.
    command[2] = np.clip(command[2], -0.45, 0.55)
    if not len(obstacles):
        return position + command, False
    speed = float(np.linalg.norm(velocity))
    if speed < 0.1:
        return position + command, False
    direction = velocity / speed
    rel = obstacles - position
    along = rel @ direction
    radial2 = np.einsum("ij,ij->i", rel, rel) - along**2
    radius = 1.15
    approaching = (along > 0) & (radial2 < radius**2)
    if not np.any(approaching):
        return position + command, False
    remaining = np.min(along[approaching] - np.sqrt(radius**2 - radial2[approaching]))
    # Account for acquisition and controller lag plus stopping at 1 m/s^2.
    if remaining > 0.35 * speed + 0.5 * speed**2:
        return position + command, False
    closing = float(command @ direction)
    if closing >= 0:
        # The PID takes a position error in metres as its velocity reference.
        # Oppose actual motion, even when a new yaw target asks for a hold.
        command -= direction * (closing + min(0.45, 0.65 * speed))
        return position + command / max(1.0, float(np.linalg.norm(command))), True
    return position + command, False


def near_returns(camera_points, position, q):
    """Transform imminent returns before the next mapper publish.

    The Iris left optical frame has x right, y down and z forward. Its
    mounting offset in base_link is (0.4, 0.06, 0) metres.
    """
    points = camera_points[camera_points[:, 2] < 3.0]
    body = np.column_stack((points[:, 2] + 0.4, 0.06 - points[:, 0], -points[:, 1]))
    return position + rotate_to_map(body, q)
