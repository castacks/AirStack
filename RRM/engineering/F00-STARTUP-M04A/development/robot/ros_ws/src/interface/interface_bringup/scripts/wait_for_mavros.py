#!/usr/bin/env python3
"""Proposed one-shot launch dependency gate; never writes vehicle state.

This RRM copy is a review candidate, not installed or authorized for runtime.
Default native-guard behavior is unchanged; launch deferral is opt-in.
"""
import json
import math
import time


def services_ready(required, observed):
    if any(name in observed and observed[name] != types for name, types in required.items()):
        raise ValueError('SERVICE_TYPE_MISMATCH')
    return all(observed.get(name) == types for name, types in required.items())


class DependencyGate:
    """Receipt-steady-clock policy; no source-header clock assumptions/reset."""
    def __init__(self, origin_ns, timeout_ns):
        if type(origin_ns) is not int or origin_ns < 0:
            raise ValueError('nonnegative monotonic origin required')
        if type(timeout_ns) is not int or timeout_ns <= 0:
            raise ValueError('explicit positive bounded wait budget required')
        self.origin = self.last = origin_ns
        self.timeout = timeout_ns
        self.state_at = self.ground_at = None
        self.connected = self.armed = False
        self.landed = 0
        self.result = None

    def _time(self, now):
        if self.result is not None:
            return False
        if type(now) is not int or now < self.last:
            self.result = 'CLOCK_ORDER_ERROR'
            return False
        self.last = now
        # Exact boundary fails even if a dependency arrives in that callback.
        if now-self.origin >= self.timeout:
            self.result = 'DEPENDENCY_DEADLINE'
            return False
        return True

    def state(self, now, connected, armed):
        if not self._time(now):
            return
        if type(connected) is not bool or type(armed) is not bool:
            self.result = 'INVALID_STATE'
            return
        self.state_at, self.connected, self.armed = now, connected, armed
        if armed:
            self.result = 'UNSAFE_EVIDENCE'

    def ground(self, now, landed):
        if not self._time(now):
            return
        if type(landed) is not int or landed not in range(5):
            self.result = 'INVALID_GROUND_STATE'
            return
        self.ground_at, self.landed = now, landed
        if landed in (2, 3, 4):
            self.result = 'UNSAFE_EVIDENCE'

    def check(self, now, services_ready):
        if not self._time(now):
            return self.result
        if type(services_ready) is not bool:
            self.result = 'INVALID_SERVICE_READINESS'
            return self.result
        fresh = (self.state_at is not None and self.ground_at is not None and
                 0 <= now-self.state_at <= 500_000_000 and
                 0 <= now-self.ground_at <= 500_000_000)
        if fresh and self.connected and not self.armed and self.landed == 1 and services_ready:
            self.result = 'DEPENDENCIES_READY'
        return self.result


def main():
    # Imports deferred so the actual policy can be unit tested without ROS.
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from mavros_msgs.msg import State, ExtendedState

    rclpy.init()
    node = rclpy.create_node('interface_startup_dependencies', enable_rosout=False,
                            start_parameter_services=False)
    try:
        timeout = node.declare_parameter('timeout_s', 0.0).value
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('timeout_s must be explicitly configured, finite and positive')
        gate = DependencyGate(time.monotonic_ns(), max(1, int(timeout*1_000_000_000)))
        state_sub = node.create_subscription(State, 'mavros/state',
            lambda m: gate.state(time.monotonic_ns(), m.connected, m.armed),
            qos_profile_sensor_data)
        ground_sub = node.create_subscription(ExtendedState, 'mavros/extended_state',
            lambda m: gate.ground(time.monotonic_ns(), m.landed_state),
            qos_profile_sensor_data)
        required = {node.resolve_service_name('mavros/setpoint_raw/get_parameters'):
                    ['rcl_interfaces/srv/GetParameters'],
                    node.resolve_service_name('mavros/setpoint_raw/set_parameters'):
                    ['rcl_interfaces/srv/SetParameters']}
        while rclpy.ok() and gate.result is None:
            rclpy.spin_once(node, timeout_sec=0.05)
            services = dict(node.get_service_names_and_types())
            gate.check(time.monotonic_ns(), services_ready(required, services))
        print(json.dumps({'startup_dependency_gate': gate.result or 'INTERRUPTED',
                          'elapsed_monotonic_ns': time.monotonic_ns()-gate.origin}), flush=True)
        return 0 if gate.result == 'DEPENDENCIES_READY' else 2
    except Exception as error:
        print(json.dumps({'startup_dependency_gate': 'ERROR', 'error': str(error)}), flush=True)
        return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
