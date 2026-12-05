"""Passive startup health evidence. Emits no ROS command or release."""
import argparse
import json
from math import isfinite
from time import monotonic


SIGNALS = ("monitor", "escalation", "clock", "odometry", "trajectory_service", "mavros", "ground")


class StartupWatch:
    def __init__(self, start, startup_s, freshness_s, duration_s):
        if not isfinite(start) or not all(
            isfinite(x) and x > 0 for x in (startup_s, freshness_s, duration_s)
        ) or not freshness_s < startup_s < duration_s:
            raise ValueError("require finite positive freshness < startup < duration")
        self.start, self.last_time = start, start
        self.startup_s, self.freshness_s, self.duration_s = startup_s, freshness_s, duration_s
        self.state = "PRE_OPERATIONAL"
        self.reason = "waiting_for_dependencies"
        self.receipts = {}
        self.stamps = {}

    def stop(self, reason):
        if self.state != "STOP_REQUIRED":
            self.state, self.reason = "STOP_REQUIRED", reason

    def tick(self, now):
        if self.state == "STOP_REQUIRED":
            return
        if not isfinite(now) or now < self.last_time:
            return self.stop("invalid_monotonic_time")
        self.last_time = now
        elapsed = now - self.start
        if elapsed >= self.duration_s:
            return self.stop("observation_deadline")
        for name, (received, _) in self.receipts.items():
            if now - received >= self.freshness_s:
                return self.stop(f"stale_{name}")
        if elapsed >= self.freshness_s and not {"monitor", "escalation"} <= self.receipts.keys():
            return self.stop("missing_monitor_heartbeat")
        if self.state == "PRE_OPERATIONAL" and elapsed >= self.startup_s:
            return self.stop("startup_dependencies_deadline")

    def observe(self, now, name, good, *, unsafe=False, stamp=None):
        self.tick(now)
        if self.state == "STOP_REQUIRED":
            return
        if unsafe or (not good and (
            self.state == "HEALTH_OBSERVED" or self.receipts.get(name, (0, False))[1]
        )):
            return self.stop(f"unsafe_or_lost_{name}")
        if name in ("clock", "odometry"):
            if stamp <= 0:
                return
            prior = self.stamps.get(name, 0)
            if stamp < prior:
                return self.stop(f"regressed_{name}")
            if stamp == prior:
                return
            self.stamps[name] = stamp
        self.receipts[name] = (now, good)
        if all(self.receipts.get(signal, (0, False))[1] for signal in SIGNALS):
            self.state, self.reason = "HEALTH_OBSERVED", "fresh_dependencies"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("startup-s", "freshness-s", "duration-s"):
        parser.add_argument(f"--{name}", type=float, required=True)
    args = parser.parse_args()
    watch = StartupWatch(monotonic(), args.startup_s, args.freshness_s, args.duration_s)

    import os
    import rclpy
    from mavros_msgs.msg import ExtendedState, State
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import Bool, String

    if (os.environ.get("ROS_DOMAIN_ID"), os.environ.get("ROBOT_NAME")) != ("1", "robot_1"):
        parser.error("expected robot_1 on ROS domain 1")
    monitor = "/robot_1/behavior/drone_safety_monitor"
    mavros = "/robot_1/interface/mavros"
    service = "/robot_1/trajectory_controller/set_trajectory_mode"
    waiting = {"waiting_for_state", "waiting_for_clock", "pause_pending"}

    def ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def report():
        print(json.dumps({"monotonic": monotonic(), "state": watch.state, "reason": watch.reason}),
              flush=True)

    bindings = (
        (String, monitor + "/state_health_reason",
         lambda m: watch.observe(monotonic(), "monitor", m.data == "healthy",
                                 unsafe=m.data not in waiting | {"healthy"})),
        (Bool, monitor + "/pause_escalation_required",
         lambda m: watch.observe(monotonic(), "escalation", not m.data, unsafe=m.data)),
        (Clock, "/clock", lambda m: watch.observe(monotonic(), "clock", True, stamp=ns(m.clock))),
        (Odometry, "/robot_1/odometry_conversion/odometry",
         lambda m: watch.observe(monotonic(), "odometry", True, stamp=ns(m.header.stamp))),
        (State, mavros + "/state",
         lambda m: watch.observe(monotonic(), "mavros", m.connected and not m.armed, unsafe=m.armed)),
        (ExtendedState, mavros + "/extended_state",
         lambda m: watch.observe(monotonic(), "ground", m.landed_state == 1,
                                 unsafe=m.landed_state not in (0, 1))),
    )
    rclpy.init(args=[])
    node = rclpy.create_node("rrm_r73_startup_watch", enable_rosout=False,
                             start_parameter_services=False, use_global_arguments=False)
    try:
        for kind, topic, callback in bindings:
            node.create_subscription(kind, topic, callback, qos_profile_sensor_data)
        report()
        next_report = monotonic()
        while rclpy.ok() and watch.state != "STOP_REQUIRED":
            rclpy.spin_once(node, timeout_sec=min(0.05, args.freshness_s / 4))
            now = monotonic()
            if now >= next_report:
                types = dict(node.get_service_names_and_types()).get(service, [])
                count = node.count_services(service)
                watch.observe(now, "trajectory_service",
                              count == 1 and types == ["airstack_msgs/srv/TrajectoryMode"],
                              unsafe=count > 1 or bool(types and types != ["airstack_msgs/srv/TrajectoryMode"]))
                report()
                next_report = now + min(0.25, args.freshness_s / 3)
            watch.tick(now)
    finally:
        watch.stop("observer_ended")
        report()
        node.destroy_node()
        rclpy.try_shutdown()
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
