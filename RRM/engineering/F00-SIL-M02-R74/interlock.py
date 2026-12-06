"""Launch-owned R74 watcher and one-shot M04A/native handoff."""
import json
import os
from pathlib import Path
from time import monotonic

from launch.actions import OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.logging import get_logger

from startup_watch import StartupWatch


class Watcher:
    def __init__(self):
        import rclpy
        from mavros_msgs.msg import ExtendedState, State
        from nav_msgs.msg import Odometry
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rosgraph_msgs.msg import Clock
        from std_msgs.msg import Bool, String

        monitor = "/robot_1/behavior/drone_safety_monitor"
        mavros = "/robot_1/interface/mavros"
        self.service = "/robot_1/trajectory_controller/set_trajectory_mode"
        self.watch = StartupWatch(monotonic(), *(
            float(os.environ[f"RRM_R74_{key}_S"]) for key in ("STARTUP", "FRESHNESS", "DURATION")
        ))
        self.pins = json.loads(os.environ["RRM_R74_MONITOR_GIDS"])
        if set(self.pins) != {"monitor", "escalation"} or any(
            not isinstance(gid, str) or len(bytes.fromhex(gid)) not in (16, 24)
            for gid in self.pins.values()
        ) or len(set(self.pins.values())) != 2:
            raise ValueError("two distinct explicitly bound monitor publisher GIDs required")
        self.pins = {key: bytes.fromhex(value).hex() for key, value in self.pins.items()}
        self.context = Context()
        rclpy.init(args=[], context=self.context)
        self.node = rclpy.create_node("rrm_r74_interlock", context=self.context,
                                     use_global_arguments=False, enable_rosout=False,
                                     start_parameter_services=False)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        waiting = {"waiting_for_state", "waiting_for_clock", "pause_pending"}
        bindings = (
            ("monitor", String, monitor + "/state_health_reason",
             lambda m: (m.data == "healthy", m.data not in waiting | {"healthy"}, None)),
            ("escalation", Bool, monitor + "/pause_escalation_required",
             lambda m: (not m.data, m.data, None)),
            ("clock", Clock, "/clock", lambda m: (True, False, self.ns(m.clock))),
            ("odometry", Odometry, "/robot_1/odometry_conversion/odometry",
             lambda m: (True, False, self.ns(m.header.stamp))),
            ("mavros", State, mavros + "/state",
             lambda m: (m.connected and not m.armed, m.armed, None)),
            ("ground", ExtendedState, mavros + "/extended_state",
             lambda m: (m.landed_state == 1, m.landed_state not in (0, 1), None)),
        )
        self.topics = {name: topic for name, _, topic, _ in bindings}
        for name, kind, topic, classify in bindings:
            self.node.create_subscription(
                kind, topic, self.callback(name, classify),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            )

    @staticmethod
    def ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def publisher_matches(self, name):
        endpoints = self.node.get_publishers_info_by_topic(self.topics[name])
        if not endpoints:
            return False
        if len(endpoints) != 1:
            self.watch.stop(f"multiple_publishers_{name}")
            return False
        endpoint = endpoints[0]
        gid = bytes(endpoint.endpoint_gid).hex()
        if endpoint.node_name == "_NODE_NAME_UNKNOWN_" or endpoint.node_namespace == "_NODE_NAMESPACE_UNKNOWN_":
            return False
        if name in ("monitor", "escalation") and (
            endpoint.node_name != "drone_safety_monitor" or
            endpoint.node_namespace != "/robot_1/behavior/drone_safety_monitor"
        ):
            self.watch.stop(f"wrong_monitor_owner_{name}:{endpoint.node_namespace}/{endpoint.node_name}")
            return False
        if self.pins.setdefault(name, gid) != gid:
            self.watch.stop(f"publisher_changed_{name}")
            return False
        return True

    def callback(self, name, classify):
        def receive(message):
            if self.publisher_matches(name):
                good, unsafe, stamp = classify(message)
                self.watch.observe(monotonic(), name, good, unsafe=unsafe, stamp=stamp)
        return receive

    def sample(self, *, drain=True):
        if not self.context.ok():
            self.watch.stop("watcher_context_lost")
        if drain and self.watch.state != "STOP_REQUIRED":
            for _ in range(16):
                self.executor.spin_once(timeout_sec=0)
        if self.watch.state != "STOP_REQUIRED":
            types = dict(self.node.get_service_names_and_types()).get(self.service, [])
            count = self.node.count_services(self.service)
            correct = types == ["airstack_msgs/srv/TrajectoryMode"]
            self.watch.observe(monotonic(), "trajectory_service", count == 1 and correct,
                               unsafe=count > 1 or bool(types and not correct))
            for name in self.watch.receipts.keys() & self.topics.keys():
                if not self.publisher_matches(name):
                    self.watch.stop(f"publisher_missing_{name}")
        self.watch.tick(monotonic())
        return self.watch.state

    def close(self):
        self.watch.stop("watcher_closed")
        self.executor.shutdown(timeout_sec=0)
        self.node.destroy_node()
        self.context.try_shutdown()


class Interlock:
    def __init__(self, gate, native, watcher_factory=Watcher):
        # Consumes this PD-bound episode even if watcher setup or dependencies fail.
        directory = Path(os.environ["RRM_R74_EPISODE_DIR"])
        with (directory / "startup-consumed").open("x", encoding="ascii") as marker:
            marker.write("RRM-C001-F00 M02-SIL-R74\n")
            marker.flush()
            os.fsync(marker.fileno())
        self.watcher = watcher_factory()
        self.gate, self.native = gate, native
        self.gate_issued = self.native_issued = self.stopped = False
        self.log = get_logger("rrm.r74")

    def stop(self, reason):
        if not self.stopped:
            self.stopped = True
            self.log.error(f"STOP_REQUIRED {reason}; no restart or native release")

    def healthy(self):
        if self.stopped:
            return False
        try:
            state = self.watcher.sample()
        except Exception as error:
            self.stop(f"watcher_failed: {error}")
            return False
        if state == "STOP_REQUIRED":
            self.stop(self.watcher.watch.reason)
        return state == "HEALTH_OBSERVED"

    def poll(self, _context):
        ready = self.healthy()
        actions = []
        if ready and not self.gate_issued:
            self.gate_issued = True
            self.log.info("fresh watcher evidence; releasing M04A once")
            actions.append(self.gate)
        if not self.stopped:
            actions.append(TimerAction(period=0.05, actions=[OpaqueFunction(function=self.poll)]))
        return actions

    def gate_exit(self, event, _context):
        if self.stopped or not self.gate_issued or self.native_issued:
            return []
        if event.returncode != 0 or not self.healthy():
            self.stop("M04A failure or watcher unavailable at native admission")
            return []
        self.native_issued = True
        self.log.info("M04A passed and watcher fresh; releasing native once")
        return [self.native]

    def shutdown(self, _event, _context):
        self.stop("launch shutting down")
        self.watcher.close()
        return []

    def actions(self):
        return [
            RegisterEventHandler(OnProcessExit(target_action=self.gate, on_exit=self.gate_exit)),
            RegisterEventHandler(OnProcessExit(target_action=self.native,
                                               on_exit=lambda *_: self.stop("native exited"))),
            RegisterEventHandler(OnShutdown(on_shutdown=self.shutdown)),
            OpaqueFunction(function=self.poll),
        ]
