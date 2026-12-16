"""
gossip_node.py — ROS 2 gossip-protocol coordination layer.

Each robot publishes its PeerProfile to /gossip/peers at 1 Hz (wall-clock,
unaffected by sim time). A new waypoint triggers an immediate extra publish.
"""

import copy
import faulthandler
import os
import threading
import time
import traceback
import yaml

import rclpy
from rclpy.node import Node
from rclpy.clock import ROSClock
from rclpy.serialization import serialize_message, deserialize_message
from std_msgs.msg import String
from coordination_msgs.msg import SemanticVoxelMap
from coordination_bringup.map_stream import MapStream
from coordination_bringup.semantic_delta import encode_delta
from coordination_bringup.map_snapshot import read_snapshot, write_received_snapshot
import json
from rosgraph_msgs.msg import Clock
from coordination_bringup.bandwidth import BandwidthRecorder, completed_only_payload
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
import rosidl_runtime_py.utilities as rosidl_utils

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64
from coordination_msgs.msg import PeerProfile as PeerProfileMsg
from coordination_msgs.msg import CoverageGrid

from coordination_bringup.peer_profile import PeerProfile
from coordination_bringup.frame_utils import (
    gps_to_enu, heading_to_quat, transform_marker_array, transform_point_cloud2,
)
from coordination_bringup.comms_model import should_accept, MAX_RELAY_HOPS, COMMS_RANGE_M

from visualization_msgs.msg import MarkerArray
from sensor_msgs.msg import PointCloud2


PEER_STALE_S = 10.0        # no PeerProfile from a peer for this long → log STALE
PEER_LOG_PERIOD_S = 5.0    # period of the periodic connectivity heartbeat line

# rayfronts publishes voxels_sim/all in RDF (right-down-forward, camera-optical);
# raven converts it to FLU as [rdf_z, -rdf_x, -rdf_y] (raven_nav_node _vox_all_cb).
# That swap is a pure rotation; this is its quaternion (x, y, z, w). Payloads
# flagged `rotate_rdf_to_flu` get R(q)·p applied before the boot translation so
# the gossiped cloud lands in global ENU like every other payload.
_RDF_TO_FLU_QUAT = (-0.5, 0.5, -0.5, 0.5)

# BEST_EFFORT/VOLATILE: gossip is lossy-by-design. RELIABLE over the
# LARGE_DATA (TCP) transport back-pressured the ddsrouter under load and
# collapsed the whole mesh (SAMPLE_LOST storm); best-effort + lifetime=0 on the
# GCS markers keeps the last state instead.
GOSSIP_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)

# RELIABLE + TRANSIENT_LOCAL so late-joining planners get the full snapshot;
# depth >= fleet size (KEEP_LAST replays across all peers on the topic).
REGISTRY_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)


class GossipNode(Node):

    def __init__(self):
        super().__init__("gossip_node")

        self.declare_parameter("robot_name", os.environ.get("ROBOT_NAME", "unknown_robot"))
        self.declare_parameter("publish_rate", 1.0)
        self.declare_parameter("payload_topics_config", "")

        self._robot_name = self.get_parameter("robot_name").get_parameter_value().string_value
        publish_rate = self.get_parameter("publish_rate").get_parameter_value().double_value
        payload_config_path = self.get_parameter("payload_topics_config").get_parameter_value().string_value

        self._profile = PeerProfile(robot_name=self._robot_name)

        # Boot pose: set on first valid GPS fix + first heading.
        # Used to transform payload data from local odom → global ENU before broadcast.
        self._boot_pos: tuple | None = None   # (bx, by, bz) ENU metres
        self._boot_quat: tuple | None = None  # (qx, qy, qz, qw)

        self._registry: dict[str, PeerProfileMsg] = {}
        self._registry_lock = threading.Lock()

        self._peer_inbox: dict[str, PeerProfileMsg] = {}
        self._peer_inbox_lock = threading.Lock()

        # per-origin last accepted stamp (ns); stamp-based so it survives restarts
        self._seen_stamp_ns: dict[str, int] = {}
        self._payload_cache: dict[str, object] = {}
        self._payload_names: dict[str, str] = {}  # topic → short name (last path segment)
        self._payload_rotations: dict[str, tuple] = {}  # topic → pre-translation quat, or None
        self._payload_min_interval: dict[str, float] = {}  # topic → min send interval s (0 = every tick)
        self._payload_last_sent: dict[str, tuple] = {}  # topic → (content_key, last_monotonic_s)
        self._payload_subs: list = []
        self._semantic_map_sharing = os.getenv('RAVEN_SEMANTIC_MAP_SHARING', 'false').lower() == 'true'
        self._bandwidth = (BandwidthRecorder(f'/tmp/gossip_bandwidth_{self._robot_name}.jsonl', self._robot_name)
                           if os.getenv('GOSSIP_MEASURE_BYTES', 'false').lower() == 'true' else None)
        self._sim_ns = None
        self._map_stream = None
        self._map_stream_revisions = {}
        self._map_file_revision = None
        self._map_fusion_acks = {}
        self._map_ack_condition = threading.Condition()
        if self._semantic_map_sharing:
            self._map_ack_sub = self.create_subscription(String,
                f'/{self._robot_name}/coordination/semantic_voxel_map_ack', self._on_map_fusion_ack, 10)
            self._map_stream = MapStream(self._receive_stream_map, self._record_map_bytes,
                self._map_peer_allowed, port=int(os.getenv('RAVEN_MAP_STREAM_PORT', '17877')), encode=encode_delta, diagnostic=self._diag)
            self._map_poll_timer = self.create_timer(.5, self._poll_map_snapshot, clock=ROSClock())
        self._ray_stream = None
        self._ray_file_revision = None
        self._ray_fusion_acks = {}
        self._ray_ack_condition = threading.Condition()
        if os.getenv('RAVEN_RAW_RAY_DELTA', 'false').lower() == 'true':
            if os.getenv('RAVEN_SHARE_RAW_RAYS', 'false').lower() != 'true':
                raise ValueError('raw ray delta requires raw ray sharing')
            from coordination_bringup.ray_delta import RayDeltaReceiver, encode_delta as encode_ray_delta
            self._ray_receiver = RayDeltaReceiver(self._map_peer_allowed, self._apply_stream_rays)
            self._ray_ack_sub = self.create_subscription(String,
                f'/{self._robot_name}/coordination/raw_ray_ack', self._on_ray_fusion_ack, 10)
            self._ray_stream = MapStream(self._ray_receiver, self._record_ray_bytes,
                self._map_peer_allowed, port=int(os.getenv('RAVEN_RAY_STREAM_PORT', '17878')),
                interval=.2, encode=encode_ray_delta, protocol='raven-raw-ray-delta-v1', diagnostic=self._diag)
            self._ray_poll_timer = self.create_timer(.2, self._poll_ray_snapshot, clock=ROSClock())
        if self._bandwidth:
            self._clock_sub = self.create_subscription(Clock, '/clock', self._on_sim_clock, SENSOR_QOS)

        self._coverage_topic = None

        if payload_config_path:
            self._setup_payload_subscriptions(payload_config_path)

        self._navsat_sub = self.create_subscription(
            NavSatFix,
            f"/{self._robot_name}/interface/mavros/global_position/raw/fix",
            self._on_navsat,
            SENSOR_QOS,
        )
        self._compass_sub = self.create_subscription(
            Float64,
            f"/{self._robot_name}/interface/mavros/global_position/compass_hdg",
            self._on_compass,
            SENSOR_QOS,
        )
        self._path_sub = self.create_subscription(
            Path,
            f"/{self._robot_name}/global_plan",
            self._on_global_plan,
            SENSOR_QOS,
        )
        self._peer_sub = self.create_subscription(
            PeerProfileMsg,
            "/gossip/peers",
            self._on_peer_msg,
            GOSSIP_QOS,
        )

        self._gossip_pub = self.create_publisher(PeerProfileMsg, "/gossip/peers", GOSSIP_QOS)
        self._registry_pub = self.create_publisher(
            PeerProfileMsg,
            f"/{self._robot_name}/coordination/peer_registry",
            REGISTRY_QOS,
        )

        period = 1.0 / max(publish_rate, 0.01)
        self._publish_timer = self.create_timer(period, self._publish_tick, clock=ROSClock())
        self._drain_timer = self.create_timer(0.2, self._drain_peer_inbox, clock=ROSClock())

        # Peer-freshness watchdog: log when this robot stops hearing each peer
        # (tee'd to /tmp/gossip_<robot>.log so mission log collection grabs it).
        self._peer_last_rx: dict[str, float] = {}
        self._peer_stale: set[str] = set()
        self._last_peer_summary = 0.0
        try:
            self._diag_file = open(f"/tmp/gossip_{self._robot_name}.log", "a", buffering=1)
        except Exception:
            self._diag_file = None
        self._stall_dump_timeout = float(os.getenv('GOSSIP_STALL_DUMP_S', '0'))
        self._arm_stall_dump()
        self._watchdog_timer = self.create_timer(2.0, self._peer_watchdog, clock=ROSClock())

        # Record the comms-model configuration up front so a run's radius / relay
        # setting is recoverable from the log alone — it otherwise lives only in
        # the hardcoded comms_model.py source and is lost once the run is over.
        self._diag(f"CONFIG comms_range_m={COMMS_RANGE_M:.1f} max_relay_hops={MAX_RELAY_HOPS} "
                   f"num_robots={os.environ.get('NUM_ROBOTS', '?')} robot={self._robot_name} "
                   f"publish_rate={publish_rate:.2f} stall_dump_s={self._stall_dump_timeout}")

        self.get_logger().info(
            f"GossipNode started for '{self._robot_name}' "
            f"(comms range={COMMS_RANGE_M:.0f} m, relay_hops={MAX_RELAY_HOPS}, "
            f"publish_rate={publish_rate:.1f} Hz, {len(self._payload_cache)} payload topic(s))"
        )

    def _setup_payload_subscriptions(self, config_path: str) -> None:
        """Parse gossip_payloads.yaml and subscribe to each listed topic.

        Topics that haven't published yet simply contribute no payload on that tick.
        """
        try:
            with open(config_path, "r") as f:
                cfg = yaml.safe_load(f)
        except Exception as e:
            self.get_logger().warn(f"Could not load payload config '{config_path}': {e}")
            return

        for entry in cfg.get("payload_topics") or []:
            if entry.get('enabled_env') and os.getenv(entry['enabled_env'], 'false').lower() != 'true':
                continue
            topic_template = entry.get("topic", "")
            type_str = entry.get("type", "")
            if not topic_template or not type_str:
                continue

            topic = topic_template.replace("{robot_name}", self._robot_name)
            # Short human-readable name for the payload (the receiver dispatches on
            # it). Defaults to the last path segment, but an explicit `name:` is
            # required when the segment is ambiguous (e.g. '.../voxels_sim/all').
            self._payload_names[topic] = (
                entry.get("name") or topic_template.rstrip("/").split("/")[-1])
            if self._payload_names[topic] == 'shared_rays' and getattr(self, '_ray_stream', None):
                continue  # atomic local handoff; raw rows never enter gossip
            if self._payload_names[topic] == 'semantic_voxel_map' and self._map_stream:
                continue  # read atomic local file; never subscribe to the full map over DDS
            if self._payload_names[topic] == "explored_area_coverage":
                self._coverage_topic = topic
            # Payloads already in the local map ENU frame need translation only
            # (rotation None). RDF clouds (rayfronts voxels_sim) need the RDF→FLU
            # rotation applied before that translation.
            self._payload_rotations[topic] = (
                _RDF_TO_FLU_QUAT if entry.get("rotate_rdf_to_flu") else None)
            # Opt-in throttle: a payload with min_interval_s > 0 is attached only
            # when its content changed AND that interval has elapsed (heavy
            # viz-only clouds). Unset = attached every tick as before.
            self._payload_min_interval[topic] = float(entry.get("min_interval_s", 0.0))

            try:
                msg_class = rosidl_utils.get_message(type_str)
            except Exception as e:
                self.get_logger().warn(f"Unknown payload type '{type_str}': {e}")
                continue

            self._payload_cache[topic] = None

            def _make_callback(t):
                def cb(msg):
                    if self._payload_names[t] == 'semantic_voxel_map' and self._map_stream:
                        self._map_stream.snapshot(serialize_message(msg))
                        return
                    stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
                    if stamp is None:
                        stamp = self.get_clock().now().to_msg()
                    self._payload_cache[t] = (msg, stamp)
                return cb

            sub = self.create_subscription(msg_class, topic, _make_callback(topic), SENSOR_QOS)
            self._payload_subs.append(sub)
            self.get_logger().info(f"Payload subscription: {topic} ({type_str})")

    def _on_navsat(self, msg: NavSatFix) -> None:
        if msg.status.status < 0:  # ignore NO_FIX so GPS never zeros out
            return
        self._profile.set_gps_from_navsat(msg)
        if self._boot_pos is None:
            self._boot_pos = gps_to_enu(msg.latitude, msg.longitude, msg.altitude)
            if self._boot_quat is None and self._profile.heading != 0.0:
                self._boot_quat = heading_to_quat(self._profile.heading)

    def _on_compass(self, msg: Float64) -> None:
        self._profile.set_heading(msg.data)
        if self._boot_pos is not None and self._boot_quat is None:
            self._boot_quat = heading_to_quat(msg.data)

    def _on_global_plan(self, msg: Path) -> None:
        self._profile.set_waypoint_from_path(msg)

    def _on_peer_msg(self, msg: PeerProfileMsg) -> None:
        if msg.robot_name == self._robot_name:
            return  # discard own messages echoed back from the gossip domain
        self._record_bytes('rx', msg)

        if self._boot_pos is not None:
            own = gps_to_enu(self._profile.gps_fix.latitude,
                             self._profile.gps_fix.longitude,
                             self._profile.gps_fix.altitude)
            if not should_accept(msg, own):
                return

        stamp = msg.gps_fix.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns <= self._seen_stamp_ns.get(msg.robot_name, -1):
            return
        self._seen_stamp_ns[msg.robot_name] = stamp_ns
        self._peer_last_rx[msg.robot_name] = time.monotonic()
        if self._map_stream:
            endpoint = PeerProfile.from_ros_msg(msg).get_payload_by_name('semantic_map_endpoint')
            if endpoint is not None:
                try:
                    self._map_stream.peer(msg.robot_name, json.loads(endpoint.data))
                except (ValueError, TypeError, KeyError):
                    self.get_logger().warn('invalid semantic map endpoint', throttle_duration_sec=10)

        if getattr(self, '_ray_stream', None):
            endpoint = PeerProfile.from_ros_msg(msg).get_payload_by_name('raw_ray_endpoint')
            if endpoint is not None:
                try:
                    self._ray_stream.peer(msg.robot_name, json.loads(endpoint.data))
                except (ValueError, TypeError, KeyError):
                    self.get_logger().warn('invalid raw ray endpoint', throttle_duration_sec=10)

        with self._peer_inbox_lock:
            self._peer_inbox[msg.robot_name] = msg

        if msg.relay_hops < MAX_RELAY_HOPS and self._boot_pos is not None:
            relay = copy.deepcopy(msg)
            relay.source = PeerProfileMsg.SOURCE_RELAYED
            relay.relay_hops = msg.relay_hops + 1
            relay.relay_lat = self._profile.gps_fix.latitude
            relay.relay_lon = self._profile.gps_fix.longitude
            relay.relay_alt = self._profile.gps_fix.altitude
            self._gossip_pub.publish(relay)
            self._record_bytes('tx', relay)

    def _drain_peer_inbox(self) -> None:
        with self._peer_inbox_lock:
            inbox = dict(self._peer_inbox)
            self._peer_inbox.clear()
        for msg in inbox.values():
            self._update_registry(msg)

    def _diag(self, line: str) -> None:
        if self._diag_file is None:
            return
        try:
            # epoch (t=) after the human timestamp so offline analysis can align
            # the gossip log to bag/odom epoch time without timezone guessing.
            self._diag_file.write(
                f"[{time.strftime('%Y-%m-%d %H:%M:%S')}] t={time.time():.2f} {line}\n")
        except Exception:
            pass

    def _own_enu(self):
        """Own ENU (x, y, z) from the latest GPS fix, or None before boot/GPS.
        z is logged because the range model is a 3-D sphere — without it the
        inter-robot distance behind a drop can't be recovered from the logs."""
        if self._boot_pos is None:
            return None
        try:
            return gps_to_enu(self._profile.gps_fix.latitude,
                              self._profile.gps_fix.longitude,
                              self._profile.gps_fix.altitude)
        except Exception:
            return None

    def _peer_watchdog(self) -> None:
        """Per-peer STALE/RECOVER transitions + a periodic connectivity heartbeat
        carrying this robot's own ENU position and each peer's last-heard age +
        UP/STALE state. With own_enu in both robots' heartbeats, the inter-robot
        distance behind every connect/drop is reconstructable from the logs alone
        (pair the two robots' HB lines by the logged epoch) — no bag needed."""
        if not self._peer_last_rx:
            return
        now = time.monotonic()
        matched = self._peer_sub.get_publisher_count()
        own = self._own_enu()
        own_s = (f"own_enu={own[0]:.1f},{own[1]:.1f},{own[2]:.1f}" if own
                 else "own_enu=?")
        for name in sorted(self._peer_last_rx):
            age = now - self._peer_last_rx[name]
            if age > PEER_STALE_S and name not in self._peer_stale:
                self._peer_stale.add(name)
                self.get_logger().warn(f"[gossip] peer {name} STALE — no PeerProfile for {age:.1f}s")
                self._diag(f"STALE   peer={name} silent_for={age:.1f}s {own_s} matched_writers={matched}")
            elif age <= PEER_STALE_S and name in self._peer_stale:
                self._peer_stale.discard(name)
                self.get_logger().info(f"[gossip] peer {name} RECOVERED")
                self._diag(f"RECOVER peer={name} {own_s} matched_writers={matched}")
        if now - self._last_peer_summary >= PEER_LOG_PERIOD_S:
            self._last_peer_summary = now
            peers = " ".join(
                f"{n}=age{now - self._peer_last_rx[n]:.0f}s,{'STALE' if n in self._peer_stale else 'UP'}"
                for n in sorted(self._peer_last_rx))
            self.get_logger().info(f"[gossip] heartbeat {own_s} {peers}")
            self._diag(f"HB {own_s} {peers} matched_writers={matched}")
            if self._map_stream:
                self._diag(f'MAPSTREAM endpoint={self._map_stream.endpoint()} '
                           f'local_revision={self._map_stream._revision} '
                           f'snapshot_bytes={len(self._map_stream._snapshot or b"")} '
                           f'errors={self._map_stream._last_error}')

    def _publish_tick(self) -> None:
        self._arm_stall_dump()
        self._publish_own()

    def _arm_stall_dump(self):
        """Optional diagnostic independent of the potentially blocked ROS executor.

        Each normal publish tick rearms the wall-clock timeout. A blocked
        callback then dumps all Python stacks into the collected gossip log;
        it neither restarts the node nor changes traffic or freshness rules.
        """
        if self._stall_dump_timeout > 0 and self._diag_file is not None:
            faulthandler.dump_traceback_later(
                self._stall_dump_timeout, repeat=True, file=self._diag_file)

    def _payload_due(self, topic, msg, interval) -> bool:
        """Throttle + on-change gate: attach only if the payload content changed
        since the last send AND >= interval seconds have elapsed. Content-hashed
        (rayfronts re-stamps every publish even when the map is unchanged)."""
        try:
            key = hash(bytes(msg.data))
        except Exception:
            key = None
        last_key, last_t = self._payload_last_sent.get(topic, (None, 0.0))
        now_t = time.monotonic()
        if key is not None and key == last_key:
            return False
        if now_t - last_t < interval:
            return False
        self._payload_last_sent[topic] = (key, now_t)
        return True

    def _publish_own(self) -> None:
        self._profile.clear_payloads()
        if getattr(self, '_ray_stream', None):
            self._profile.add_payload(String(data=json.dumps(self._ray_stream.endpoint())), name='raw_ray_endpoint')
        if self._map_stream:
            self._profile.add_payload(String(data=json.dumps(self._map_stream.endpoint())),
                                      name='semantic_map_endpoint')
        if self._boot_pos is not None:
            bx, by, bz = self._boot_pos
            # PX4/MAVROS odom frame is ENU-aligned regardless of drone heading —
            # only translation is needed; rotation would incorrectly rotate payloads.
            q = (0.0, 0.0, 0.0, 1.0)
            for topic, entry in self._payload_cache.items():
                if self._payload_names[topic] == 'semantic_voxel_map' and self._map_stream:
                    continue  # bulk maps never enter/coalesce on gossip
                if entry is not None:
                    msg, stamp = entry
                    if self._semantic_map_sharing:
                        msg = completed_only_payload(self._payload_names.get(topic, ''), msg)
                    interval = self._payload_min_interval.get(topic, 0.0)
                    if interval > 0.0 and not self._payload_due(topic, msg, interval):
                        continue
                    if topic == self._coverage_topic:
                        self._attach_coverage(msg, stamp, bx, by)
                    else:
                        rot = self._payload_rotations.get(topic) or q
                        transformed = self._transform_to_global(msg, bx, by, bz, rot)
                        self._profile.add_payload(transformed, stamp=stamp, name=self._payload_names.get(topic, ""))

            # Translate the waypoint into the same global ENU frame as payloads.
            # PeerProfile.waypoint is filled from /<robot>/global_plan in the
            # sender's local 'map' frame; receivers run global_enu_to_local on it
            # assuming it's global, so we MUST do the local->global step here.
            if self._profile.has_waypoint():
                self._profile.waypoint = self._translate_waypoint(
                    self._profile.waypoint, bx, by, bz)

        # Current ROS clock, not MAVROS GPS stamp: receivers dedup/order on it.
        self._profile.gps_fix.header.stamp = self.get_clock().now().to_msg()
        out = self._profile.to_ros_msg()
        self._gossip_pub.publish(out)
        self._record_bytes('tx', out)

    def _on_sim_clock(self, msg):
        self._sim_ns = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec

    def _map_peer_allowed(self, name):
        return time.monotonic() - getattr(self, '_peer_last_rx', {}).get(name, float('-inf')) < 15

    def _poll_ray_snapshot(self):
        if self._boot_pos is None:
            return
        from coordination_bringup.map_snapshot import read_ray_snapshot
        from coordination_bringup.ray_delta import snapshot
        try:
            data, version = read_ray_snapshot(self._robot_name, self._ray_file_revision)
            if data is not None:
                cloud = deserialize_message(data, PointCloud2)
                cloud = transform_point_cloud2(cloud, *self._boot_pos)
                self._ray_stream.snapshot(snapshot(self._robot_name, cloud))
                self._ray_file_revision = version
        except FileNotFoundError:
            pass
        except (OSError, ValueError) as exc:
            self.get_logger().error(f'raw ray snapshot failed: {exc}', throttle_duration_sec=10)

    def _apply_stream_rays(self, source, cloud):
        from coordination_bringup.map_snapshot import write_received_rays
        revision = cloud.header.stamp.sec*1_000_000_000 + cloud.header.stamp.nanosec
        write_received_rays(self._robot_name, source, serialize_message(cloud))
        with self._ray_ack_condition:
            if not self._ray_ack_condition.wait_for(
                    lambda: self._ray_fusion_acks.get(source, -1) >= revision, timeout=20):
                raise ValueError('planner did not acknowledge reconstructed raw rays')

    def _on_ray_fusion_ack(self, msg):
        try:
            ack = json.loads(msg.data)
            with self._ray_ack_condition:
                source, revision = str(ack['source_robot']), int(ack['revision'])
                self._ray_fusion_acks[source] = max(revision, self._ray_fusion_acks.get(source, -1))
                self._ray_ack_condition.notify_all()
        except (ValueError, TypeError, KeyError):
            self.get_logger().warn('invalid raw ray acknowledgement', throttle_duration_sec=10)

    def _record_ray_bytes(self, direction, peer, payload_bytes, stream_bytes, complete):
        if self._bandwidth:
            self._bandwidth.record_bulk(direction, peer, 'shared_rays', 'tcp_ray_delta',
                payload_bytes, stream_bytes, complete, self._sim_ns, self.get_clock().now().nanoseconds)

    def _poll_map_snapshot(self):
        try:
            data, version = read_snapshot(self._robot_name, self._map_file_revision)
            if data is not None:
                self._map_stream.snapshot(data)
                self._map_file_revision = version
        except FileNotFoundError:
            pass  # Raven has not started / produced its first map yet
        except OSError as exc:
            self.get_logger().error(f'local semantic snapshot read failed: {exc}', throttle_duration_sec=10)

    def _receive_stream_map(self, data):
        msg = deserialize_message(data, SemanticVoxelMap)
        if not self._map_peer_allowed(msg.source_robot):
            raise ValueError('map source has no fresh accepted gossip profile')
        if msg.is_delta and self._map_stream_revisions.get(msg.source_robot, -1) < msg.base_revision:
            raise ValueError('missing base map; sender must retry a full snapshot')
        if msg.representation in ('native_pca_v1', 'wire_pca_v1'):
            mode_env = 'RAVEN_WIRE_PCA_MAP' if msg.representation == 'wire_pca_v1' else 'RAVEN_NATIVE_COMPRESSED_MAP'
            if os.getenv(mode_env, 'false').lower() != 'true':
                raise ValueError('native map received by a non-native experiment')
            from coordination_bringup.map_snapshot import write_native_received_snapshot
            write_native_received_snapshot(self._robot_name, msg.source_robot, data)
        else:
            write_received_snapshot(self._robot_name, msg.source_robot, data)
        revision = msg.cloud.header.stamp.sec * 1_000_000_000 + msg.cloud.header.stamp.nanosec
        # ACK only after Raven has fused it, not merely after local DDS write.
        # A late-starting/restarted planner therefore triggers a full resync.
        ack_timeout = 20 if os.getenv('RAVEN_REUSABLE_FEATURE_MAP', 'false').lower() == 'true' else 5
        with self._map_ack_condition:
            fused = self._map_ack_condition.wait_for(
                lambda: self._map_fusion_acks.get(msg.source_robot, -1) >= revision, timeout=ack_timeout)
        if not fused:
            raise ValueError('local planner did not acknowledge map fusion')
        self._map_stream_revisions[msg.source_robot] = max(revision, self._map_stream_revisions.get(msg.source_robot, -1))
        return msg.source_robot

    def _on_map_fusion_ack(self, msg):
        try:
            ack = json.loads(msg.data)
            name, revision = str(ack['source_robot']), int(ack['revision'])
            with self._map_ack_condition:
                self._map_fusion_acks[name] = max(revision, self._map_fusion_acks.get(name, -1))
                self._map_ack_condition.notify_all()
        except (ValueError, TypeError, KeyError):
            self.get_logger().warn('invalid map fusion acknowledgement', throttle_duration_sec=10)

    def _record_map_bytes(self, direction, peer, payload_bytes, stream_bytes, complete):
        if self._bandwidth:
            self._bandwidth.record_map(direction, peer, payload_bytes, stream_bytes, complete,
                                       self._sim_ns, self.get_clock().now().nanoseconds)

    def destroy_node(self):
        if self._stall_dump_timeout > 0:
            faulthandler.cancel_dump_traceback_later()
        if getattr(self, '_ray_stream', None):
            self._ray_stream.close()
        if self._map_stream:
            self._map_stream.close()
        return super().destroy_node()

    def _record_bytes(self, direction, msg):
        if self._bandwidth is not None:
            self._bandwidth.record(direction, msg, len(serialize_message(msg)),
                                   self._sim_ns, self.get_clock().now().nanoseconds)

    def _attach_coverage(self, msg, stamp, bx, by):
        out = CoverageGrid()
        out.resolution = msg.resolution
        out.origin_x = msg.origin_x + bx
        out.origin_y = msg.origin_y + by
        out.width = msg.width
        out.height = msg.height
        out.data = msg.data
        self._profile.add_payload(out, stamp=stamp, name="explored_area_coverage")

    @staticmethod
    def _translate_waypoint(wp, bx, by, bz):
        """Return a copy of PoseStamped wp with position translated by (bx, by, bz)
        and frame_id set to 'map'. Orientation is left untouched."""
        out = PoseStamped()
        out.header.stamp = wp.header.stamp
        out.header.frame_id = 'map'
        out.pose.position.x = wp.pose.position.x + bx
        out.pose.position.y = wp.pose.position.y + by
        out.pose.position.z = wp.pose.position.z + bz
        out.pose.orientation = wp.pose.orientation
        return out

    def _transform_to_global(self, msg, bx, by, bz, q):
        if isinstance(msg, MarkerArray):
            return transform_marker_array(msg, bx, by, bz, q)
        if isinstance(msg, PointCloud2):
            return transform_point_cloud2(msg, bx, by, bz, q)
        return msg  # unknown type — pass through untransformed

    def _update_registry(self, msg: PeerProfileMsg) -> None:
        """Accept msg only if newer than what we have; republish updated snapshot."""
        new_t = (msg.gps_fix.header.stamp.sec
                 + msg.gps_fix.header.stamp.nanosec * 1e-9)

        with self._registry_lock:
            existing = self._registry.get(msg.robot_name)
            if existing is not None:
                old_t = (existing.gps_fix.header.stamp.sec
                         + existing.gps_fix.header.stamp.nanosec * 1e-9)
                if new_t < old_t:
                    return
            self._registry[msg.robot_name] = msg

        self._registry_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GossipNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except BaseException:
        node._diag("CRASH\n" + traceback.format_exc())
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
