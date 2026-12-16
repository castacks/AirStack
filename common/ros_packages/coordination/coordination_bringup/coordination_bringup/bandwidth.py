"""Count serialized application traffic at gossip publish/receive boundaries.

These bytes exclude RTPS/TCP/Ethernet headers and retransmissions. A transmit
is counted once, never multiplied by the number of peers. Actual receptions
are counted separately, before range filtering and application deduplication.
"""
import json
import time
import threading


def payload_sizes(msg):
    result = {}
    for p in msg.payloads:
        result[p.payload_name] = result.get(p.payload_name, 0) + len(p.payload_data)
    return result


def profile_fields(msg):
    """In-message CDR1 byte spans, excluding encapsulation, name and relay metadata.

    Alignment is relative to the CDR body. Pose includes NavSatFix (including
    covariance) and heading. The PoseStamped slot is transmitted even if unset.
    """
    def align(offset, size):
        return (offset + size - 1) // size * size

    def string_size(s):
        return 4 + len(s.encode('utf-8')) + 1

    start = align(string_size(msg.robot_name), 4)
    gps = start + 8 + string_size(msg.gps_fix.header.frame_id)
    status_end = align(gps + 1, 2) + 2
    covariance_type_end = align(status_end, 8) + 12 * 8 + 1
    waypoint = align(covariance_type_end, 8) + 8
    end = align(waypoint + 8 + string_size(msg.waypoint.header.frame_id), 8) + 7 * 8
    stamp = msg.waypoint.header.stamp
    return dict(pose_bytes=waypoint-start, waypoint_bytes=end-waypoint,
                valid_fix=msg.gps_fix.status.status >= 0,
                valid_waypoint=bool(stamp.sec or stamp.nanosec))


def completed_only_payload(name, msg):
    """Remove unvisited BB geometry from both possible gossip paths."""
    if name not in ('confirmed_targets', 'auction_table'):
        return msg
    from std_msgs.msg import String
    data = json.loads(msg.data)
    if name == 'confirmed_targets':
        data = [box for box in data if str(box.get('status', '')).lower() == 'visited']
    else:
        data['available'] = [t for t in data.get('available', [])
                             if str(t.get('status', '')).startswith('ray')]
    return String(data=json.dumps(data))


class BandwidthRecorder:
    def __init__(self, path, robot):
        self.robot = robot
        self.file = open(path, 'a', buffering=1)
        self._lock = threading.Lock()

    def _write(self, row):
        with self._lock:
            self.file.write(json.dumps(row) + '\n')

    def record(self, direction, msg, serialized_bytes, sim_ns, ros_ns):
        self._write(dict(
            direction=direction, robot=self.robot, source=msg.robot_name,
            wall_ns=time.time_ns(), sim_ns=sim_ns, ros_ns=ros_ns,
            source_stamp_ns=(msg.gps_fix.header.stamp.sec * 1_000_000_000
                             + msg.gps_fix.header.stamp.nanosec),
            source_kind=int(msg.source), relay_hops=int(msg.relay_hops),
            profile_fields=profile_fields(msg), transport='dds_gossip', cdr_bytes=serialized_bytes, payload_bytes=payload_sizes(msg)))

    def record_map(self, direction, peer, payload_bytes, stream_bytes, complete, sim_ns, ros_ns):
        self._write(dict(direction=direction, robot=self.robot, source=(self.robot if direction == 'tx' else peer),
            peer=peer, wall_ns=time.time_ns(), sim_ns=sim_ns, ros_ns=ros_ns,
            source_stamp_ns=0, source_kind=0, relay_hops=0, transport='tcp_map',
            cdr_bytes=payload_bytes, payload_bytes={'semantic_voxel_map': payload_bytes},
            stream_bytes=stream_bytes, complete=complete))

    def record_bulk(self, direction, peer, topic, transport, payload_bytes, stream_bytes, complete, sim_ns, ros_ns):
        self._write(dict(direction=direction, robot=self.robot, source=(self.robot if direction == 'tx' else peer),
            peer=peer, wall_ns=time.time_ns(), sim_ns=sim_ns, ros_ns=ros_ns,
            source_stamp_ns=0, source_kind=0, relay_hops=0, transport=transport,
            cdr_bytes=payload_bytes, payload_bytes={topic: payload_bytes},
            stream_bytes=stream_bytes, complete=complete))
