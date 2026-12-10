import json
import os
import re
import time
from types import SimpleNamespace
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from geometry_msgs.msg import PolygonStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import NavSatFix, PointCloud2, PointField
from std_msgs.msg import Header
from rclpy.serialization import deserialize_message, serialize_message
from coordination_bringup.map_snapshot import write_snapshot, received_snapshots
from rclpy.clock import ROSClock
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String, Empty
from geometry_msgs.msg import Point, PoseStamped
from visualization_msgs.msg import Marker, MarkerArray

from rcl_interfaces.msg import SetParametersResult

from coordination_bringup.frame_utils import gps_to_enu, dir_to_quat
from coordination_msgs.msg import PeerProfile as PeerProfileMsg
from coordination_msgs.msg import CoverageGrid
from coordination_msgs.msg import SemanticVoxelMap
from raven_nav.semantic_map import SemanticMapFusion
from raven_nav.map_diagnostics import profile_map_stage
from raven_nav.feature_map import feature_snapshot_path, query_features
from airstack_msgs.msg import BidVector

from raven_nav.behavior_manager import BehaviorManager
from raven_nav.behaviors.frontier_behavior import (
    BLACKLIST_RADIUS_M, _cells_observed_mask, _cells_set_from_xys,
    _nearest_dist, _points_in_polygon)
from raven_nav.behaviors.voxel_behavior import (
    VISIT_REACH_M, VISIT_MATCH_M, aabb_surface_dist)
from raven_nav.behaviors.pursuit_stuck import PursuitStuckMonitor
from raven_nav.behaviors.goal_progress import GoalProgressMonitor
from raven_nav.peer_state import PeerState
from raven_nav import bid_manager
from raven_nav.ray_groups import RayGroup, compute_ray_groups, same_ray_group
from raven_nav.track_confirmation import TemporalConfirmer
from raven_nav.ray_targets import build_targets, ray_aabb_hits, is_same_target
from raven_nav.discoveries import (
    ConfirmedTarget,
    build_discoveries,
    confirmed_targets_to_json,
    discoveries_to_json,
    merge_confirmed_targets,
    merge_house_boxes,
    merge_similar_targets,
    same_instance_xy,
)


# Matches gossip_node REGISTRY_QOS so a late-spawned raven replays each
# peer's last profile.
REGISTRY_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)

# Latched: late-joining raven_nav still gets the most recent search_area.
LATCHED_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

_NAV_MODE_TAG = {
    'Frontier-based': 'frontier',
    'Ray-based':      'ray',
    'Voxel-based':    'voxel',
    'VLFM-based':     'vlfm',
    'CoNavGPT-based': 'conavgpt',
    'Complete':       'complete',
}


class _GatedPublisher:
    """Wraps a real publisher so publish() is a no-op while disabled.

    Lets us stop raven's outgoing navigation commands (the global_plan Path)
    for debugging without tearing out the planning pipeline — perception, the
    auction/consensus, gossip, and all viz keep running; only the command that
    actually moves the drone is withheld. Any other publisher attribute
    (get_subscription_count, etc.) delegates to the wrapped publisher."""

    def __init__(self, pub, is_enabled) -> None:
        self._pub = pub
        self._is_enabled = is_enabled

    def publish(self, msg) -> None:
        if self._is_enabled():
            self._pub.publish(msg)

    def __getattr__(self, name):
        return getattr(self._pub, name)


def _polygon_area_xy(poly_xy: np.ndarray) -> float:
    """Shoelace area of a 2D polygon. Returns 0 for degenerate input."""
    if poly_xy is None or poly_xy.shape[0] < 3:
        return 0.0
    x = poly_xy[:, 0]
    y = poly_xy[:, 1]
    return 0.5 * float(np.abs(
        np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


class RavenNavNode(Node):
    def __init__(self):
        super().__init__('raven_nav')

        self._robot_name = os.getenv('ROBOT_NAME', 'robot')
        self._prefix = f'/{self._robot_name}'
        # rayfronts topics are under /robot_${ROS_DOMAIN_ID}/rayfronts/...
        ros_domain = os.getenv('ROS_DOMAIN_ID', '0')
        self._rf_prefix = f'/robot_{ros_domain}/rayfronts/msg_serv'

        # Numeric id for the tiebreak; lower id wins contested frontiers.
        try:
            self._my_id = int(ros_domain)
        except (TypeError, ValueError):
            m = re.search(r'(\d+)$', self._robot_name)
            self._my_id = int(m.group(1)) if m else 0

        # Ray/voxel data from rayfronts (converted to FLU)
        self._ray_origins = None
        self._ray_dirs = None
        self._ray_scores = None
        self._vox_xyz = None
        self._vox_scores = None

        self._frontiers = None
        self._cur_pose = None
        self._cur_yaw: float = 0.0

        self._waypoint_locked = False
        self._target_waypoint = None
        self._target_waypoint2 = None
        self._behavior_mode = 'Frontier-based'
        self._last_completed = []

        # Set on first GPS fix.
        self._boot_enu: 'np.ndarray | None' = None
        self._alt_ground: 'float | None' = None
        self._peer_state = PeerState()

        # Mission metrics + per-target event log (for the result dump).
        self._mission_start_ts: 'float | None' = None
        self._completion_reason: str = ''
        self._path_length_m: float = 0.0
        self._prev_odom_xyz: 'np.ndarray | None' = None
        self._num_odom_samples: int = 0
        self._target_events: list = []
        # VLFM pursue/release transitions in world ENU (VLFM baseline only) —
        # the baseline's counterpart to the auction trace's `my_task`.
        self._intent_events: list = []
        self._result_written: bool = False

        # Polygon constraint in local 'map' frame. None = unconstrained.
        self._search_area_xy: 'np.ndarray | None' = None
        self._warned_polygon_degenerate = False

        # 2D observed-cells grid. Cell size matches rayfronts vox_size.
        self._cell_size_m: float = float(self.declare_parameter(
            'coverage_cell_size_m', 0.5).value)
        self._max_raycast_range_m: float = float(self.declare_parameter(
            'coverage_raycast_range_m', 30.0).value)
        self._observed_cells: set = set()

        # Sticky once tripped — never re-arms within a single run.
        self._coverage_threshold: float = float(self.declare_parameter(
            'coverage_complete_threshold', 0.90).value)
        self._search_complete: bool = False
        self._last_coverage_frac: float = 0.0
        # Highest 10% milestone already logged (0..10); -1 means none yet.
        self._coverage_milestone: int = -1

        # Rate-limit raycast stamping — it's O(frontiers × ray_length / cell)
        # and at hover repaints the same starburst every tick.
        self._raycast_min_step_m: float = float(self.declare_parameter(
            'coverage_raycast_min_step_m', 5.0).value)
        self._last_raycast_xy: 'np.ndarray | None' = None

        self._score_threshold = self.declare_parameter('score_threshold', 0.65).value
        query_labels_param = self.declare_parameter(
            'query_labels', ['red building', 'water tower', 'radio tower']).value
        self._query_labels = list(query_labels_param)
        # Subset of query_labels to navigate toward; empty = all.
        target_labels_param = self.declare_parameter('target_labels', ['']).value
        target_labels = [t for t in target_labels_param if t]
        self._target_objects = target_labels if target_labels else self._query_labels[:]

        self._min_altitude = self.declare_parameter('min_altitude_agl', 1.5).value
        self._max_altitude = self.declare_parameter('max_altitude_agl', 100.0).value
        self._voxel_score_threshold = float(self.declare_parameter(
            'voxel_score_threshold', 0.65).value)
        self._voxel_min_cluster_size = int(self.declare_parameter(
            'voxel_min_cluster_size', 35).value)
        # Temporal confirmation: persist across N ticks before a detection counts.
        # This default is the value that actually runs: semantic_search_task
        # spawns the node with `ros2 run ... --ros-args -p`, no --params-file, so
        # config/raven_nav.yaml is never read on the mission path.
        self._voxel_confirm_hits = int(self.declare_parameter(
            'voxel_confirm_hits', 2).value)
        self._voxel_track_max_misses = int(self.declare_parameter(
            'voxel_track_max_misses', 4).value)
        # Engage voxel-mode on a cluster within this range even without a ray.
        self._voxel_proximity_engage_m = float(self.declare_parameter(
            'voxel_proximity_engage_m', 12.0).value)
        # Drop confirmed AABBs below this confidence (semantic*persistence);
        # 0 = report all. Raise (~0.3) to cut flickery low-persistence FPs.
        self._voxel_min_confidence = float(self.declare_parameter(
            'voxel_min_confidence', 0.0).value)
        # VLFM baseline: meters-of-travel a unit of semantic sim is worth when
        # blended with frontier-style costs (distance + peer repulsion + novelty).
        # Higher -> chase the target harder; lower -> spread/explore more.
        self._vlfm_value_weight = float(self.declare_parameter(
            'vlfm_value_weight', 300.0).value)
        # Let the VLFM baseline read object geometry out of the 3D semantic
        # voxel field. Off by default: the published method explores on a value
        # map and closes the last few metres with a 2D detector, so it never had
        # a 3D semantic map to query. On = the earlier, stronger variant, kept
        # so the two can be compared.
        self._vlfm_use_voxel_targets = bool(self.declare_parameter(
            'vlfm_use_voxel_targets', False).value)
        # Coverage-capture aid, NOT part of the VLFM baseline — bans reached and
        # repeatedly-stalled ray frontiers so a run keeps opening new ground.
        # Leave false for any VLFM number meant to be comparable.
        self._vlfm_ray_blacklist = bool(self.declare_parameter(
            'vlfm_ray_blacklist', False).value)
        self._ray_confirm_hits = int(self.declare_parameter(
            'ray_confirm_hits', 1).value)
        self._ray_track_max_misses = int(self.declare_parameter(
            'ray_track_max_misses', 4).value)

        # Where to dump this robot's result JSON (AABBs + event log + path
        # length, in global ENU). '' = don't dump. The mission sets a shared
        # bind-mounted path so the compile step can read every robot's file.
        self._results_dir = str(self.declare_parameter(
            'results_dir', '').value)
        # Re-dump cadence (s) so a fresh file exists when the task is cancelled.
        self._results_dump_period_s = float(self.declare_parameter(
            'results_dump_period_s', 3.0).value)
        self._last_results_dump_ts: float = 0.0

        # Run the frontier-only baseline: navigation ignores all semantic
        # cues (no Ray-/Voxel-based pursuit, no committed-target bias);
        # tracking still runs.
        self._frontier_only_baseline = bool(self.declare_parameter(
            'frontier_only_baseline', False).value)
        if self._frontier_only_baseline:
            self.get_logger().info(
                'frontier_only_baseline=true — navigation is pure frontier '
                'exploration (semantic tracking still on)')

        # Run the VLFM baseline: semantic-ray exploration, optionally plus voxel
        # go-to-object (see behaviors/vlfm_behavior.py). Mutually exclusive with
        # frontier_only_baseline; frontier wins if both are set.
        self._vlfm_baseline = bool(self.declare_parameter(
            'vlfm_baseline', False).value)
        if self._vlfm_baseline and self._frontier_only_baseline:
            self.get_logger().warn(
                'both frontier_only_baseline and vlfm_baseline set — '
                'using frontier_only_baseline')
            self._vlfm_baseline = False
        if self._vlfm_baseline:
            # State the whole configuration, not just the flag. Which VLFM ran
            # is otherwise only recoverable by diffing the mission spec against
            # the node defaults for the commit — and those defaults have moved
            # (voxel go-to-object was unconditional before it became a flag).
            self.get_logger().info(
                'vlfm_baseline=true — navigation is VLFM over RAW rayfronts '
                'rays (rays_sim/all, unthresholded, ungrouped, no peer-ray '
                'merge) | voxel field='
                + ('ON (go-to-object + passive detection)'
                   if self._vlfm_use_voxel_targets else
                   'OFF everywhere — no go-to-object, no passive detection, so '
                   'no confirmed_targets/CONFIRMED/VISITED; arrival is '
                   'ray-derived, see intent_events')
                + f' | value_weight={self._vlfm_value_weight:g}'
                ' | coordinated: peer repulsion + novelty ON'
                f' | ray blacklist={"ON" if self._vlfm_ray_blacklist else "OFF"}')
        # Run the Co-NavGPT baseline ("VLM-Assign" arm): one VLM call per round
        # assigns every robot a numbered frontier region; navigation is
        # otherwise frontier exploration (see behaviors/conavgpt_behavior.py).
        # Last in the precedence chain, so an over-specified mission still runs
        # exactly one baseline.
        self._conavgpt_baseline = bool(self.declare_parameter(
            'conavgpt_baseline', False).value)
        if self._conavgpt_baseline and (self._frontier_only_baseline
                                        or self._vlfm_baseline):
            self.get_logger().warn(
                'conavgpt_baseline dropped — '
                + ('frontier_only_baseline' if self._frontier_only_baseline
                   else 'vlfm_baseline')
                + ' takes precedence')
            self._conavgpt_baseline = False
        # Which robot hosts the single assigner node; everyone else consumes
        # its answer over gossip.
        self._conavgpt_leader_id = int(self.declare_parameter(
            'conavgpt_leader_id', 1).value)
        # Upper bound on seconds between VLM rounds. Reaching the assigned
        # region, losing it, or an expired assignment all open a round early.
        self._conavgpt_round_period_s = float(self.declare_parameter(
            'conavgpt_round_period_s', 30.0).value)
        # How many numbered regions the VLM is shown. More context costs
        # prompt length and makes the numbering harder for the model to track.
        self._conavgpt_max_regions = int(self.declare_parameter(
            'conavgpt_max_regions', 12).value)
        # An assignment older than this is not worth flying to; the robot
        # reverts to nearest-frontier and the round is scored as a fallback.
        self._conavgpt_assignment_ttl_s = float(self.declare_parameter(
            'conavgpt_assignment_ttl_s', 90.0).value)
        # Arriving inside this radius of the assigned region ends the round.
        self._conavgpt_replan_on_reach_m = float(self.declare_parameter(
            'conavgpt_replan_on_reach_m', 8.0).value)
        if self._conavgpt_baseline:
            self.get_logger().info(
                f'conavgpt_baseline=true — navigation is Co-NavGPT VLM-Assign '
                f'(adapted: multi-target, non-co-located starts) | '
                f'leader=robot_{self._conavgpt_leader_id} '
                f'({"THIS robot hosts the assigner" if self._my_id == self._conavgpt_leader_id else "remote"}) '
                f'| round<={self._conavgpt_round_period_s:g}s '
                f'regions<={self._conavgpt_max_regions} '
                f'ttl={self._conavgpt_assignment_ttl_s:g}s '
                f'reach={self._conavgpt_replan_on_reach_m:g}m')

        # In any baseline the semantic auction/consensus is inert (baselines
        # ignore assigned/committed), so its per-tick logs are just noise.
        self._is_baseline = (self._frontier_only_baseline or self._vlfm_baseline
                             or self._conavgpt_baseline)
        self._peer_state.verbose_bids = not self._is_baseline

        timer_period = self.declare_parameter('timer_period', 0.5).value
        # Coordination debug lines are tagged "[coord]".
        self._debug_coord = self.declare_parameter('debug_coordination', True).value
        # Pretty-printed ray score + ray group tables to the logger.
        self._debug_ray_table = self.declare_parameter('debug_ray_table', True).value
        self._debug_table_max_rows = int(self.declare_parameter(
            'debug_table_max_rows', 30).value)
        self._debug_table_period = float(self.declare_parameter(
            'debug_table_period_sec', 5.0).value)
        # Labels parsed from rayfronts q{N}_<label> topics — authoritative
        # column order. Filled lazily on first ray callback.
        self._detected_query_labels: 'list[str] | None' = None

        # Navigation-command gate (debugging): when nav_output_enabled is False,
        # raven plans normally but suppresses the global_plan Path so it never
        # commands the drone. Toggle live with:
        #   ros2 param set /<robot>/raven_nav nav_output_enabled false|true
        self._nav_output_enabled = bool(self.declare_parameter(
            'nav_output_enabled', True).value)
        self.add_on_set_parameters_callback(self._on_set_parameters)
        if not self._nav_output_enabled:
            self.get_logger().warn(
                '[raven] nav_output_enabled=False — SUPPRESSING global_plan '
                '(planning still runs; drone will not be commanded)')
        self._path_pub = _GatedPublisher(
            self.create_publisher(Path, f'{self._prefix}/global_plan', 10),
            lambda: self._nav_output_enabled)
        self._filtered_rays_pub = self.create_publisher(
            MarkerArray, f'{self._prefix}/filtered_rays', 10)
        self._viewpoint_pub = self.create_publisher(
            PointCloud2, f'{self._prefix}/frontier_viewpoints', 10)
        # Shared with peers via gossip; receivers apply their own filters.
        self._raw_frontiers_pub = self.create_publisher(
            PointCloud2, f'{self._prefix}/shared_frontiers', 10)
        # Post-filter own frontiers (altitude + polygon + zone). Visualizing
        # this in Foxglove shows the explorable area shrinking in real time.
        self._kept_frontiers_pub = self.create_publisher(
            PointCloud2, f'{self._prefix}/filtered_frontiers', 10)
        self._current_target_pub = self.create_publisher(
            String, f'{self._prefix}/current_target', 10)
        self._voxel_bbox_pub = self.create_publisher(
            MarkerArray, f'{self._prefix}/voxel_clusters', 10)
        self._completed_targets_pub = self.create_publisher(
            String, f'{self._prefix}/completed_targets', 10)
        self._committed_target_pub = self.create_publisher(
            String, f'{self._prefix}/committed_target', 10)
        self._nav_mode_pub = self.create_publisher(
            String, f'{self._prefix}/navigation_mode', 10)
        # Co-NavGPT round I/O. Created only in that baseline so every other run
        # keeps exactly the topic graph it had.
        self._conavgpt_request_pub = None
        self._conavgpt_round_table_pub = None
        if self._conavgpt_baseline:
            self._conavgpt_request_pub = self.create_publisher(
                String, f'{self._prefix}/conavgpt/assign_request', 10)
            # The assigner owns round_table on the leader (its summary names the
            # model and the whole team's answer). Everywhere else there is no
            # assigner, so raven_nav publishes its own local view — one
            # publisher per robot either way, on the assigner's latched QoS.
            if self._my_id != self._conavgpt_leader_id:
                self._conavgpt_round_table_pub = self.create_publisher(
                    String, f'{self._prefix}/conavgpt/round_table', LATCHED_QOS)
        self._my_bids_pub = self.create_publisher(
            BidVector, f'{self._prefix}/bids', 10)
        self._ray_table_pub = self.create_publisher(
            String, f'{self._prefix}/debug/ray_table', 10)
        self._groups_table_pub = self.create_publisher(
            String, f'{self._prefix}/debug/groups_table', 10)
        self._bids_table_pub = self.create_publisher(
            String, f'{self._prefix}/debug/bids_table', 10)
        self._voxel_table_pub = self.create_publisher(
            String, f'{self._prefix}/debug/voxel_table', 10)
        self._frontier_table_pub = self.create_publisher(
            String, f'{self._prefix}/debug/frontier_table', 10)
        self._discoveries_table_pub = self.create_publisher(
            String, f'{self._prefix}/debug/discoveries_table', 10)
        self._shared_rays_pub = self.create_publisher(
            PointCloud2, f'{self._prefix}/shared_rays', 10)
        self._ray_groups_viz_pub = self.create_publisher(
            MarkerArray, f'{self._prefix}/ray_groups_viz', 10)
        # Coverage tracking: XY centers of frontier zones this robot has cleared.
        # Shared via gossip so peers stop chasing the same areas.
        self._completed_zones_pub = self.create_publisher(
            CoverageGrid, f'{self._prefix}/raven_nav/explored_area_coverage', 10)
        # Gossip-shared so peers can anchor ray triangulation onto these and dedupe.
        self._confirmed_targets_pub = self.create_publisher(
            String, f'{self._prefix}/raven_nav/confirmed_targets', 10)
        self._discoveries_pub = self.create_publisher(
            String, f'{self._prefix}/raven_nav/discoveries', 10)
        # Serviced ray-leads (reached + rays cohered) — gossiped so a completed
        # lead is dropped team-wide and the task table stays bounded.
        self._served_leads_pub = self.create_publisher(
            String, f'{self._prefix}/raven_nav/served_leads', 10)
        # Auction table (JSON, global ENU) — the unified table (visited BBs +
        # available rays/BBs with state + assignment). Drives the terminal viewer
        # and is gossiped so GCS can build the combined overlay from it.
        self._auction_table_pub = self.create_publisher(
            String, f'{self._prefix}/raven_nav/auction_table', 10)
        # Accumulated ray-lead memory (JSON, global ENU bearings) — gossiped so
        # the persistent lead set is shared across the team.
        self._ray_leads_pub = self.create_publisher(
            String, f'{self._prefix}/raven_nav/ray_leads', 10)
        # Outside option (JSON {"d": m}): distance to this robot's nearest
        # viable frontier — gossiped so peers price this robot's decline
        # identically in the shared solve. -1 = no viable frontier.
        self._explore_bid_pub = self.create_publisher(
            String, f'{self._prefix}/raven_nav/explore_bid', 10)
        # Full solve trace (inputs + per-pick cost breakdown) for bag diffing.
        self._auction_solve_pub = self.create_publisher(
            String, f'{self._prefix}/debug/auction_solve', 10)
        self._prev_ray_group_marker_count = 0
        self._assigned_target: 'str | None' = None
        self._committed_to_assigned = False
        self._solo_ticks = 0
        # Last ray group observed for the committed target, in local map frame.
        # Frontier behavior biases toward this direction when ray-mode loses sight.
        self._committed_target_last_dir: 'np.ndarray | None' = None
        self._committed_target_last_origin: 'np.ndarray | None' = None
        # Ray-mode hysteresis: hold the committed bearing unless a rival ray group
        # beats it by commit_swap_improvement_frac AND it's been held commit_min_hold_s.
        self._ray_bearing_persistence = bool(self.declare_parameter(
            'ray_bearing_persistence', True).value)
        self._committed_bearing_lock_ts: 'float | None' = None
        self._commit_swap_frac = float(self.declare_parameter(
            'commit_swap_improvement_frac', 0.25).value)
        self._commit_min_hold_s = float(self.declare_parameter(
            'commit_min_hold_s', 4.0).value)
        # Within this distance of the first ray waypoint, the drone is "committed"
        # and stops broadcasting raw distance bids that would let peers take over.
        self._commit_radius_m = self.declare_parameter(
            'commit_radius_m', 3.0).value

        # A ray's target sits further out than its origin: scale ray bid distance
        # by this (scene-tunable) so rays don't masquerade as close vs BBs.
        # This affects legacy broadcast bids, not the unified auction cost.
        self._ray_reach_factor = float(self.declare_parameter(
            'ray_reach_factor', 3.0).value)
        # Gentle behind-only heading penalty for ray/BB target selection (front/
        # side free) — keeps it nearest-first without reversing for side targets.
        self._target_behind_penalty_weight = float(self.declare_parameter(
            'target_behind_penalty_weight', 8.0).value)
        # Assignment hysteresis: a different target must beat the one we're
        # committed to by this much (m-equivalent) for the auction to switch.
        self._commit_switch_margin_m = float(self.declare_parameter(
            'commit_switch_margin_m', 8.0).value)
        self._ray_cost_penalty = float(self.declare_parameter(
            'ray_cost_penalty', bid_manager.RAY_COST_PENALTY).value)
        self._distance_cost_weight = float(self.declare_parameter(
            'distance_cost_weight', 1.0).value)
        self._task_repulsion = bool(self.declare_parameter(
            'task_repulsion', True).value)
        self._destination_repulsion = bool(self.declare_parameter(
            'destination_repulsion', True).value)
        for name, value in [('ray_cost_penalty', self._ray_cost_penalty),
                            ('distance_cost_weight', self._distance_cost_weight),
                            ('commit_switch_margin_m', self._commit_switch_margin_m)]:
            if not np.isfinite(value) or value < 0.0:
                raise ValueError(f'{name} must be finite and nonnegative')
        # Centre of the BB this drone is currently committed to (None = none / ray).
        self._committed_bb_center: 'np.ndarray | None' = None
        # Persistent visited-target BBs (own + peer) — accumulated, never TTL'd.
        self._peer_visited_bbs: list = []
        # Observing-but-not-visited boxes (own + peer), kept past live-track
        # age-out so consensus can route a drone back to finish them.
        self._observed_bbs: dict = {}
        # Per-tick record of BBs filtered out of the task table (+ reason);
        # dumped in the auction trace so "why was this never assigned" is
        # answerable from a run's JSONL.
        self._dropped_bbs: list = []
        self._pending_trace: 'dict | None' = None
        # Consensus over the unified task table (ray-leads + confirmed BBs).
        # Every robot solves the same shared task set + agent positions -> same
        # conflict-free bundles.
        self._bundle_len = max(1, int(self.declare_parameter(
            'bundle_len', 1).value))
        # Publish /debug/auction_solve JSON + [auction] log lines each tick.
        self._debug_auction = bool(self.declare_parameter(
            'debug_auction', True).value)
        self._share_rays = bool(self.declare_parameter('share_rays', True).value)
        self._share_raw_rays = bool(self.declare_parameter('share_raw_rays', False).value)
        self._raw_ray_delta = os.getenv('RAVEN_RAW_RAY_DELTA', 'false').lower() == 'true'
        if self._raw_ray_delta and not self._share_raw_rays:
            raise ValueError('raw ray delta requires share_raw_rays')
        self._ray_received_files = {}
        if self._raw_ray_delta:
            self._ray_ack_pub = self.create_publisher(String, f'{self._prefix}/coordination/raw_ray_ack', 10)
            self._ray_receive_timer = self.create_timer(.2, self._poll_received_raw_rays, clock=ROSClock())
        self._ray_share_stats = {'source_rows': 0, 'wire_rows': 0, 'snapshots': 0}
        self._share_bbs = bool(self.declare_parameter('share_bbs', True).value)
        self._semantic_map_sharing = bool(self.declare_parameter(
            'semantic_map_sharing', False).value)
        self._semantic_fusion = SemanticMapFusion(float(self.declare_parameter(
            'semantic_map_voxel_size', 0.5).value))
        self._reusable_feature_map = os.getenv('RAVEN_REUSABLE_FEATURE_MAP', 'false').lower() == 'true'
        if self._reusable_feature_map and not self._semantic_map_sharing:
            raise ValueError('reusable features require semantic_map_sharing')
        self._wire_pca_map = os.getenv('RAVEN_WIRE_PCA_MAP', 'false').lower() == 'true'
        self._native_compressed_map = os.getenv('RAVEN_NATIVE_COMPRESSED_MAP', 'false').lower() == 'true' or self._wire_pca_map
        self._wire_pca_rmse = None
        self._wire_pca_fit_voxels = 0
        if self._native_compressed_map and not self._reusable_feature_map:
            raise ValueError('native PCA transport requires reusable feature mode')
        self._native_wire_snapshot = None
        self._native_reference_error = None
        self._semantic_feature_labels = None
        self._feature_file_version = None
        self._feature_reference_error = None
        self._feature_queries = None
        self._feature_probability = True
        self._own_semantic_snapshot = None
        self._semantic_source_stamp = 0
        self._semantic_map_pub = (self.create_publisher(
            SemanticVoxelMap, f'{self._prefix}/raven_nav/semantic_voxel_map', 1)
            if self._semantic_map_sharing else None)
        self._semantic_map_rejections = 0
        self._semantic_map_received_at = {}
        self._semantic_map_updates = {}
        self._semantic_map_received_files = {}
        if self._semantic_map_sharing:
            self._semantic_map_ack_pub = self.create_publisher(String,
                f'{self._prefix}/coordination/semantic_voxel_map_ack', 10)
            self.create_timer(.2, self._poll_stream_semantic_maps, clock=ROSClock())
            if self._reusable_feature_map:
                self.create_timer(.5, self._poll_own_feature_map, clock=ROSClock())
        self._use_shared_completion = bool(self.declare_parameter(
            'use_shared_completion', True).value)
        self._use_peer_allocation_state = bool(self.declare_parameter(
            'use_peer_allocation_state', True).value)
        self._associate_bbs = bool(self.declare_parameter('associate_bbs', True).value)
        self._associate_ray_bbs = bool(self.declare_parameter(
            'associate_ray_bbs', True).value)
        self._associate_rays = bool(self.declare_parameter('associate_rays', True).value)
        self._assignment_mode = str(self.declare_parameter(
            'assignment_mode', 'auction').value)
        if self._assignment_mode not in ('auction', 'independent_greedy'):
            raise ValueError(f'Unknown assignment_mode: {self._assignment_mode}')
        self._independent_greedy = self._assignment_mode == 'independent_greedy'
        self.get_logger().info(
            f'[auction] mode={self._assignment_mode} L={self._bundle_len} '
            f'share_rays={self._share_rays} share_raw_rays={self._share_raw_rays} '
            f'share_bbs={self._share_bbs} '
            f'semantic_map_sharing={self._semantic_map_sharing} '
            f'use_shared_completion={self._use_shared_completion} '
            f'use_peer_allocation_state={self._use_peer_allocation_state} '
            f'associate_bbs={self._associate_bbs} '
            f'associate_ray_bbs={self._associate_ray_bbs} '
            f'associate_rays={self._associate_rays} '
            f'ray_penalty={self._ray_cost_penalty} '
            f'distance_weight={self._distance_cost_weight} '
            f'task_repulsion={self._task_repulsion} '
            f'destination_repulsion={self._destination_repulsion} '
            f'switch_margin={self._commit_switch_margin_m} '
            f'ray_bearing_persistence={self._ray_bearing_persistence}')
        assigner = (bid_manager.IndependentGreedyAssigner if self._independent_greedy
                    else bid_manager.ConsensusAssigner)
        self._consensus = assigner(self._bundle_len)
        # Ray-leads this robot has serviced (reached + rays cohered); persistent,
        # accumulated own + peer, so a completed lead isn't re-added (bounds table).
        self._served_leads: list = []   # [(label, point(3))] in local frame
        # Persistent ray-lead memory: bearings accumulate (deduped) and stay until
        # their BB is observed/visited or a drone services them, so the task table
        # expands as detections arrive instead of being a per-tick snapshot.
        self._ray_leads: list = []   # [{'o','d','label','ts'}] in local frame

        self._publisher_dict = {
            'path': self._path_pub,
            'filtered_rays': self._filtered_rays_pub,
            'viewpoint': self._viewpoint_pub,
            'raw_frontiers': self._raw_frontiers_pub,
            'kept_frontiers': self._kept_frontiers_pub,
            'current_target': self._current_target_pub,
            'voxel_bbox': self._voxel_bbox_pub,
            'frontier_table': self._frontier_table_pub,
        }

        self._behavior_manager = BehaviorManager(
            get_clock=self.get_clock,
            publisher_dict=self._publisher_dict,
            score_threshold=self._score_threshold,
            min_altitude=self._min_altitude,
            max_altitude=self._max_altitude,
            voxel_score_threshold=self._voxel_score_threshold,
            voxel_min_cluster_size=self._voxel_min_cluster_size,
            voxel_confirm_hits=self._voxel_confirm_hits,
            voxel_track_max_misses=self._voxel_track_max_misses,
            voxel_proximity_engage_m=self._voxel_proximity_engage_m,
            voxel_min_confidence=self._voxel_min_confidence,
            vlfm_value_weight=self._vlfm_value_weight,
            vlfm_use_voxel_targets=self._vlfm_use_voxel_targets,
            vlfm_ray_blacklist=self._vlfm_ray_blacklist,
            conavgpt_leader_id=self._conavgpt_leader_id,
            conavgpt_max_regions=self._conavgpt_max_regions,
            conavgpt_round_period_s=self._conavgpt_round_period_s,
            conavgpt_assignment_ttl_s=self._conavgpt_assignment_ttl_s,
            conavgpt_replan_on_reach_m=self._conavgpt_replan_on_reach_m,
        )

        # Temporal gate on ray bearings (disabled when ray_confirm_hits <= 1).
        self._ray_confirmer = (
            TemporalConfirmer(confirm_hits=self._ray_confirm_hits,
                              max_misses=self._ray_track_max_misses)
            if self._ray_confirm_hits > 1 else None)

        # Stuck monitor for target pursuit (ray/voxel): when the drone can't
        # reach the current approach waypoint, the active behavior retries a
        # different approach for the same (real) target instead of parking.
        self._pursuit_stuck = PursuitStuckMonitor(self.get_clock)

        # The other way pursuit stalls: the drone keeps flying but stops
        # covering ground, because the nearest-first bid keeps handing it a
        # lead it is already on top of. Measured on net displacement, so it
        # catches a robot circling as well as one parked.
        self._goal_progress = GoalProgressMonitor(self.get_clock)

        # Dead-assignment watchdog: the auction can hand a drone a confirmed BB
        # its own behavior refuses to service (a fragment overlapping something
        # already visited that the task-table merge didn't dedupe). Symptom: the
        # drone is assigned a BB yet falls through to Frontier-based (explores)
        # for this long — reconcile by releasing the BB (mark it visited) so the
        # auction re-solves onto a real target instead of orbiting a phantom.
        self._bb_dead_since: 'float | None' = None
        self._bb_release_timeout_s = float(self.declare_parameter(
            'bb_release_timeout_s', 8.0).value)

        # rayfronts publishes _sim/all topics only when something subscribes.
        self.create_subscription(
            PointCloud2,
            f'{self._rf_prefix}/rays_sim/all',
            self._ray_all_cb, 10)
        self.create_subscription(
            PointCloud2,
            f'{self._rf_prefix}/voxels_sim/all',
            self._vox_all_cb, 10)

        self.create_subscription(
            PointCloud2,
            f'{self._rf_prefix}/frontiers',
            self._frontiers_cb, 10)
        self.create_subscription(
            Odometry,
            f'{self._prefix}/odometry',
            self._odometry_cb, 10)
        self.create_subscription(
            String,
            '/input_prompt',
            self._input_prompt_cb, 10)
        self.create_subscription(
            Empty,
            f'{self._prefix}/raven_nav/clear_blacklist',
            self._clear_blacklist_cb, 10)

        # mavros publishes raw/fix as BEST_EFFORT; matching it here is required.
        navsat_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(
            NavSatFix,
            f'{self._prefix}/interface/mavros/global_position/raw/fix',
            self._navsat_cb, navsat_qos)
        self.create_subscription(
            PeerProfileMsg, f'{self._prefix}/coordination/peer_registry',
            self._on_peer_profile, REGISTRY_QOS)
        self.create_subscription(
            PolygonStamped,
            f'{self._prefix}/raven_nav/search_area',
            self._search_area_cb, LATCHED_QOS)
        if self._conavgpt_baseline:
            # Own assignment: only the leader has a local assigner publishing
            # here; every other robot gets the same JSON over gossip instead.
            self.create_subscription(
                String, f'{self._prefix}/conavgpt/assignment',
                self._conavgpt_assignment_cb, 10)

        self.create_timer(timer_period, self._timer_cb)

        self.get_logger().info(
            f'raven_nav started | robot={self._robot_name} (id={self._my_id}) | '
            f'timer={timer_period:.2f}s | '
            f'query_labels={self._query_labels} | '
            f'score_threshold={self._score_threshold} | '
            f'altitude=[{self._min_altitude}, {self._max_altitude}]')

    def _detect_rayfronts_labels(self) -> 'list[str] | None':
        """Parse q{N}_<label> topics under {rf_prefix}/rays_sim/ to derive the
        authoritative column ordering. Returns labels in q-index order, or None
        if no q-topics are visible (rayfronts may not be up yet)."""
        prefix = f'{self._rf_prefix}/rays_sim/'
        pat = re.compile(rf'^{re.escape(prefix)}q(\d+)_(.+)$')
        parsed = []
        for name, _ in self.get_topic_names_and_types():
            m = pat.match(name)
            if m:
                # q-topic uses underscores; query_labels param uses spaces.
                parsed.append((int(m.group(1)), m.group(2).replace('_', ' ')))
        if not parsed:
            return None
        parsed.sort()
        return [lbl for _, lbl in parsed]

    def _ray_all_cb(self, msg: PointCloud2):
        """Ray PointCloud2 fields: x,y,z,theta,phi,sim_0,sim_1,..."""
        Q = len(self._query_labels)
        if Q == 0:
            return
        msg_field_names = [f.name for f in msg.fields]
        sim_fields = sorted([f for f in msg_field_names if f.startswith('sim_')],
                            key=lambda s: int(s.split('_', 1)[1]))
        cached_n = (len(self._detected_query_labels)
                    if self._detected_query_labels is not None else 0)
        if cached_n != len(sim_fields):
            detected = self._detect_rayfronts_labels()
            if detected is not None and detected != self._detected_query_labels:
                prev = self._detected_query_labels
                self._detected_query_labels = detected
                self.get_logger().info(
                    f'[ray_table] column labels refreshed: {prev} -> {detected}')
                if detected != self._query_labels:
                    self.get_logger().warn(
                        f'[ray_table] query_labels MISMATCH — using rayfronts '
                        f'topic order as truth.\n'
                        f'  configured: {self._query_labels}\n'
                        f'  rayfronts:  {detected}')
        if not sim_fields:
            self._ray_origins = None
            self._ray_dirs = None
            self._ray_scores = None
            return
        fields = ('x', 'y', 'z', 'theta', 'phi') + tuple(sim_fields)
        arr = point_cloud2.read_points_numpy(msg, field_names=fields, skip_nans=True).reshape(-1, len(fields))
        if not len(arr):
            self._ray_origins = None
            self._ray_dirs = None
            self._ray_scores = None
            if getattr(self, '_raw_ray_delta', False):
                self._publish_shared_rays(np.zeros((0,3),np.float32), np.zeros((0,3),np.float32),
                    np.zeros((0,len(sim_fields)),np.float32), sim_fields, msg.header.stamp)
            return
        arr = arr.astype(np.float32, copy=False)
        rdf_orig = arr[:, :3]
        theta = np.deg2rad(arr[:, 3])
        phi = np.deg2rad(arr[:, 4])
        sim_all = arr[:, 5:]
        dx = np.cos(theta) * np.sin(phi)
        dy = np.sin(theta) * np.sin(phi)
        dz = np.cos(phi)
        rdf_dirs = np.stack([dx, dy, dz], axis=1)
        # RDF → FLU
        flu_orig = np.stack([rdf_orig[:, 2], -rdf_orig[:, 0], -rdf_orig[:, 1]], axis=1)
        flu_dirs = np.stack([rdf_dirs[:, 2], -rdf_dirs[:, 0], -rdf_dirs[:, 1]], axis=1)
        self._ray_origins = flu_orig
        self._ray_dirs = flu_dirs
        self._ray_scores = sim_all
        self._publish_shared_rays(flu_orig, flu_dirs, sim_all, sim_fields, msg.header.stamp)

    def _publish_shared_rays(self, origins, dirs, scores, sim_field_names, stamp):
        """Republish rays in FLU/local frame for gossip distribution.

        By default, pre-filtered to rays where a target column passes threshold —
        peers re-filter locally but starting from a smaller cloud cuts gossip
        bandwidth and the merged-ray count significantly.

        share_raw_rays bypasses this sender filter; each receiver merges own and
        peer rows before the unchanged compute_ray_groups filter and clustering.
        Only own rays are published, never the fused fleet cloud.

        VLFM is exempt: it ranks raw cosine similarities with no threshold, so a
        thresholded peer cloud would hand it a different distribution than its
        own rays. It shares everything and pays the bandwidth.

        Fields: x, y, z, dx, dy, dz, sim_0, sim_1, ...
        gossip_node translates only x,y,z; dx,dy,dz pass through unchanged.
        """
        from sensor_msgs.msg import PointField
        source_rows = len(origins)
        if (self._target_objects and not self._vlfm_baseline
                and not getattr(self, '_share_raw_rays', False)):
            label_indices = [self._query_labels.index(t)
                             for t in self._target_objects
                             if t in self._query_labels]
            if label_indices:
                relevant = scores[:, label_indices]
                keep = (relevant > self._score_threshold).any(axis=1)
                origins = origins[keep]
                dirs = dirs[keep]
                scores = scores[keep]
        n = len(origins)
        stats = getattr(self, '_ray_share_stats', None)
        if stats is not None:
            stats['source_rows'] += source_rows
            stats['wire_rows'] += n
            stats['snapshots'] += 1
            stats['last_source_rows'] = source_rows
            stats['last_wire_rows'] = n
        if n == 0 and not getattr(self, '_raw_ray_delta', False):
            return
        K = scores.shape[1]
        out = PointCloud2()
        out.header.stamp = stamp
        if (getattr(self, '_share_raw_rays', False)
                and stamp.sec == 0 and stamp.nanosec == 0):
            # RayFronts leaves this header unset. Stamp each actual input
            # callback, not each gossip heartbeat, so freshness is meaningful.
            out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'map'
        out.height = 1
        out.width = n
        out.is_bigendian = False
        out.is_dense = True
        names = ['x', 'y', 'z', 'dx', 'dy', 'dz'] + list(sim_field_names)
        out.fields = [
            PointField(name=nm, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, nm in enumerate(names)
        ]
        out.point_step = 4 * len(names)
        out.row_step = out.point_step * n
        flat = np.empty((n, len(names)), dtype=np.float32)
        flat[:, 0:3] = origins.astype(np.float32)
        flat[:, 3:6] = dirs.astype(np.float32)
        flat[:, 6:6 + K] = scores.astype(np.float32)
        out.data = flat.tobytes()
        if getattr(self, '_raw_ray_delta', False):
            from coordination_bringup.map_snapshot import write_ray_snapshot
            write_ray_snapshot(self._robot_name, serialize_message(out))
        self._shared_rays_pub.publish(out)

    def _poll_received_raw_rays(self):
        if self._boot_enu is None:
            return
        from coordination_bringup.map_snapshot import received_ray_snapshots
        # peer_last_seen is written by _on_peer_profile using the ROS clock.
        # Keep this admission check in that domain; cloud freshness below
        # intentionally remains monotonic wall time.
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        for source, data, version in received_ray_snapshots(self._robot_name, self._ray_received_files):
            # Stream discovery and admission use accepted, range-filtered gossip;
            # require planner peer liveness too, before consuming or ACKing.
            if now_sec - self._peer_state.peer_last_seen.get(source, float('-inf')) > self._PEER_TTL_S:
                continue
            try:
                cloud = deserialize_message(data, PointCloud2)
                parsed = self._peer_state._parse_shared_rays(cloud, self._boot_enu, self._alt_ground)
                stamp = cloud.header.stamp.sec + cloud.header.stamp.nanosec*1e-9
                self._peer_state.peer_rays[source] = parsed
                if stamp > self._peer_state.peer_ray_stamps.get(source, -1):
                    self._peer_state.peer_ray_stamps[source] = stamp
                    self._peer_state.peer_ray_received_at[source] = time.monotonic()
                    self._peer_state.peer_ray_updates[source] = self._peer_state.peer_ray_updates.get(source, 0)+1
                self._ray_received_files[source] = version
                revision = cloud.header.stamp.sec*1_000_000_000 + cloud.header.stamp.nanosec
                self._ray_ack_pub.publish(String(data=json.dumps({'source_robot':source,'revision':revision})))
            except (ValueError, RuntimeError) as exc:
                self.get_logger().error(f'raw ray ingestion failed: {exc}', throttle_duration_sec=10)

    def _xy_to_cells(self, xys: np.ndarray) -> np.ndarray:
        """(N,2) float XYs -> (N,2) int32 cell indices."""
        if xys.size == 0:
            return np.zeros((0, 2), dtype=np.int32)
        return np.floor(np.asarray(xys, dtype=np.float64)
                        / self._cell_size_m).astype(np.int32)

    def _stamp_cells_xy(self, xys: np.ndarray) -> None:
        """Mark every cell touching any point in `xys` (FLU local frame)."""
        cells = self._xy_to_cells(xys)
        if cells.shape[0] == 0:
            return
        self._observed_cells.update(map(tuple, cells.tolist()))

    def _stamp_raycast_cells(self, origin_xy: np.ndarray,
                             targets_xy: np.ndarray) -> None:
        """Stamp every cell on the 2D line from origin toward each target,
        stopping `pullback` metres SHORT of the frontier endpoint so the
        frontier cell itself stays unobserved. Otherwise we'd mark the frontier
        as explored, drop it on the next tick's cell filter, and falsely report
        the polygon as cleared."""
        if targets_xy is None or targets_xy.shape[0] == 0:
            return
        origin = np.asarray(origin_xy, dtype=np.float64).reshape(2)
        tgt = np.asarray(targets_xy, dtype=np.float64).reshape(-1, 2)
        delta = tgt - origin[None, :]
        dist = np.linalg.norm(delta, axis=1)
        nonzero = dist > 1e-6
        if not np.any(nonzero):
            return
        delta = delta[nonzero]
        dist = dist[nonzero]
        # Pull back from the frontier point
        pullback = 5
        clamp = np.minimum(dist, self._max_raycast_range_m) - pullback
        keep = clamp > 0.0
        if not np.any(keep):
            return
        delta = delta[keep]
        dist = dist[keep]
        clamp = clamp[keep]
        unit = delta / dist[:, None]
        end = origin[None, :] + unit * clamp[:, None]
        # Half-cell step ensures diagonal lines don't skip cells.
        step = max(self._cell_size_m * 0.5, 0.05)
        n_steps = int(np.ceil(float(clamp.max()) / step)) + 1
        ts = np.linspace(0.0, 1.0, n_steps)[None, :, None]
        starts = origin[None, None, :]
        ends = end[:, None, :]
        pts = starts + (ends - starts) * ts
        cells = self._xy_to_cells(pts.reshape(-1, 2))
        cells_unique = np.unique(cells, axis=0)
        self._observed_cells.update(map(tuple, cells_unique.tolist()))

    def _own_cell_centers_xy(self) -> np.ndarray:
        """Observed cells as (M,2) float64 cell-center XYs."""
        if not self._observed_cells:
            return np.zeros((0, 2), dtype=np.float64)
        arr = np.array(list(self._observed_cells), dtype=np.float64)
        return (arr + 0.5) * self._cell_size_m

    def _coverage_fraction(self, polygon_xy: np.ndarray,
                           observed_centers_xy: np.ndarray) -> float:
        """Fraction of search polygon area covered by observed cells.
        `observed_centers_xy` should be the merged own+peer cell centers so
        peers' coverage counts toward the gate too."""
        if polygon_xy is None or polygon_xy.shape[0] < 3:
            return 0.0
        poly_area = _polygon_area_xy(polygon_xy)
        if poly_area <= 0.0 or observed_centers_xy is None \
                or observed_centers_xy.shape[0] == 0:
            return 0.0
        in_poly = _points_in_polygon(observed_centers_xy[:, :2], polygon_xy)
        # Cells coming from peers may use a different grid origin, so
        # quantize merged centers onto our grid before counting unique cells.
        cells = np.floor(observed_centers_xy[in_poly]
                         / self._cell_size_m).astype(np.int64)
        if cells.shape[0] == 0:
            return 0.0
        unique = np.unique(cells, axis=0)
        covered_area = unique.shape[0] * (self._cell_size_m ** 2)
        return float(min(covered_area / poly_area, 1.0))

    def _own_confirmed_targets(self) -> list:
        """ConfirmedTarget AABBs from voxel_behavior's live clusters, plus the
        persistent visited instances so peers keep excluding them; 'visited' once
        the drone has passed within range, else 'observing'."""
        vb = self._behavior_manager.voxel_behavior
        out: list = []
        now_ts = float(self.get_clock().now().nanoseconds) * 1e-9
        for cid, bb in vb.target_voxel_clusters.items():
            label = vb.cluster_query_map.get(cid, '')
            if not label:
                continue
            if float(bb[2]) < self._MIN_BB_CENTER_Z:
                continue   # underground (rayfronts mapping error) — drop it
            status = ('visited'
                      if vb.is_visited(np.array(bb[:3], dtype=float),
                                       np.array(bb[3:6], dtype=float), label)
                      else 'observing')
            out.append(ConfirmedTarget(
                label=label,
                center=np.array(bb[:3], dtype=float),
                size=np.array(bb[3:6], dtype=float),
                status=status,
                confidence=float(vb.cluster_confidence.get(cid, 1.0)),
                ts=now_ts, source_ids=frozenset({self._my_id}),
            ))
        live_centers = [np.asarray(c.center, dtype=float) for c in out]
        for label, vcenter, vsize in vb.visited_instances:
            vc = np.asarray(vcenter, dtype=float)
            if any(float(np.linalg.norm(vc - lc)) <= 3.0 for lc in live_centers):
                continue
            out.append(ConfirmedTarget(
                label=label, center=vc, size=np.asarray(vsize, dtype=float),
                status='visited', confidence=1.0, ts=now_ts))
        return out

    def _obs_key(self, label, center):
        c = np.round(np.asarray(center, dtype=float)[:3] / 2.0).astype(int)
        return (label, int(c[0]), int(c[1]), int(c[2]))

    def _remember_observed_bbs(self, targets):
        """Retain hypotheses across ticks without collapsing unassociated BBs.

        In the BB ablation, source and occurrence distinguish boxes sharing a
        cache cell. Repeated identical snapshots update those slots instead of
        creating an extra task on every tick. Completed-instance filtering is
        independent of association and remains active.
        """
        counts = {}
        if not getattr(self, '_associate_bbs', True):
            targets = sorted(targets, key=lambda ct: (
                ct.label, tuple(ct.center), tuple(ct.size), tuple(sorted(ct.source_ids))))
        for ct in targets:
            key = self._obs_key(ct.label, ct.center)
            if not getattr(self, '_associate_bbs', True):
                key = (*key, tuple(sorted(ct.source_ids)))
                slot = counts.get(key, 0)
                counts[key] = slot + 1
                key = (*key, slot)
            if str(ct.status).lower() == 'visited':
                self._observed_bbs.pop(key, None)
            else:
                self._observed_bbs[key] = ct
        for key in list(self._observed_bbs):
            ct = self._observed_bbs[key]
            if self._bb_is_visited(ct.label, ct.center, ct.size):
                self._observed_bbs.pop(key, None)

    def _visited_match(self, label, center, size=None):
        """The visited fragment this BB is the same instance as (same label +
        xy overlap): (centre(3), size(3)), or None."""
        c = np.asarray(center, dtype=float)[:3]
        s = np.zeros(3) if size is None else np.asarray(size, dtype=float)[:3]
        for lab, ex in self._peer_visited_bbs:
            ex = np.asarray(ex, dtype=float)
            es = ex[3:6] if ex.size >= 6 else np.zeros(3)
            if lab == label and same_instance_xy(c, s, ex[:3], es):
                return ex[:3], es
        return None

    def _bb_is_visited(self, label, center, size=None) -> bool:
        return self._visited_match(label, center, size) is not None

    def _record_dropped_bb(self, label, center, size, reason, **extra) -> None:
        c = np.asarray(center, dtype=float)
        s = np.asarray(size, dtype=float)
        self._dropped_bbs.append({
            'label': str(label), 'reason': reason,
            'xy': [float(c[0]), float(c[1])],
            'size': [float(s[0]), float(s[1])], **extra})

    def _flush_auction_trace(self) -> None:
        """Append the pending solve trace (+ what the robot actually flew) as
        one JSONL line under results_dir — local disk, so it survives comms
        degradation and lands in the collected mission artifacts."""
        dbg = self._pending_trace
        if dbg is None:
            return
        self._pending_trace = None
        dbg['mode'] = self._behavior_mode
        dbg['waypoint'] = (
            [float(x) for x in np.asarray(self._target_waypoint).ravel()[:3]]
            if self._target_waypoint is not None else None)
        if not self._results_dir:
            return
        try:
            os.makedirs(self._results_dir, exist_ok=True)
            path = os.path.join(self._results_dir,
                                f'{self._robot_name}_auction_solve.jsonl')
            with open(path, 'a') as f:
                f.write(json.dumps(dbg) + '\n')
        except OSError as e:
            self.get_logger().warn(f'auction trace dump failed: {e}',
                                   throttle_duration_sec=30.0)

    _VISITED_DEDUP_M = VISIT_MATCH_M
    # Floor (AGL, ground=0) below which a confirmed BB is a rayfronts mapping
    # error (target spawned under the ground) and is dropped, not auctioned.
    _MIN_BB_CENTER_Z = -0.5

    def _add_visited(self, label, bb) -> None:
        """Add a visited target to the persistent visited set, deduped by the
        same-instance overlap test (same geometry as voxel_behavior)."""
        bb = np.asarray(bb, dtype=float)
        c, s = bb[:3], (bb[3:6] if bb.size >= 6 else np.zeros(3))
        if self._visited_match(label, c, s) is not None:
            return
        self._peer_visited_bbs.append((label, bb))

    def _house_boxes(self):
        """One fused box per physical target: union the observing boxes with the
        accumulated visited fragments (visited is sticky on AABB-union), so a
        house that's been reached is a single visited box — not a big observing
        box with small visited boxes inside it."""
        srcs = list(self._observed_bbs.values())
        for lab, bb in self._peer_visited_bbs:
            b = np.asarray(bb, dtype=float)
            srcs.append(ConfirmedTarget(label=lab, center=b[:3],
                                        size=(b[3:6] if b.size >= 6 else np.full(3, 1.0)),
                                        status='visited', confidence=1.0, ts=0.0))
        return (merge_house_boxes(srcs) if getattr(self, '_associate_bbs', True)
                else srcs)

    def _mark_reached(self, cur_pose) -> None:
        """Flag a target visited when the drone reaches it, judged against the
        fused/published AABB surface (the same boxes the auction and gossip use)
        rather than only the drifting live voxel cluster, and sharing
        VISIT_REACH_M with voxel_behavior so the two stay consistent."""
        vb = self._behavior_manager.voxel_behavior
        vb.mark_arrivals(cur_pose, VISIT_REACH_M)
        if cur_pose is None:
            return
        p = np.asarray(cur_pose, dtype=float)[:3]
        for h in self._house_boxes():
            if str(h.status).lower() == 'visited':
                continue
            c = np.asarray(h.center, dtype=float)
            s = np.asarray(h.size, dtype=float)
            if aabb_surface_dist(p, np.zeros(3), c, s) <= VISIT_REACH_M \
                    and not vb.is_visited(c, s, h.label):
                vb.visited_instances.append((h.label, c, s))

    def _fresh_peers(self, now) -> set:
        """Peers heard from within the TTL (stale peers' state is ignored)."""
        return {n for n, t in self._peer_state.peer_last_seen.items()
                if now - t <= self._PEER_TTL_S}

    def _peer_confirmed_targets_flat(self) -> list:
        """Flatten peers' peer_confirmed_targets into a ConfirmedTarget list. Static
        environment: a confirmed target persists regardless of the peer's position
        freshness (positions go stale, targets don't); visited-pruning removes it
        once serviced."""
        out: list = []
        for name, entries in self._peer_state.peer_confirmed_targets.items():
            for pct in entries:
                if (getattr(self, '_semantic_map_sharing', False)
                        and str(pct.status).lower() != 'visited'):
                    continue  # map mode derives every unfinished BB locally
                if float(np.asarray(pct.center, dtype=float)[2]) < self._MIN_BB_CENTER_Z:
                    # underground (rayfronts mapping error) — drop it
                    self._record_dropped_bb(
                        pct.label, np.asarray(pct.center, dtype=float),
                        np.asarray(pct.size, dtype=float), 'underground')
                    continue
                out.append(ConfirmedTarget(
                    label=pct.label,
                    center=np.asarray(pct.center, dtype=float),
                    size=np.asarray(pct.size, dtype=float),
                    # Keep all shared geometry. In the local-completion
                    # ablation a peer visit is not evidence that *I* visited
                    # this instance. Normalize before sticky visited fusion.
                    status=('observing' if not self._use_shared_completion
                            and str(pct.status).lower() == 'visited'
                            else pct.status),
                    confidence=pct.confidence,
                    ts=pct.ts,
                    source_ids=frozenset({self._peer_state.peer_ids[name]})
                    if name in self._peer_state.peer_ids else frozenset(),
                ))
        return out

    def _completed_target_labels(self) -> set:
        """Navigation's completion view; publishing own completion is unchanged."""
        completed = set(self._behavior_manager.completed_queries)
        if self._use_shared_completion:
            for peer_done in self._peer_state.peer_completed.values():
                completed.update(peer_done)
        return completed

    def _update_discoveries(self, ray_groups) -> None:
        """Build RayTargets + ConfirmedTargets → Discoveries, publish 2 topics.

        Publishes:
          /<robot>/raven_nav/confirmed_targets   (JSON for gossip)
          /<robot>/raven_nav/discoveries         (JSON for semantic_search_task
                                                  + GCS viz)
        """
        now_ts = float(self.get_clock().now().nanoseconds) * 1e-9

        # Combine own fragments locally (peak-aware) BEFORE transmit, so each
        # robot ships clean per-target boxes; the cross-robot step then fuses only
        # SIMILAR boxes (same target) and leaves dissimilar ones as distinct.
        own_cts = self._own_confirmed_targets()
        if getattr(self, '_associate_bbs', True):
            own_cts = merge_confirmed_targets(own_cts)
        peer_cts = self._peer_confirmed_targets_flat()
        merged_cts = own_cts + peer_cts
        if getattr(self, '_associate_bbs', True):
            merged_cts = merge_similar_targets(merged_cts)

        # Visited BBs gate ray exclusion / commitment release. peer_cts has
        # already removed peer completion status when using local completion.
        # consensus (own+peer) is the double-commit same-target key.
        def _bb(ct):
            return np.concatenate([np.asarray(ct.center, dtype=float),
                                   np.asarray(ct.size, dtype=float)])
        # Visited is monotonic: accumulate so a completed target stays excluded
        # even after the peer that visited it goes silent (TTL) or dies.
        for ct in (own_cts + peer_cts):
            if str(ct.status).lower() == 'visited':
                self._add_visited(ct.label, _bb(ct))
        self._remember_observed_bbs(merged_cts)
        self._consensus_bbs = [(ct.label, _bb(ct)) for ct in merged_cts]
        self._behavior_manager.voxel_behavior.peer_visited_bbs = [
            bb for _, bb in self._peer_visited_bbs]

        # Peer-OBSERVING BBs (label, bb, that peer's position) — lets a far
        # committed drone yield a target a closer peer is sitting on.
        fresh = self._fresh_peers(now_ts)
        self._peer_observing_bbs = []
        for name, entries in self._peer_state.peer_confirmed_targets.items():
            if name not in fresh:
                continue
            ppos = self._peer_state.peer_positions.get(name)
            for pct in entries:
                if str(pct.status).lower() == 'observing':
                    self._peer_observing_bbs.append((pct.label, _bb(pct), ppos))

        # Gossip OWN targets in global ENU (xy + boot via _local_to_world) so
        # peers and the GCS share one frame; own_cts stay local for the merge.
        if self._boot_enu is not None:
            own_world = [
                ConfirmedTarget(label=ct.label,
                                center=self._local_to_world(ct.center),
                                size=ct.size, status=ct.status,
                                confidence=ct.confidence, ts=ct.ts)
                for ct in own_cts
            ]
        else:
            own_world = own_cts
        if getattr(self, '_semantic_map_sharing', False):
            own_world = [ct for ct in own_world if str(ct.status).lower() == 'visited']
        self._confirmed_targets_pub.publish(
            String(data=confirmed_targets_to_json(own_world)))

        # Ray groups that pierce a known BB get absorbed onto that BB.
        known_bbs = []
        for i, ct in enumerate(merged_cts):
            bb = np.concatenate([ct.center, ct.size])
            known_bbs.append((i, ct.label, bb))

        polygon_xy = (self._search_area_xy
                      if isinstance(self._search_area_xy, np.ndarray)
                      and len(self._search_area_xy) >= 3 else None)

        ray_targets = build_targets(
            own_groups=ray_groups,
            peer_groups=[],
            known_bbs=known_bbs,
            polygon_xy=polygon_xy,
            now_ts=now_ts,
            associate_ray_bbs=getattr(self, '_associate_ray_bbs', True),
            associate_rays=getattr(self, '_associate_rays', True),
        )

        peer_names = list(self._peer_state.peer_confirmed_targets.keys())

        discoveries = build_discoveries(
            ray_targets=ray_targets,
            confirmed_targets=merged_cts,
            contributing_robot=self._robot_name,
            peer_contributions=peer_names,
            now_ts=now_ts,
        )

        self._discoveries_pub.publish(
            String(data=discoveries_to_json(discoveries)))

        self._update_target_events(discoveries)

        self._publish_discoveries_table(discoveries)

    # BB/ray bearing are both estimates; pad so a ray aimed at a short target
    # doesn't graze, while staying a real 3D test (overhead rays still miss).
    _PEER_BID_PAD_M = 3.0
    # Drop a peer's commits/bids/BBs if not heard from within this long (sim s):
    # a crashed/landed peer must not block targets forever.
    _PEER_TTL_S = 8.0
    # Age weight w: exactly 1.0 below this (>= 2 gossip periods, so healthy
    # comms solve identically on every robot), then linear to 0 at the TTL.
    _PEER_GRACE_S = 2.5

    def _ray_on_peer_bbs(self, origin, direction, label, bbs) -> bool:
        """True if the ray passes through a label-compatible BB. Padded 3D
        ray-AABB so a bearing aimed at a short ground target doesn't graze."""
        if not bbs:
            return False
        o = np.asarray(origin, dtype=float)
        d = np.asarray(direction, dtype=float)
        bl = (label or '').lower()
        for lab, bb in bbs:
            ll = lab.lower()
            if not (bl in ll or ll in bl):
                continue
            padded = np.asarray(bb, dtype=float).copy()
            padded[3:6] = padded[3:6] + 2.0 * self._PEER_BID_PAD_M
            hit, _t = ray_aabb_hits(o, d, padded, t_min_ahead=0.0)
            if hit:
                return True
        return False

    # Project a bearing this far to compare target positions, and the proximity
    # that counts as the same physical target. _TASK_MATCH_M is the single radius
    # shared by the consensus task clustering and same-target deconfliction.
    _RAY_PROJECT_M = 20.0
    _TASK_MATCH_M = 10.0
    _PEER_TARGET_MATCH_M = _TASK_MATCH_M
    _TASK_KEY_GRID = 6.0
    # Persistent ray-lead memory dedup radius + bearing-angle (matches the same
    # filtered ray across ticks; does NOT regroup — compute_ray_groups already
    # clustered at 45deg), and BB pad for the "points at a known BB" test. These
    # (looser) values are used for cross-robot peer-lead dedup and committed-lead
    # matching.
    _RAY_LEAD_MATCH_M = 3.0
    _RAY_LEAD_DIR_COS = float(np.cos(np.deg2rad(12.0)))
    _RAY_LEAD_BB_PAD_M = 0.5
    # Stricter thresholds for OWN-lead accumulation dedup only: only near-identical
    # own rays fuse, so distinct filtered rays stay as separate auction entries.
    # (Too strict → the same target re-adds across ticks as origin/bearing drift →
    # duplicate leads; tune here.)
    _RAY_LEAD_DEDUP_M = 1.5
    _RAY_LEAD_DEDUP_DIR_COS = float(np.cos(np.deg2rad(6.0)))

    def _lead_points_at_known_bb(self, o, d, label) -> bool:
        """The ray (o, d) pierces a same-label BB that's already observed
        (_observed_bbs) or visited (_peer_visited_bbs) -> the lead is resolved."""
        o = np.asarray(o, dtype=float)
        d = np.asarray(d, dtype=float)
        bl = (label or '').lower()
        cand = []
        for ct in (self._observed_bbs.values()
                   if getattr(self, '_associate_ray_bbs', True) else []):
            cl = (ct.label or '').lower()
            if bl in cl or cl in bl:
                cand.append((np.asarray(ct.center, float), np.asarray(ct.size, float)))
        for lab, bb in self._peer_visited_bbs:
            cl = (lab or '').lower()
            if bl in cl or cl in bl:
                b = np.asarray(bb, float)
                cand.append((b[:3], b[3:6]))
        for c, s in cand:
            bbarr = np.concatenate([c, s + self._RAY_LEAD_BB_PAD_M])
            if ray_aabb_hits(o, d, bbarr, t_min_ahead=0.0)[0]:
                return True
        return False

    def _lead_match(self, o, d, label, leads, match_m=None, dir_cos=None):
        """A stored lead matching bearing (o, d): same label, origin within
        match_m, direction within the angle (dir_cos). Defaults to the shared
        _RAY_LEAD_MATCH_M / _RAY_LEAD_DIR_COS used for peer + committed matching;
        _accumulate_ray_leads passes the stricter _RAY_LEAD_DEDUP_* so distinct
        own rays stay as separate auction entries."""
        match_m = self._RAY_LEAD_MATCH_M if match_m is None else match_m
        dir_cos = self._RAY_LEAD_DIR_COS if dir_cos is None else dir_cos
        o2 = np.asarray(o, float)[:2]
        d2 = np.asarray(d, float)[:2]
        nd = np.linalg.norm(d2)
        d2 = d2 / nd if nd > 1e-9 else d2
        for L in leads:
            if L['label'] != label:
                continue
            if np.linalg.norm(o2 - np.asarray(L['o'], float)[:2]) > match_m:
                continue
            ld = np.asarray(L['d'], float)[:2]
            ln = np.linalg.norm(ld)
            if ln > 1e-9 and float(np.dot(d2, ld / ln)) >= dir_cos:
                return L
        return None

    # A lead is "reached" once a drone has flown >=_RAY_CLEAR_AHEAD_M along its
    # bearing and is within _RAY_CLEAR_PERP_M of the line — it (and parallel
    # neighbours sharing that corridor) drop off the table.
    _RAY_CLEAR_AHEAD_M = 8.0
    _RAY_CLEAR_PERP_M = 2.5

    def _lead_reached(self, o, d, agent_pos) -> bool:
        o = np.asarray(o, dtype=float)
        d = np.asarray(d, dtype=float)
        nd = np.linalg.norm(d)
        if nd < 1e-9:
            return False
        d = d / nd
        for p in agent_pos.values():
            v = np.asarray(p, dtype=float)[:3] - o
            t = float(np.dot(v, d))
            if t < self._RAY_CLEAR_AHEAD_M:
                continue
            if float(np.linalg.norm(v - t * d)) <= self._RAY_CLEAR_PERP_M:
                return True
        return False

    def _is_same_committed_lead(self, origin, direction) -> bool:
        """True if the currently-committed bearing is the same lead (origin within
        _RAY_LEAD_MATCH_M and bearing within _RAY_LEAD_DIR_COS). When True we keep
        holding it instead of re-seeding, so the bearing-block hysteresis owns it."""
        co = self._committed_target_last_origin
        cd = self._committed_target_last_dir
        if co is None or cd is None:
            return False
        if float(np.linalg.norm(np.asarray(co, float)[:2]
                                - np.asarray(origin, float)[:2])) > self._RAY_LEAD_MATCH_M:
            return False
        a = np.asarray(cd, float)[:2]
        b = np.asarray(direction, float)[:2]
        na = float(np.linalg.norm(a))
        nb = float(np.linalg.norm(b))
        if na < 1e-6 or nb < 1e-6:
            return False
        return float(np.dot(a / na, b / nb)) >= self._RAY_LEAD_DIR_COS

    def _ensure_followable_lead(self, my_task) -> None:
        """Guarantee the assigned ray-lead is in ray_behavior's groups so the
        drone can navigate to it even when this tick's rays (or its own rayfronts)
        don't contain it — e.g. a persistent lead or a peer's lead. Without this a
        ray-assigned drone would drop to frontier."""
        o = np.asarray(self._committed_target_last_origin, dtype=float)
        d = np.asarray(self._committed_target_last_dir, dtype=float)
        nd = float(np.linalg.norm(d[:2]))
        if nd < 1e-6:
            return
        rg = self._behavior_manager.ray_behavior.ray_groups
        d2 = d[:2] / nd
        for g in rg:
            if g.label != my_task.label:
                continue
            gd = np.asarray(g.avg_dir, dtype=float)[:2]
            gn = float(np.linalg.norm(gd))
            if gn > 1e-6 and float(np.dot(d2, gd / gn)) >= self._RAY_LEAD_DIR_COS:
                return   # a real matching group already exists
        synth = RayGroup(label=my_task.label, ray_origins=o.reshape(1, 3),
                         ray_dirs=d.reshape(1, 3), ray_scores=np.ones((1, 1)))
        synth._finalize(self._cur_pose if self._cur_pose is not None else o)
        rg.append(synth)

    def _accumulate_ray_leads(self, ray_groups, all_completed, now, agent_pos) -> None:
        """Fold the current ray groups into the persistent lead memory (dedup by
        bearing, using the stricter _RAY_LEAD_DEDUP_* so distinct filtered rays
        stay as separate auction entries), then prune leads whose BB is
        observed/visited, that a drone has reached, or whose label completed. No
        TTL — leads persist until resolved."""
        targets = set(self._target_objects or [])
        # No ray association: update each previous track at most once. Never
        # fold two hypotheses from the current snapshot into the same lead.
        temporal_candidates = list(self._ray_leads)
        for g in ray_groups:
            if g.num_rays <= 0 or g.label in all_completed:
                continue
            if targets and g.label not in targets:
                continue
            o = np.asarray(g.avg_origin, dtype=float)
            d = np.asarray(g.avg_dir, dtype=float)
            score = float(getattr(g, 'avg_score', 0.0))
            if self._lead_points_at_known_bb(o, d, g.label):
                continue
            # Already serviced (a drone reached this lead): don't let the live
            # rays re-spawn it, else the drone oscillates back to it.
            if self._lead_served(g.label, o):
                continue
            m = self._lead_match(o, d, g.label,
                                 self._ray_leads if getattr(self, '_associate_rays', True)
                                 else temporal_candidates,
                                 match_m=self._RAY_LEAD_DEDUP_M,
                                 dir_cos=self._RAY_LEAD_DEDUP_DIR_COS)
            if m is not None:
                m['o'], m['d'], m['ts'], m['score'] = o, d, now, score
                if not getattr(self, '_associate_rays', True):
                    temporal_candidates = [x for x in temporal_candidates if x is not m]
            else:
                self._ray_leads.append(
                    {'o': o, 'd': d, 'label': g.label, 'ts': now, 'score': score})
        kept = []
        for L in self._ray_leads:
            if L['label'] in all_completed:
                continue
            if self._lead_points_at_known_bb(L['o'], L['d'], L['label']):
                continue
            if self._lead_reached(L['o'], L['d'], agent_pos):
                # Reached the ray's waypoint → record serviced so it stays gone.
                self._add_served_lead(L['label'], L['o'])
                continue
            kept.append(L)
        self._ray_leads = kept

    _LEAD_SERVICE_RADIUS_M = 6.0
    _LEAD_ALIGN_COS = 0.82   # ~35 deg: a neighboring ray group "same direction"

    def _build_consensus_tasks(self, ray_groups, all_completed, polygon_xy, now_ts,
                               agent_pos):
        """Unified shared task list: confirmed BBs + accumulated ray-leads. Each
        filtered ray is its own lead (like a frontier, separated by query + angle)
        — no triangulation into waypoints. Leads come from persistent memory, so
        the table expands as detections arrive and prunes when a lead's BB is
        observed/visited or a drone reaches it."""
        targets = set(self._target_objects or [])
        known_bbs = []
        items = []
        # 1. One fused box per house; the still-OBSERVING ones are tasks. Visited
        # houses are excluded here (they show as one visited box in the table).
        houses = self._house_boxes()
        cts = sorted((h for h in houses if str(h.status).lower() != 'visited'),
                     key=lambda ct: (str(ct.label), float(ct.center[0]),
                                     float(ct.center[1]), float(ct.center[2])))
        for i, ct in enumerate(cts):
            c = np.asarray(ct.center, dtype=float)
            size = np.asarray(ct.size, dtype=float)
            if targets and ct.label not in targets:
                self._record_dropped_bb(ct.label, c, size, 'not-target-label')
                continue
            if ct.label in all_completed:
                self._record_dropped_bb(ct.label, c, size, 'completed')
                continue
            m = self._visited_match(ct.label, c, size)
            if m is not None:
                mc, ms = m
                self._record_dropped_bb(
                    ct.label, c, size, 'visited-dedup',
                    match_xy=[float(mc[0]), float(mc[1])],
                    match_size=[float(ms[0]), float(ms[1])],
                    centre_dist=float(np.linalg.norm(c[:2] - mc[:2])),
                    surface_gap=float(aabb_surface_dist(c, size, mc, ms)))
                continue
            known_bbs.append((i, ct.label, np.concatenate([c, size])))
            items.append((ct.label, c, size, 'bb-observing', None, None,
                          float(getattr(ct, 'confidence', 0.0)),
                          None if (self._share_bbs or getattr(self, '_semantic_map_sharing', False))
                          else ct.source_ids))
        # 2. Accumulate current rays into persistent memory, then emit each lead
        # directly as a ray task (origin + bearing). No triangulation: it only
        # confirms rays against a BB, which the BB-prune already handles.
        self._accumulate_ray_leads(ray_groups, all_completed, now_ts, agent_pos)
        combined = [dict(L, source_ids={self._my_id}) for L in self._ray_leads]
        # Static environment: a peer's reported rays persist after the peer goes
        # position-stale (the target is still there). Resolution-based pruning
        # (points-at-known-BB / reached / completed) removes them, not peer TTL.
        for name, pleads in self._peer_state.peer_ray_leads.items():
            for pl in pleads:
                if targets and pl['label'] not in targets:
                    continue
                if pl['label'] in all_completed:
                    continue
                if self._lead_points_at_known_bb(pl['o'], pl['d'], pl['label']):
                    continue
                if self._lead_reached(pl['o'], pl['d'], agent_pos):
                    continue
                if self._lead_served(pl['label'], pl['o']):
                    continue
                match = (self._lead_match(pl['o'], pl['d'], pl['label'], combined)
                         if getattr(self, '_associate_rays', True) else None)
                pid = self._peer_state.peer_ids.get(name)
                sources = {pid} if pid is not None else set()
                if match is None:
                    combined.append(dict(pl, source_ids=sources))
                else:
                    match['source_ids'].update(sources)
        for L in combined:
            o = np.asarray(L['o'], dtype=float)
            # Sanity gate: a lead outside the altitude band is a bad frame
            # transform (e.g. an underground peer lead) — never make it a goal.
            if not (self._min_altitude <= float(o[2]) <= self._max_altitude):
                continue
            d = np.asarray(L['d'], dtype=float)
            items.append((L['label'], o, np.zeros(3), 'ray', o, d,
                          float(L.get('score', 0.0)),
                          None if self._share_rays else L['source_ids']))
        tasks = bid_manager.build_tasks(
            items, self._TASK_MATCH_M, self._TASK_KEY_GRID,
            associate_bbs=getattr(self, '_associate_bbs', True))
        # Re-check merged BB boxes against the visited set. build_tasks unions BB
        # fragments within TASK_MATCH_M, so the merged task box can grow to overlap
        # an already-visited instance that each individual fragment did NOT match
        # (per-fragment _visited_match ran before this union). Left in, that task
        # is handed out as a live assignment the behavior refuses to service
        # (it deems the box visited) — the drone then holds a dead assignment and
        # explores instead. Drop it here so auction & behavior agree on 'visited'.
        kept_tasks = []
        for t in tasks:
            if t.status == 'bb-observing' and self._bb_is_visited(
                    t.label, t.centroid, t.size):
                self._record_dropped_bb(
                    t.label, t.centroid, t.size, 'visited-postmerge')
                continue
            kept_tasks.append(t)
        return kept_tasks

    def _lead_served(self, label, point) -> bool:
        """True if this lead was already serviced (own or peer), within match."""
        p = np.asarray(point, dtype=float)
        bl = (label or '').lower()
        served = self._served_leads + [
            s for lst in self._peer_state.peer_served_leads.values() for s in lst]
        for lab, c in served:
            ll = (lab or '').lower()
            if (bl in ll or ll in bl) and float(np.linalg.norm(
                    p[:2] - np.asarray(c, float)[:2])) <= self._TASK_MATCH_M:
                return True
        return False

    def _add_served_lead(self, label, point) -> None:
        p = np.asarray(point, dtype=float)[:3]
        for lab, c in self._served_leads:
            if lab == label and float(np.linalg.norm(
                    p[:2] - np.asarray(c, float)[:2])) <= self._VISITED_DEDUP_M:
                return
        self._served_leads.append((label, p))

    def _mark_lead_serviced_if_reached(self, my_task, ray_groups) -> None:
        """Retire only a DEAD ray-lead: the drone reached it but no same-label ray
        still points there (nothing was actually there). A live lead — rays still
        present — is left alone; it becomes a BB and is handled by the normal
        visited path. Serviced leads are gossiped so peers drop them too."""
        if my_task is None or my_task.status not in ('ray', 'ray-localized'):
            return
        if self._cur_pose is None:
            return
        pt = np.asarray(my_task.centroid, dtype=float)
        if float(np.linalg.norm(self._cur_pose[:2] - pt[:2])) > self._LEAD_SERVICE_RADIUS_M:
            return
        bl = (my_task.label or '').lower()
        rays_present = False
        for g in ray_groups:
            gl = (g.label or '').lower()
            if not (bl in gl or gl in bl) or g.num_rays <= 0:
                continue
            if float(np.linalg.norm(
                    np.asarray(g.avg_origin, float)[:2] - pt[:2])) <= self._TASK_MATCH_M \
                    or self._points_near(pt, self._ray_point(g.avg_origin, g.avg_dir)):
                rays_present = True
                break
        if not rays_present:
            self._add_served_lead(my_task.label, pt)

    def _stalled_commitment_target(self, my_task):
        """The target to give up on, when holding it has stopped producing
        travel — else None.

        `_mark_lead_serviced_if_reached` retires only a *dead* lead: reached,
        with no same-label ray still pointing at it. A lead sitting on the drone
        stays live indefinitely (rays keep arriving), and since the bid is
        -distance it also wins every auction, so the robot holds it for the whole
        window. Net displacement is what separates that from real pursuit: a
        robot that has not left a 15 m circle in 60 s is not servicing anything,
        however many rays agree with it."""
        if my_task is None or self._cur_pose is None:
            return None
        pt = np.asarray(my_task.centroid, dtype=float)
        return self._goal_progress.update(self._cur_pose, pt)

    def _release_stalled_commitment(self, my_task) -> None:
        """Drop a stalled assignment and suppress the lead so the next auction
        hands out something else. Ray leads are gossiped as served so peers drop
        them too; the cooldown in the monitor keeps it from being re-taken
        immediately."""
        if self._stalled_commitment_target(my_task) is None:
            return
        pt = np.asarray(my_task.centroid, dtype=float)
        self.get_logger().warn(
            f'[coord] no net progress in '
            f'{self._goal_progress.progress_timeout_s:.0f}s while committed to '
            f'{my_task.label} @ ({pt[0]:.0f},{pt[1]:.0f}) — releasing it and '
            f'falling back to exploration')
        if my_task.status in ('ray', 'ray-localized'):
            self._add_served_lead(my_task.label, pt)
        self._assigned_target = None
        self._committed_to_assigned = False
        self._committed_bb_center = None
        self._committed_target_last_origin = None
        self._committed_target_last_dir = None

    def _agent_positions(self, fresh_peers):
        """{agent_id: xyz} for me + fresh peers with a known position."""
        pos = {self._my_id: np.asarray(self._cur_pose, dtype=float)}
        if not getattr(self, '_use_peer_allocation_state', True):
            return pos
        for name in fresh_peers:
            pid = self._peer_state.peer_ids.get(name)
            p = self._peer_state.peer_positions.get(name)
            if pid is not None and p is not None:
                pos[pid] = np.asarray(p, dtype=float)
        return pos

    def _agent_waypoints(self, fresh_peers):
        """{agent_id: xyz} of where each agent is currently heading (its committed
        waypoint), for me + fresh peers. Feeds the consensus peer-heading
        repulsion so a drone isn't sent toward a target another drone is already
        flying to. My own entry uses the last committed waypoint — the same value
        peers hold for me via gossip at solve time (behavior runs after assign)."""
        wps = {}
        if self._target_waypoint is not None:
            wps[self._my_id] = np.asarray(self._target_waypoint, dtype=float)
        if not getattr(self, '_use_peer_allocation_state', True):
            return wps
        for name in fresh_peers:
            pid = self._peer_state.peer_ids.get(name)
            wp = self._peer_state.peer_waypoints.get(name)
            if pid is not None and wp is not None:
                wps[pid] = np.asarray(wp, dtype=float)
        return wps

    def _peer_weights_by_name(self, now) -> dict:
        """{name: w} age weight: 1.0 within the grace, linear to 0 at the TTL."""
        ws = {}
        if not getattr(self, '_use_peer_allocation_state', True):
            return ws
        for name, t in self._peer_state.peer_last_seen.items():
            age = now - t
            if age <= self._PEER_GRACE_S:
                ws[name] = 1.0
            elif age >= self._PEER_TTL_S:
                ws[name] = 0.0
            else:
                ws[name] = (self._PEER_TTL_S - age) / (
                    self._PEER_TTL_S - self._PEER_GRACE_S)
        return ws

    def _agent_weights(self, now, fresh_peers) -> dict:
        """{agent_id: w} for me + fresh peers."""
        by_name = self._peer_weights_by_name(now)
        ws = {self._my_id: 1.0}
        if not getattr(self, '_use_peer_allocation_state', True):
            return ws
        for name in fresh_peers:
            pid = self._peer_state.peer_ids.get(name)
            if pid is not None:
                ws[pid] = by_name.get(name, 0.0)
        return ws

    def _agent_explore_dists(self, my_explore, fresh_peers):
        dists = {self._my_id: my_explore} if my_explore >= 0.0 else {}
        if not getattr(self, '_use_peer_allocation_state', True):
            return dists
        for name in fresh_peers:
            pid = self._peer_state.peer_ids.get(name)
            d = self._peer_state.peer_explore_dist.get(name)
            if pid is not None and d is not None and d >= 0.0:
                dists[pid] = d
        return dists

    def _planning_peer_state(self):
        """Mask allocation inputs, preserving received observations and coverage.

        The received cache remains intact for frame transforms and diagnostics.
        Only the high-level navigation behaviors consume this masked view.
        """
        if getattr(self, '_use_peer_allocation_state', True):
            return self._peer_state
        state = SimpleNamespace(**vars(self._peer_state))
        for field in ('peer_positions', 'peer_waypoints', 'peer_nav_modes',
                      'peer_bids', 'peer_explore_dist', 'peer_committed_instance',
                      'peer_committed_target', 'peer_conavgpt_assignment'):
            setattr(state, field, {})
        return state

    def _explore_bid_dist(self) -> float:
        """XY distance to my nearest viable frontier (altitude + polygon +
        observed-zone + blacklist filtered). -1.0 = none."""
        if (self._frontiers is None or self._frontiers.shape[0] == 0
                or self._cur_pose is None):
            return -1.0
        fr = np.asarray(self._frontiers, dtype=np.float64)
        pts = np.stack([fr[:, 2], -fr[:, 0], -fr[:, 1]], axis=1)   # RDF -> FLU
        pts = pts[(pts[:, 2] >= self._min_altitude)
                  & (pts[:, 2] <= self._max_altitude)]
        if (pts.shape[0] > 0 and self._search_area_xy is not None
                and len(self._search_area_xy) >= 3):
            pts = pts[_points_in_polygon(pts[:, :2], self._search_area_xy)]
        if pts.shape[0] > 0:
            own = self._own_cell_centers_xy()
            chunks = ([own] if own.shape[0] > 0 else []) + [
                pz for pz in self._peer_state.peer_completed_zones.values()
                if pz is not None and pz.shape[0] > 0]
            if chunks:
                cells = _cells_set_from_xys(
                    np.vstack(chunks), self._cell_size_m)
                if cells:
                    pts = pts[~_cells_observed_mask(
                        pts[:, :2], cells, self._cell_size_m)]
        bl = self._behavior_manager.frontier_behavior._blacklist_array()
        if pts.shape[0] > 0 and bl.shape[0] > 0:
            pts = pts[_nearest_dist(pts[:, :2], bl) > BLACKLIST_RADIUS_M]
        if pts.shape[0] == 0:
            return -1.0
        return float(np.min(np.linalg.norm(
            pts[:, :2] - np.asarray(self._cur_pose)[:2][None, :], axis=1)))

    def _ray_point(self, origin, direction) -> np.ndarray:
        d = np.asarray(direction, dtype=float)
        n = float(np.linalg.norm(d))
        o = np.asarray(origin, dtype=float)
        return o + (d / n) * self._RAY_PROJECT_M if n > 1e-6 else o

    def _points_near(self, a, b) -> bool:
        return float(np.linalg.norm(
            np.asarray(a, float)[:2] - np.asarray(b, float)[:2])) \
            <= self._PEER_TARGET_MATCH_M

    def _point_near_bbs(self, pt, label, bbs) -> bool:
        if not bbs:
            return False
        bl = (label or '').lower()
        for lab, bb in bbs:
            ll = lab.lower()
            if (bl in ll or ll in bl) and self._points_near(
                    pt, np.asarray(bb, float)[:3]):
                return True
        return False

    # A peer observing a target must be at least this much closer to it than us
    # before we yield our committed ray (margin avoids flip-flop near-equidistant).
    _OBSERVER_TAKEOVER_MARGIN_M = 5.0

    def _ray_yields_to_observer(self, origin, direction, label) -> bool:
        """True if my ray points at a BB a peer is OBSERVING and that peer is
        clearly closer to it — yield so the closer (voxel-mode) drone takes it.
        Applies even to my own committed ray."""
        if (not getattr(self, '_associate_ray_bbs', True)
                or self._independent_greedy
                or not getattr(self, '_use_peer_allocation_state', True)):
            return False
        bbs = getattr(self, '_peer_observing_bbs', None)
        if not bbs or self._cur_pose is None:
            return False
        o = np.asarray(origin, dtype=float)
        d = np.asarray(direction, dtype=float)
        my_pt = self._ray_point(origin, direction)
        bl = (label or '').lower()
        for lab, bb, ppos in bbs:
            if ppos is None:
                continue
            ll = lab.lower()
            if not (bl in ll or ll in bl):
                continue
            center = np.asarray(bb, dtype=float)[:3]
            padded = np.asarray(bb, dtype=float).copy()
            padded[3:6] = padded[3:6] + 2.0 * self._PEER_BID_PAD_M
            if not (ray_aabb_hits(o, d, padded, t_min_ahead=0.0)[0]
                    or self._points_near(my_pt, center)):
                continue
            peer_d = float(np.linalg.norm(np.asarray(ppos, float)[:2] - center[:2]))
            my_d = float(np.linalg.norm(self._cur_pose[:2] - center[:2]))
            if peer_d + self._OBSERVER_TAKEOVER_MARGIN_M < my_d:
                return True
        return False

    def _ray_off_limits(self, g, polygon_xy, peer_committed) -> bool:
        """Off-limits if the ray points at a target already visited (any drone),
        one a peer is committed to / heading toward, or one a peer is observing
        from clearly closer — geometric same-instance OR forward-point proximity
        (robust to triangulation flicker). Our own committed instance is never
        off-limits to us unless a closer peer is observing it."""
        if self._ray_yields_to_observer(g.avg_origin, g.avg_dir, g.label):
            return True
        my_pt = self._ray_point(g.avg_origin, g.avg_dir)
        visited = getattr(self, '_peer_visited_bbs', None)
        if self._ray_on_peer_bbs(g.avg_origin, g.avg_dir, g.label, visited) \
                or self._point_near_bbs(my_pt, g.label, visited):
            return True
        if not getattr(self, '_associate_rays', True):
            return False
        if (self._committed_to_assigned
                and self._assigned_target == g.label
                and self._committed_target_last_dir is not None
                and (self._same_instance(
                        g.avg_origin, g.avg_dir,
                        self._committed_target_last_origin,
                        self._committed_target_last_dir, g.label, polygon_xy)
                     or self._points_near(my_pt, self._ray_point(
                        self._committed_target_last_origin,
                        self._committed_target_last_dir)))):
            return False
        for (_n, pl, po, pd, _pid) in peer_committed:
            if pl != g.label:
                continue
            if self._same_instance(g.avg_origin, g.avg_dir, po, pd,
                                   g.label, polygon_xy) \
                    or self._points_near(my_pt, self._ray_point(po, pd)):
                return True
        return False

    def _rays_share_bb(self, o1, d1, o2, d2, label) -> bool:
        """True if a consensus BB (label-compatible) that BOTH rays pass through
        exists — a same-target signal independent of triangulation."""
        if not getattr(self, '_associate_ray_bbs', True):
            return False
        bbs = getattr(self, '_consensus_bbs', None)
        if not bbs:
            return False
        o1 = np.asarray(o1, float); d1 = np.asarray(d1, float)
        o2 = np.asarray(o2, float); d2 = np.asarray(d2, float)
        bl = (label or '').lower()
        for lab, bb in bbs:
            ll = lab.lower()
            if not (bl in ll or ll in bl):
                continue
            padded = np.asarray(bb, float).copy()
            padded[3:6] = padded[3:6] + 2.0 * self._PEER_BID_PAD_M
            if (ray_aabb_hits(o1, d1, padded, t_min_ahead=0.0)[0]
                    and ray_aabb_hits(o2, d2, padded, t_min_ahead=0.0)[0]):
                return True
        return False

    def _same_instance(self, o1, d1, o2, d2, label, polygon_xy) -> bool:
        """Two bearings point at the same physical target: triangulation OR a
        shared consensus BB (the latter catches wide-baseline triangulation
        misses once a BB exists)."""
        if not getattr(self, '_associate_rays', True):
            return False
        a = SimpleNamespace(label=label, avg_origin=np.asarray(o1, float),
                            avg_dir=np.asarray(d1, float))
        b = SimpleNamespace(label=label, avg_origin=np.asarray(o2, float),
                            avg_dir=np.asarray(d2, float))
        same, _, _ = is_same_target(a, b, polygon_xy)
        return bool(same) or self._rays_share_bb(o1, d1, o2, d2, label)

    def _ray_pin_cost(self, g, prev_o, prev_d) -> float:
        """Cost (lower=better) for following a ray as the committed instance:
        weighted toward the same direction as the previous ray and an origin
        moving along it; falls back to closeness with no prior bearing."""
        cost = float(g.avg_dist_to_robot)
        if not self._ray_bearing_persistence or prev_o is None or prev_d is None:
            return cost
        pd = np.asarray(prev_d, float); pd = pd / (np.linalg.norm(pd) + 1e-6)
        gd = np.asarray(g.avg_dir, float); gd = gd / (np.linalg.norm(gd) + 1e-6)
        cost += 20.0 * (1.0 - float(np.dot(gd, pd)))
        rel = np.asarray(g.avg_origin, float) - np.asarray(prev_o, float)
        rn = float(np.linalg.norm(rel))
        if rn > 1.0:
            cost += 20.0 * (1.0 - float(np.dot(rel / rn, pd)))
        return cost

    def _select_ray_group(self, cands, now):
        """Follow a ray group, optionally retaining the prior bearing.

        Disabling persistence removes directional/origin score penalties and
        bypasses both the relative-improvement threshold and minimum hold time.
        """
        def _pin(g):
            return self._ray_pin_cost(
                g, self._committed_target_last_origin,
                self._committed_target_last_dir)
        best = min(cands, key=_pin)
        chosen = best
        held = self._match_committed_group(cands)
        if (self._ray_bearing_persistence and held is not None and held is not best
                and self._committed_bearing_lock_ts is not None):
            held_c = _pin(held)
            margin = self._commit_swap_frac * (abs(held_c) + 1e-6)
            held_for = now - self._committed_bearing_lock_ts
            if not (_pin(best) < held_c - margin
                    and held_for >= self._commit_min_hold_s):
                chosen = held
        if held is None or chosen is not held:
            self._committed_bearing_lock_ts = now
        return chosen

    def _match_committed_group(self, cands):
        """Candidate ray group matching the currently-held committed bearing
        (same_ray_group), or None."""
        if (self._committed_target_last_dir is None
                or self._committed_target_last_origin is None):
            return None
        prev = SimpleNamespace(
            label=self._assigned_target,
            avg_dir=np.asarray(self._committed_target_last_dir, dtype=float),
            avg_origin=np.asarray(self._committed_target_last_origin, dtype=float))
        for g in cands:
            if same_ray_group(prev, g):
                return g
        return None

    def _fresh_peer_committed_instances(self, now):
        """[(name, label, origin, dir, pid)] of peers whose committed instance is
        fresh (last seen within the TTL)."""
        if (self._independent_greedy
                or not getattr(self, '_use_peer_allocation_state', True)):
            return []
        out = []
        for name, inst in self._peer_state.peer_committed_instance.items():
            if now - self._peer_state.peer_last_seen.get(name, 0.0) > self._PEER_TTL_S:
                continue
            pid = self._peer_state.peer_ids.get(name)
            if pid is None:
                continue
            lbl, o, d = inst
            out.append((name, lbl, o, d, pid))
        return out

    # Match radius for treating a discovery as an already-logged instance, so a
    # drifting centroid (which flips _stable_id) isn't logged twice.
    _EVENT_MATCH_DIST_M = 8.0

    def _match_event(self, label: str, pos_enu: np.ndarray):
        """Existing event dict for this instance (same label, nearest centroid
        within _EVENT_MATCH_DIST_M), or None."""
        best = None
        best_d = self._EVENT_MATCH_DIST_M
        for ev in self._target_events:
            if ev['label'] != label:
                continue
            d = float(np.linalg.norm(np.asarray(ev['pos_enu']) - pos_enu))
            if d <= best_d:
                best_d = d
                best = ev
        return best

    def _update_target_events(self, discoveries) -> None:
        """Record first discovery/confirmation/visit time per target, once each.

        Milestones: discovered = any Discovery (ray bearing or AABB); confirmed
        = first AABB (either status); visited = first AABB with status
        'visited' (never set in the frontier baseline)."""
        if self._boot_enu is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        targets = set(self._target_objects or [])
        for d in discoveries:
            if targets and d.label not in targets:
                continue
            pos_enu = self._local_to_world(d.position)
            has_aabb = d.size is not None
            is_visited = has_aabb and str(d.status).lower() == 'visited'
            ev = self._match_event(d.label, pos_enu)
            if ev is None:
                ev = {
                    'label': d.label,
                    'instance_id': d.instance_id,
                    'pos_enu': pos_enu.tolist(),
                    'first_discovered_ts': now,
                    'first_confirmed_ts': None,
                    'first_visited_ts': None,
                }
                self._target_events.append(ev)
                self.get_logger().info(
                    f'[event] DISCOVERED {d.label} '
                    f'@ENU=({pos_enu[0]:.1f},{pos_enu[1]:.1f},{pos_enu[2]:.1f}) '
                    f't={now:.2f}')
            else:
                # Keep the freshest centroid (AABB centre beats a ray bearing).
                if has_aabb:
                    ev['pos_enu'] = pos_enu.tolist()
                    ev['instance_id'] = d.instance_id
            if has_aabb and ev['first_confirmed_ts'] is None:
                ev['first_confirmed_ts'] = now
                self.get_logger().info(
                    f'[event] CONFIRMED {d.label} (AABB, status={d.status}) '
                    f'@ENU=({pos_enu[0]:.1f},{pos_enu[1]:.1f},{pos_enu[2]:.1f}) '
                    f't={now:.2f}')
            if is_visited and ev['first_visited_ts'] is None:
                ev['first_visited_ts'] = now
                self.get_logger().info(
                    f'[event] VISITED {d.label} '
                    f'@ENU=({pos_enu[0]:.1f},{pos_enu[1]:.1f},{pos_enu[2]:.1f}) '
                    f't={now:.2f}')

    def _drain_intent_log(self, behavior) -> None:
        """Move a baseline behavior's pursue/release records into the result
        log, converted from the local 'map' frame to world ENU.

        This is what a baseline can offer in place of raven's `my_task`: the
        target it deliberately went after, and when. Without it a visit can
        only be scored on proximity, which credits a drone that happened to fly
        over an object exactly as much as one that was sent to it — and credits
        a drone that chased a 'house' and passed a gas tank instead."""
        # Hold, don't drop, until the GPS anchor lands: the records carry their
        # own timestamps, so a deferred flush is lossless, and the first seconds
        # of a run are when the first target is picked up.
        if self._boot_enu is None or not behavior.intent_log:
            return
        pending, behavior.intent_log = behavior.intent_log, []
        for rec in pending:
            p = self._local_to_world(np.asarray(rec['pos'], dtype=float))
            ev = {k: v for k, v in rec.items() if k != 'pos'}
            ev['pos_enu'] = p.tolist()
            if self._mission_start_ts is not None:
                ev['rel_s'] = rec['t'] - self._mission_start_ts
            self._intent_events.append(ev)
            why = f" why={rec['why']}" if rec.get('why') else ''
            self.get_logger().info(
                f"[intent] {rec['kind'].upper()} {rec['label'] or '?'} "
                f"@ENU=({p[0]:.1f},{p[1]:.1f},{p[2]:.1f}) "
                f"via={rec['via']}{why} t={rec['t']:.2f}")

    def _maybe_dump_results(self, force: bool = False) -> None:
        """Write the result JSON, throttled to the dump period unless forced."""
        if not self._results_dir:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if not force:
            if self._results_dump_period_s <= 0.0:
                return
            if (now - self._last_results_dump_ts) < self._results_dump_period_s:
                return
        self._last_results_dump_ts = now
        self._write_results()

    def _on_set_parameters(self, params) -> SetParametersResult:
        """Live-toggle the navigation-command gate via `ros2 param set`."""
        for p in params:
            if p.name == 'nav_output_enabled':
                self._nav_output_enabled = bool(p.value)
                self.get_logger().warn(
                    f'[raven] nav_output_enabled -> {self._nav_output_enabled} '
                    f'({"emitting" if self._nav_output_enabled else "SUPPRESSING"}'
                    ' global_plan)')
        return SetParametersResult(successful=True)

    def _local_to_world(self, p) -> np.ndarray:
        """Local 'map' point → annotation/world frame: add boot ENU in X/Y, but
        keep Z as AGL (ground-relative). boot_enu[2] = alt_ground - origin_alt
        reflects the scene-vs-datum altitude gap, which the ground-relative GT
        annotations don't have — adding it would lift detections ~tens of m."""
        b = self._boot_enu
        p = np.asarray(p, dtype=float)
        return np.array([p[0] + b[0], p[1] + b[1], p[2]], dtype=float)

    def _world_to_local(self, p) -> np.ndarray:
        """Inverse of _local_to_world: subtract boot ENU in X/Y, keep Z as AGL."""
        b = self._boot_enu
        p = np.asarray(p, dtype=float)
        return np.array([p[0] - b[0], p[1] - b[1], p[2]], dtype=float)

    # ── Co-NavGPT round I/O ──────────────────────────────────────────────────
    #
    # EVERY coordinate on these wires is global ENU, because every robot's
    # local 'map' frame is anchored on its OWN boot GPS — robot_1's (0,0) and
    # robot_2's (0,0) are different places. The behavior only ever sees the
    # local frame; the lift happens here, on the way out, and the drop back
    # happens here too, on the way in.

    def _conavgpt_assignment_cb(self, msg: String) -> None:
        self._conavgpt_apply_assignment(msg.data, 'own')

    def _conavgpt_apply_assignment(self, raw, source: str) -> None:
        if not self._conavgpt_baseline or not raw:
            return
        try:
            payload = json.loads(str(raw))
        except (json.JSONDecodeError, TypeError):
            self.get_logger().warn(
                f'[conavgpt] unparseable assignment from {source}',
                throttle_duration_sec=10.0)
            return
        if not isinstance(payload, dict):
            return
        # A `regions` echo is the only coordinate-bearing part of an
        # assignment; it arrives in global ENU and has to come back down into
        # this robot's local frame before it can be flown to.
        w2l = self._world_to_local if self._boot_enu is not None else None
        self._behavior_manager.conavgpt_behavior.consume_assignment(
            payload, self._my_id, world_to_local=w2l,
            debug_logger=self.get_logger())

    def _conavgpt_ctx(self, fresh_peers) -> dict:
        """Round inputs only the CoNavGPT baseline needs."""
        return {
            'is_leader': self._my_id == self._conavgpt_leader_id,
            'query': ', '.join(self._target_objects or []),
            'fresh_peers': fresh_peers,
            'found_targets': [
                (h.label, np.asarray(h.center, dtype=float))
                for h in self._house_boxes()],
        }

    def _conavgpt_request_to_global(self, req: dict) -> dict:
        """Lift a local-'map' assign_request into the shared global ENU frame."""
        def _xy(x, y):
            g = self._local_to_world(np.array([float(x), float(y), 0.0]))
            return float(g[0]), float(g[1])

        out = dict(req)
        out['frame'] = 'global_enu'
        out['search_area'] = [list(_xy(pt[0], pt[1]))
                              for pt in req.get('search_area', [])]
        out['robots'] = []
        for r in req.get('robots', []):
            e = dict(r)
            e['x'], e['y'] = _xy(r['x'], r['y'])
            out['robots'].append(e)
        out['regions'] = []
        for r in req.get('regions', []):
            e = dict(r)
            e['x'], e['y'] = _xy(r['x'], r['y'])
            out['regions'].append(e)
        out['found'] = []
        for f in req.get('found', []):
            e = dict(f)
            e['x'], e['y'] = _xy(f['x'], f['y'])
            out['found'].append(e)
        return out

    def _conavgpt_publish_round(self) -> None:
        """Drain the behavior's pending request + round summary onto the wire."""
        beh = self._behavior_manager.conavgpt_behavior
        if self._conavgpt_round_table_pub is not None and beh.round_table_text:
            self._conavgpt_round_table_pub.publish(
                String(data=beh.round_table_text))
        req, beh.pending_request = beh.pending_request, None
        if req is None or self._conavgpt_request_pub is None:
            return
        if self._boot_enu is None:
            # No GPS anchor yet, so nothing can be expressed in the shared
            # frame. Drop the request rather than publish local coordinates
            # the assigner would read as global ones.
            self.get_logger().warn(
                '[conavgpt] round dropped — no GPS anchor yet',
                throttle_duration_sec=10.0)
            return
        self._conavgpt_request_pub.publish(
            String(data=json.dumps(self._conavgpt_request_to_global(req))))
        self.get_logger().info(
            f'[conavgpt] round {req["round"]} requested: '
            f'{len(req["regions"])} region(s), {len(req["robots"])} robot(s), '
            f'query="{req["query"]}"')

    def _write_results(self) -> None:
        """Serialize own AABBs (world frame) + event log + path length."""
        if not self._results_dir or self._boot_enu is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        targets = []
        for ct in self._own_confirmed_targets():
            center_enu = self._local_to_world(ct.center).tolist()
            targets.append({
                'label': ct.label,
                'center_enu': center_enu,
                'size': np.asarray(ct.size, dtype=float).tolist(),
                'status': ct.status,
                'confidence': float(ct.confidence),
            })
        start = self._mission_start_ts
        events = []
        for ev in self._target_events:
            def _rel(t):
                return (t - start) if (t is not None and start is not None) else None
            events.append({
                'label': ev['label'],
                'instance_id': ev['instance_id'],
                'pos_enu': ev['pos_enu'],
                'first_discovered_ts': ev['first_discovered_ts'],
                'first_confirmed_ts': ev['first_confirmed_ts'],
                'first_visited_ts': ev['first_visited_ts'],
                'first_discovered_rel_s': _rel(ev['first_discovered_ts']),
                'first_confirmed_rel_s': _rel(ev['first_confirmed_ts']),
                'first_visited_rel_s': _rel(ev['first_visited_ts']),
            })
        out = {
            'robot': self._robot_name,
            'boot_enu': self._boot_enu.tolist(),
            'alt_ground': self._alt_ground,
            'mission_start_ts': start,
            'dump_ts': now,
            'mission_duration_s': (now - start) if start is not None else None,
            'completion_reason': self._completion_reason or 'in_progress',
            'coverage_fraction': self._last_coverage_frac,
            'coverage_threshold': self._coverage_threshold,
            'path_length_m': self._path_length_m,
            'num_odom_samples': self._num_odom_samples,
            'query_labels': list(self._query_labels),
            'target_labels': list(self._target_objects or []),
            'confirmed_targets_enu': targets,
            'target_events': events,
            'intent_events': list(self._intent_events),
            'share_raw_rays': getattr(self, '_share_raw_rays', False),
            'ray_share_stats': dict(getattr(self, '_ray_share_stats', {})),
        }
        tmp = os.path.join(self._results_dir, f'.{self._robot_name}.json.tmp')
        final = os.path.join(self._results_dir, f'{self._robot_name}.json')
        try:
            os.makedirs(self._results_dir, exist_ok=True)
            with open(tmp, 'w') as f:
                json.dump(out, f, indent=2)
            os.replace(tmp, final)
        except OSError as e:
            self.get_logger().error(f'[results] write failed: {e}')

    def _publish_discoveries_table(self, discoveries) -> None:
        """Render the merged Discovery list as a compact text table.

        Groups by status (visited / observing / unconfirmed) so the operator
        can see at a glance which targets are completed, which are being
        pursued, and which are single-drone bearings still waiting for a
        second viewpoint to triangulate.
        """
        # Assign a stable per-label index to each instance so the operator
        # can distinguish "house#1" from "house#2" in the table. Sorted by
        # instance_id (hash), so the numbering is deterministic across ticks
        # and across drones — both robots will agree on which house is #1.
        per_label_idx: dict = {}
        for label in sorted({d.label for d in discoveries}):
            same_label = sorted(
                [d for d in discoveries if d.label == label],
                key=lambda x: x.instance_id)
            for i, d in enumerate(same_label, start=1):
                per_label_idx[d.instance_id] = i

        def _pretty(d) -> str:
            idx = per_label_idx.get(d.instance_id)
            return f'{d.label}#{idx}' if idx is not None else d.label

        # Discovery of the assigned label whose position is closest to the
        # forward-projected committed ray (origin + dir * 8m).
        committed_instance = None
        if (self._assigned_target is not None
                and self._committed_target_last_origin is not None
                and self._committed_target_last_dir is not None
                and discoveries):
            d_origin = np.asarray(self._committed_target_last_origin)
            d_dir = np.asarray(self._committed_target_last_dir)
            d_norm = float(np.linalg.norm(d_dir))
            if d_norm > 1e-6:
                proj = d_origin + (d_dir / d_norm) * 8.0
                same_label = [d for d in discoveries
                              if d.label == self._assigned_target]
                if same_label:
                    committed_instance = min(
                        same_label,
                        key=lambda d: float(
                            np.linalg.norm(np.asarray(d.position) - proj)))

        assigned_str = self._assigned_target or '-'
        if committed_instance is not None:
            assigned_str = _pretty(committed_instance)

        # Ray-only bearings have size=None; voxel-confirmed ones carry an AABB.
        aabb_total = sum(1 for d in discoveries if d.size is not None)

        lines = []
        lines.append(f'total={len(discoveries)}  '
                     f'AABBs={aabb_total}  '
                     f'assigned={assigned_str}  '
                     f'committed={self._committed_to_assigned}')

        # Each Discovery is one instance (deduped by AABB / position via
        # discoveries._should_merge and _stable_id), so per-label row counts
        # are the unique-instance counts for that class.
        if discoveries:
            by_label: dict = {}
            for d in discoveries:
                bucket = by_label.setdefault(
                    d.label, {'visited': 0, 'observing': 0,
                              'unconfirmed': 0, 'aabb': 0})
                bucket[d.status] = bucket.get(d.status, 0) + 1
                if d.size is not None:
                    bucket['aabb'] += 1
            lines.append('[per-label instance count]')
            for label in sorted(by_label):
                b = by_label[label]
                total = b['visited'] + b['observing'] + b['unconfirmed']
                lines.append(
                    f'  {label:<14} total={total}  '
                    f'AABBs={b["aabb"]}  '
                    f'visited={b["visited"]}  '
                    f'observing={b["observing"]}  '
                    f'unconfirmed={b["unconfirmed"]}')
        lines.append('')

        if not discoveries:
            lines.append('(no targets discovered yet)')
        else:
            by_status = {'visited': [], 'observing': [], 'unconfirmed': []}
            for d in discoveries:
                by_status.setdefault(d.status, []).append(d)
            section_order = [
                ('visited',    'completed'),
                ('observing',  'pursuing'),
                ('unconfirmed','unconfirmed bearings'),
            ]
            for key, header in section_order:
                lst = by_status.get(key, [])
                if not lst:
                    continue
                lines.append(f'[{header}] ({len(lst)})')
                lines.append('   instance         pos                size              '
                             'conf  contributors')
                # Sort by confidence desc. '*' marks the specific committed
                # instance so two drones on different houses each show their own.
                committed_id = (committed_instance.instance_id
                                if committed_instance is not None else None)
                for d in sorted(lst, key=lambda x: -x.confidence):
                    pos = f'({d.position[0]:>6.1f},{d.position[1]:>6.1f},'\
                          f'{d.position[2]:>5.1f})'
                    if d.size is not None:
                        sz = f'({d.size[0]:>4.1f},{d.size[1]:>4.1f},'\
                             f'{d.size[2]:>4.1f})'
                    else:
                        sz = '   (no AABB)   '
                    contrib = ','.join(d.contributing_robots)
                    pursued = '*' if d.instance_id == committed_id else ' '
                    lines.append(
                        f' {pursued} {_pretty(d):<16} {pos}  {sz}  '
                        f'{d.confidence:>4.2f}  {contrib}')
                lines.append('')

        self._discoveries_table_pub.publish(
            String(data='\n'.join(lines).rstrip()))

    def _publish_completed_zones(self) -> None:
        """Publish observed cells as a packed-bitmask CoverageGrid (local frame)."""
        out = CoverageGrid()
        out.resolution = float(self._cell_size_m)
        if not self._observed_cells:
            out.width = 0
            out.height = 0
            self._completed_zones_pub.publish(out)
            return
        arr = np.array(list(self._observed_cells), dtype=np.int64)
        min_c = arr.min(axis=0)
        max_c = arr.max(axis=0)
        out.width = int(max_c[0] - min_c[0] + 1)
        out.height = int(max_c[1] - min_c[1] + 1)
        out.origin_x = float(min_c[0]) * self._cell_size_m
        out.origin_y = float(min_c[1]) * self._cell_size_m
        occ = np.zeros((out.height, out.width), dtype=np.uint8)
        occ[arr[:, 1] - min_c[1], arr[:, 0] - min_c[0]] = 1
        out.data = np.packbits(occ.reshape(-1)).tobytes()
        self._completed_zones_pub.publish(out)

    def _vox_all_cb(self, msg: PointCloud2):
        """Voxel PointCloud2 fields: x,y,z,sim_0,sim_1,..."""
        if getattr(self, '_reusable_feature_map', False):
            return  # BBs must come from fused reusable features, never local score clouds
        Q = len(self._query_labels)
        if Q == 0:
            return
        msg_field_names = [f.name for f in msg.fields]
        sim_fields = sorted([f for f in msg_field_names if f.startswith('sim_')],
                            key=lambda s: int(s.split('_', 1)[1]))
        if not sim_fields:
            if self._semantic_map_sharing:
                return  # retain accumulated peer/own evidence on an empty update
            self._vox_xyz = None
            self._vox_scores = None
            return
        fields = ('x', 'y', 'z') + tuple(sim_fields)
        pts = list(point_cloud2.read_points(msg, field_names=fields, skip_nans=True))
        if not pts:
            if self._semantic_map_sharing:
                return
            self._vox_xyz = None
            self._vox_scores = None
            return
        arr = np.array([list(p) for p in pts], dtype=np.float32)
        rdf_xyz = arr[:, :3]
        sim_all = arr[:, 3:]
        # RDF → FLU
        flu_xyz = np.stack([rdf_xyz[:, 2], -rdf_xyz[:, 0], -rdf_xyz[:, 1]], axis=1)
        self._vox_xyz = flu_xyz
        self._vox_scores = sim_all
        if self._semantic_map_sharing:
            self._semantic_source_stamp += 1
            self._own_semantic_snapshot = (flu_xyz.copy(), sim_all.copy(),
                                           self._semantic_source_stamp)
            self._refresh_semantic_map(publish=True)

    @profile_map_stage
    def _poll_own_feature_map(self):
        if self._boot_enu is None:
            return
        path = feature_snapshot_path(self._robot_name)
        try:
            with path.open('rb') as stream:
                stat = os.fstat(stream.fileno())
                version = (stat.st_ino, stat.st_mtime_ns, stat.st_size)
                if version == self._feature_file_version:
                    return
                with np.load(stream, allow_pickle=False) as data:
                    labels = list(data['query_labels'])
                    if not all(label in labels for label in self._query_labels):
                        return  # mapper is still initializing its query set
                    self._feature_queries = data['query_features'][[labels.index(q) for q in self._query_labels]]
                    self._feature_probability = bool(data['probability'])
                    self._feature_reference_error = float(data['reference_error'])
                    if self._feature_reference_error > .002:
                        raise ValueError('RayFronts / feature reconstruction parity failed')
                    space = str(data['feature_space'])
                    features = data['features']
                    channel_labels = ['rgb_r', 'rgb_g', 'rgb_b', 'observation_count'] + [
                        f'feature:{space}:{i}' for i in range(features.shape[1])]
                    if self._semantic_feature_labels is not None and channel_labels != self._semantic_feature_labels:
                        raise ValueError('reusable encoder feature space changed during search')
                    self._semantic_feature_labels = channel_labels
                    rdf = data['xyz']
                    xyz = np.stack([rdf[:, 2], -rdf[:, 0], -rdf[:, 1]], axis=1)
                    values = np.ascontiguousarray(np.c_[data['rgb'], data['counts'], features], dtype=np.float32)
                    if self._native_compressed_map:
                        self._native_reference_error = float(data['native_reference_error'])
                        if not getattr(self, '_wire_pca_map', False) and self._native_reference_error > .002:
                            raise ValueError('native reconstruction parity failed')
                        if getattr(self, '_wire_pca_map', False):
                            if bool(data['local_mapper_pca']):
                                raise ValueError('wire-only experiment changed local mapping')
                            self._wire_pca_rmse = float(data['wire_pca_rmse'])
                            self._wire_pca_fit_voxels = int(data['wire_pca_fit_voxels'])
                        self._native_wire_snapshot = dict(
                            values=np.ascontiguousarray(np.c_[data['rgb'], data['counts'], data['native_coefficients']], dtype=np.float32),
                            basis=data['native_basis'], basis_id=str(data['native_basis_id']),
                            space=space, decoded_dimension=features.shape[1],
                            mean=data['wire_pca_mean'] if getattr(self, '_wire_pca_map', False) else None)
            self._semantic_source_stamp += 1
            self._own_semantic_snapshot = (xyz, values, self._semantic_source_stamp)
            self._refresh_semantic_map(publish=True)
            self._feature_file_version = version
        except FileNotFoundError:
            pass
        except (ValueError, OSError) as exc:
            self._semantic_map_rejections += 1
            self.get_logger().error(f'reusable map export rejected: {exc}', throttle_duration_sec=10.)

    @profile_map_stage
    def _refresh_semantic_map(self, publish=False):
        """Fuse in world XY / AGL Z; expose results in this robot's map frame.

        Only raw own snapshots are transmitted: never recirculate fused evidence.
        """
        if self._boot_enu is None:
            return
        if self._own_semantic_snapshot is None:
            # A robot with no own semantic observations can still discover and
            # bid on targets reconstructed entirely from another robot's map.
            fused_xyz, fused_scores = self._semantic_fusion.arrays()
            if fused_xyz is not None:
                self._vox_xyz = fused_xyz.copy()
                self._vox_xyz[:, :2] -= self._boot_enu[:2]
                self._vox_scores = (query_features(fused_scores[:, 4:], self._feature_queries, self._feature_probability)
                    if getattr(self, '_reusable_feature_map', False) else fused_scores)
            return
        xyz, scores, version = self._own_semantic_snapshot
        labels = getattr(self, '_semantic_feature_labels', None) or list(self._query_labels)
        if scores.shape[1] != len(labels):
            self.get_logger().error('semantic map vocabulary does not match score columns',
                                    throttle_duration_sec=10.0)
            return
        world = xyz.copy()
        world[:, :2] += self._boot_enu[:2]
        self._semantic_fusion.update(self._robot_name, world, scores, labels, version)
        if publish:
            msg = SemanticVoxelMap()
            msg.source_robot = self._robot_name
            msg.labels = labels
            msg.voxel_size = self._semantic_fusion.resolution
            header = Header(stamp=self.get_clock().now().to_msg(), frame_id='world_xy_agl')
            wire_values = scores
            if getattr(self, '_native_compressed_map', False):
                native = self._native_wire_snapshot
                wire_values = native['values']
                msg.representation = 'wire_pca_v1' if getattr(self, '_wire_pca_map', False) else 'native_pca_v1'
                if getattr(self, '_wire_pca_map', False):
                    msg.pca_mean = native['mean'].astype(np.float32).tolist()
                msg.feature_space = native['space']
                msg.basis_id = native['basis_id']
                msg.basis_rows, msg.basis_cols = native['basis'].shape
                msg.decoded_dimension = native['decoded_dimension']
                msg.pca_basis = native['basis'].astype(np.float32).reshape(-1).tolist()
                labels = ['rgb_r', 'rgb_g', 'rgb_b', 'observation_count'] + [
                    f'pca:{native["space"]}:{i}' for i in range(msg.basis_cols)]
                msg.labels = labels
            matrix = np.ascontiguousarray(np.c_[world, wire_values], dtype='<f4')
            names = ['x', 'y', 'z'] + [f'sim_{i}' for i in range(len(labels))]
            # Packed float32 array avoids Python per-voxel/per-channel objects.
            msg.cloud = PointCloud2(header=header, height=1, width=len(matrix),
                fields=[PointField(name=n, offset=4*i, datatype=PointField.FLOAT32, count=1)
                        for i, n in enumerate(names)], is_bigendian=False,
                point_step=4*len(names), row_step=4*len(names)*len(matrix),
                data=matrix.tobytes(), is_dense=True)
            write_snapshot(self._robot_name, serialize_message(msg))
            # Optional local debugging only; the bulk sender reads the atomic
            # snapshot, so a lossy large-message DDS reader cannot stall it.
            if getattr(self._semantic_map_pub, 'get_subscription_count', lambda: 1)() > 0:
                self._semantic_map_pub.publish(msg)
        fused_xyz, fused_scores = self._semantic_fusion.arrays()
        if fused_xyz is not None:
            self._vox_xyz = fused_xyz.copy()
            self._vox_xyz[:, :2] -= self._boot_enu[:2]
            self._vox_scores = (query_features(fused_scores[:, 4:], self._feature_queries, self._feature_probability)
                    if getattr(self, '_reusable_feature_map', False) else fused_scores)

    def _accept_semantic_map(self, profile):
        for payload in profile.payloads:
            if payload.payload_name != 'semantic_voxel_map':
                continue
            try:
                msg = deserialize_message(bytes(payload.payload_data), SemanticVoxelMap)
                if (msg.cloud.header.frame_id != 'world_xy_agl'
                        or list(msg.labels) != (getattr(self, '_semantic_feature_labels', None) or list(self._query_labels))
                        or not np.isclose(msg.voxel_size, self._semantic_fusion.resolution)):
                    raise ValueError('incompatible semantic map frame, vocabulary or resolution')
                fields = ('x', 'y', 'z') + tuple(f'sim_{i}' for i in range(len(msg.labels)))
                data = point_cloud2.read_points_numpy(msg.cloud, field_names=fields, skip_nans=True)
                stamp = msg.cloud.header.stamp
                version = stamp.sec * 1_000_000_000 + stamp.nanosec
                self._semantic_fusion.update(profile.robot_name, data[:, :3], data[:, 3:],
                                              msg.labels, version)
                self._refresh_semantic_map()
            except (ValueError, TypeError, RuntimeError) as exc:
                self._semantic_map_rejections += 1
                self.get_logger().error(f'rejected semantic map: {exc}', throttle_duration_sec=10.0)

    @profile_map_stage
    def _on_stream_semantic_map(self, msg, refresh=True):
        if self._boot_enu is None or msg.source_robot == self._robot_name:
            return
        if (getattr(self, '_reusable_feature_map', False)
                and getattr(self, '_semantic_feature_labels', None) is None):
            return  # local encoder/query metadata not ready; no ACK, full retry
        try:
            if msg.is_delta and self._semantic_fusion.versions.get(msg.source_robot, -1) < msg.base_revision:
                return  # no ACK: reliable sender will resynchronize with a full map
            if (msg.cloud.header.frame_id != 'world_xy_agl'
                    or list(msg.labels) != (getattr(self, '_semantic_feature_labels', None) or list(self._query_labels))
                    or not np.isclose(msg.voxel_size, self._semantic_fusion.resolution)):
                raise ValueError('incompatible semantic map frame, vocabulary or resolution')
            fields = ('x', 'y', 'z') + tuple(f'sim_{i}' for i in range(len(msg.labels)))
            data = point_cloud2.read_points_numpy(msg.cloud, field_names=fields, skip_nans=True)
            stamp = msg.cloud.header.stamp
            version = stamp.sec * 1_000_000_000 + stamp.nanosec
            if self._semantic_fusion.update(msg.source_robot, data[:, :3], data[:, 3:], msg.labels, version):
                self._semantic_map_received_at[msg.source_robot] = time.monotonic()
                self._semantic_map_updates[msg.source_robot] = self._semantic_map_updates.get(msg.source_robot, 0) + 1
                if refresh:
                    self._refresh_semantic_map()
            if refresh:
                self._semantic_map_ack_pub.publish(String(data=json.dumps(
                    {'source_robot': msg.source_robot, 'revision': version})))
            return version
        except (ValueError, TypeError, RuntimeError) as exc:
            self._semantic_map_rejections += 1
            self.get_logger().error(f'rejected semantic map update: {exc}', throttle_duration_sec=10.0)

    def _poll_stream_semantic_maps(self):
        if self._boot_enu is None:
            return
        batch = os.getenv('RAVEN_MAP_BATCH_FUSION', 'false').lower() == 'true'
        pending_acks = []
        for source, data, version in received_snapshots(self._robot_name, self._semantic_map_received_files):
            msg = deserialize_message(data, SemanticVoxelMap)
            revision = (self._on_stream_semantic_map(msg, refresh=False) if batch
                        else self._on_stream_semantic_map(msg))
            if batch and revision is not None:
                pending_acks.append((msg.source_robot, revision))
            self._semantic_map_received_files[source] = version
        if pending_acks:
            # Apply every waiting source before materializing the wide fused
            # array and query scores once. No source, cell or channel is dropped.
            # ACKs remain after fusion, never merely after reading the files.
            try:
                self._refresh_semantic_map()
            except (ValueError, TypeError, RuntimeError) as exc:
                self._semantic_map_rejections += 1
                self.get_logger().error(f'rejected batched map refresh: {exc}')
                return
            for source, revision in pending_acks:
                self._semantic_map_ack_pub.publish(String(data=json.dumps(
                    {'source_robot': source, 'revision': revision})))

    def _frontiers_cb(self, msg: PointCloud2):
        """(N, 6) float32: [x, y, z, empty_cnt, unobserved_cnt, occupied_cnt].
        Counts are 0-filled when the message lacks them."""
        field_names = {f.name for f in msg.fields}
        has_cnts = ({'empty_cnt', 'unobserved_cnt', 'occupied_cnt'}
                    .issubset(field_names))
        cols = (('x', 'y', 'z', 'empty_cnt', 'unobserved_cnt', 'occupied_cnt')
                if has_cnts else ('x', 'y', 'z'))
        pts = list(point_cloud2.read_points(msg, field_names=cols, skip_nans=True))
        if not pts:
            self._frontiers = None
            return
        arr = np.array([list(p) for p in pts], dtype=np.float32)
        if has_cnts:
            self._frontiers = arr
        else:
            padded = np.zeros((arr.shape[0], 6), dtype=np.float32)
            padded[:, :3] = arr
            self._frontiers = padded

    def _odometry_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        cur = np.array([p.x, p.y, p.z], dtype=np.float64)
        # Cumulative path length with a 2 cm deadband: don't advance the anchor
        # on sub-deadband steps so hover jitter doesn't inflate the total, but
        # small genuine motion still accumulates once it crosses the threshold.
        if self._prev_odom_xyz is None:
            self._prev_odom_xyz = cur
            self._num_odom_samples += 1
        else:
            step = float(np.linalg.norm(cur - self._prev_odom_xyz))
            if step >= 0.02:
                self._path_length_m += step
                self._prev_odom_xyz = cur
                self._num_odom_samples += 1
        self._cur_pose = cur
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._cur_yaw = float(np.arctan2(siny_cosp, cosy_cosp))

    def _clear_blacklist_cb(self, _msg: Empty) -> None:
        n = self._behavior_manager.frontier_behavior.clear_blacklist()
        self.get_logger().warn(
            f'[escalation] clear_blacklist requested — dropped {n} blacklisted XY(s)')

    def _input_prompt_cb(self, msg: String):
        targets = [t.strip() for t in msg.data.split(',') if t.strip()]
        if targets:
            self._target_objects = targets
            if targets != self._query_labels:
                # Column count changed; clear cached arrays + visited state.
                self._query_labels = targets[:]
                self._vox_xyz = None
                self._vox_scores = None
                if self._semantic_map_sharing:
                    self._semantic_fusion = SemanticMapFusion(self._semantic_fusion.resolution)
                    self._own_semantic_snapshot = None
                    self._semantic_map_received_at.clear()
                    self._semantic_map_updates.clear()
                    self._semantic_map_received_files.clear()
                self._ray_origins = None
                self._ray_dirs = None
                self._ray_scores = None
                self._behavior_manager.voxel_behavior.reset()
                self._last_completed = []
            self.get_logger().info(f'target objects updated: {self._target_objects}')

    def _navsat_cb(self, msg: NavSatFix):
        """Capture boot ENU + ground altitude on first valid fix.

        boot_enu must anchor the odom ORIGIN (spawn) to global ENU. raven is
        spawned per-search — after takeoff, and possibly after the drone has
        flown — so the drone is rarely at the odom origin when its first fix
        arrives. Using gps_to_enu(fix) directly would anchor wherever the drone
        currently is, offsetting every world-frame output (confirmed-target
        AABBs, event log, results) by the current odom position — pure XY drift,
        invisible only when the search starts at spawn. odom/map is ENU-aligned,
        so subtract _cur_pose to back the origin out; correct at any capture time.
        """
        if self._boot_enu is not None:
            return
        if msg.status.status < 0:
            return
        if self._cur_pose is None:
            return
        cur = np.asarray(self._cur_pose, dtype=np.float64)
        self._alt_ground = float(msg.altitude) - float(cur[2])
        self._boot_enu = np.array(
            gps_to_enu(msg.latitude, msg.longitude, msg.altitude),
            dtype=np.float64,
        ) - cur
        self.get_logger().info(
            f'boot GPS captured: alt_ground={self._alt_ground:.2f}m, '
            f'boot_enu=({self._boot_enu[0]:.2f}, {self._boot_enu[1]:.2f}, '
            f'{self._boot_enu[2]:.2f})')

    def _on_peer_profile(self, msg: PeerProfileMsg):
        # Registry is already comms-filtered/deduped by gossip_node.
        if msg.robot_name == self._robot_name:
            return
        if self._boot_enu is None:
            if self._debug_coord:
                self.get_logger().info(
                    f'[coord] dropped peer profile from {msg.robot_name}: '
                    'own boot GPS not received yet',
                    throttle_duration_sec=5.0)
            return
        new_peer = msg.robot_name not in self._peer_state.peer_last_seen
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        self._peer_state.update(msg, self._boot_enu, self._alt_ground, now_sec)
        if self._semantic_map_sharing:
            self._accept_semantic_map(msg)
        if new_peer and self._debug_coord:
            wp = self._peer_state.peer_waypoints.get(msg.robot_name)
            pos = self._peer_state.peer_positions.get(msg.robot_name)
            wp_s = (f'wp=({wp[0]:.1f}, {wp[1]:.1f}, {wp[2]:.1f})'
                    if wp is not None else 'wp=none')
            pos_s = (f'pos=({pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f})'
                     if pos is not None else 'pos=none')
            self.get_logger().info(
                f'[coord] peer FIRST SEEN: {msg.robot_name} '
                f'(id={self._peer_state.peer_ids.get(msg.robot_name)}) {pos_s} {wp_s}')

    def _search_area_cb(self, msg: PolygonStamped):
        """Empty / <3 vertex polygon clears the constraint."""
        pts = msg.polygon.points
        if len(pts) < 3:
            self._search_area_xy = None
            if not self._warned_polygon_degenerate and len(pts) > 0:
                self.get_logger().warn(
                    f'search_area has {len(pts)} vertex/vertices (<3); '
                    'treating as unconstrained.')
                self._warned_polygon_degenerate = True
            return
        self._warned_polygon_degenerate = False
        self._search_area_xy = np.array(
            [[p.x, p.y] for p in pts], dtype=np.float64)
        self.get_logger().info(
            f'search_area updated: {self._search_area_xy.shape[0]} vertices.')

    def _merge_own_and_peer_rays(self):
        """Stack own + peer rays. Peer rays are already in local frame.

        Returns (origins, dirs, scores) or (None, None, None) if nothing exists.
        Peer rays whose score column count differs from ours are dropped — column
        ordering is only consistent across robots when query_labels match.
        """
        own_o = self._ray_origins
        own_d = self._ray_dirs
        own_s = self._ray_scores
        K = own_s.shape[1] if own_s is not None else None
        chunks_o, chunks_d, chunks_s = [], [], []
        if own_o is not None and len(own_o) > 0:
            chunks_o.append(own_o)
            chunks_d.append(own_d)
            chunks_s.append(own_s)
        for name, pr in (self._peer_state.peer_rays.items()
                         if self._share_rays else []):
            if pr.scores.size == 0:
                continue
            if K is None:
                K = pr.scores.shape[1]
            if pr.scores.shape[1] != K:
                continue
            chunks_o.append(pr.origins.astype(np.float32))
            chunks_d.append(pr.dirs.astype(np.float32))
            chunks_s.append(pr.scores.astype(np.float32))
        if not chunks_o:
            return None, None, None
        return (np.concatenate(chunks_o, axis=0),
                np.concatenate(chunks_d, axis=0),
                np.concatenate(chunks_s, axis=0))

    _RAY_GROUP_COLORS = [
        (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0),
        (1.0, 1.0, 0.0), (0.0, 1.0, 1.0), (1.0, 0.0, 1.0),
        (1.0, 0.5, 0.0), (0.5, 0.0, 1.0), (0.0, 0.5, 0.5),
        (0.5, 0.5, 0.5),
    ]

    def _publish_ray_groups_viz(self, groups):
        """Emit one ARROW per ray + one TEXT label per group, colored by group index."""
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        marker_id = 0
        for i, g in enumerate(groups):
            r, gr, b = self._RAY_GROUP_COLORS[i % len(self._RAY_GROUP_COLORS)]
            for k in range(g.num_rays):
                p0 = g.ray_origins[k]
                qx, qy, qz, qw = dir_to_quat(g.ray_dirs[k])
                arrow = Marker()
                arrow.header.frame_id = 'map'
                arrow.header.stamp = now
                arrow.ns = 'ray_groups'
                arrow.id = marker_id
                arrow.type = Marker.ARROW
                arrow.action = Marker.ADD
                arrow.pose.position.x = float(p0[0])
                arrow.pose.position.y = float(p0[1])
                arrow.pose.position.z = float(p0[2])
                arrow.pose.orientation.x = qx
                arrow.pose.orientation.y = qy
                arrow.pose.orientation.z = qz
                arrow.pose.orientation.w = qw
                arrow.scale.x = 2.0
                arrow.scale.y = 0.4
                arrow.scale.z = 0.4
                arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = r, gr, b, 0.7
                ma.markers.append(arrow)
                marker_id += 1
            text = Marker()
            text.header.frame_id = 'map'
            text.header.stamp = now
            text.ns = 'ray_groups_labels'
            text.id = marker_id
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = float(g.avg_origin[0])
            text.pose.position.y = float(g.avg_origin[1])
            text.pose.position.z = float(g.avg_origin[2] + 1.5)
            text.pose.orientation.w = 1.0
            text.scale.z = 1.0
            text.color.r, text.color.g, text.color.b, text.color.a = r, gr, b, 1.0
            text.text = f'{g.label} (n={g.num_rays}, d={g.min_dist_to_robot:.1f}m)'
            ma.markers.append(text)
            marker_id += 1
        # Delete leftover markers from a previous (longer) frame.
        for j in range(marker_id, self._prev_ray_group_marker_count):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = now
            m.ns = 'ray_groups' if (j % 2 == 0) else 'ray_groups_labels'
            m.id = j
            m.action = Marker.DELETE
            ma.markers.append(m)
        self._prev_ray_group_marker_count = marker_id
        self._ray_groups_viz_pub.publish(ma)

    def _publish_auction_table(self, tasks, assigned_map):
        """JSON snapshot of the unified table: visited BBs + available targets
        (rays + BBs) with state, size, and assigned robot id. Coordinates are
        global ENU (X/Y + boot, Z kept AGL — same convention as confirmed_targets)
        so GCS can build the overlay; the terminal viewer + GCS read this topic.
        Pre-GPS (no boot_enu) it stays in the local frame."""
        owner = {}
        assignments = {}
        slot = {}
        for aid, ks in assigned_map.items():
            for i, tk in enumerate(ks):
                owner[tk] = aid
                assignments.setdefault(tk, []).append(aid)
                slot[tk] = i
        to_world = (self._local_to_world if self._boot_enu is not None
                    else (lambda p: np.asarray(p, dtype=float)))
        frame = 'enu' if self._boot_enu is not None else 'local'
        visited = []
        for h in self._house_boxes():
            if str(h.status).lower() != 'visited':
                continue
            g = to_world(np.asarray(h.center, dtype=float))
            s = np.asarray(h.size, dtype=float)
            visited.append({'label': h.label, 'x': float(g[0]), 'y': float(g[1]),
                            'z': float(g[2]), 'sx': float(s[0]),
                            'sy': float(s[1]), 'sz': float(s[2]),
                            'conf': float(getattr(h, 'confidence', 0.0))})
        available = []
        for t in tasks:
            c = to_world(np.asarray(t.centroid, dtype=float))
            s = np.asarray(t.size, dtype=float)
            entry = {'label': t.label, 'status': t.status,
                     'x': float(c[0]), 'y': float(c[1]), 'z': float(c[2]),
                     'sx': float(s[0]), 'sy': float(s[1]), 'sz': float(s[2]),
                     'conf': float(t.confidence), 'assigned': owner.get(t.key),
                     'slot': slot.get(t.key),
                     'queued': bool(slot.get(t.key, 0) > 0)}
            entry['assigned_agents'] = sorted(assignments.get(t.key, []))
            if len(entry['assigned_agents']) > 1:
                # A greedy task has no exclusive owner. Preserve the existing
                # scalar field for auction consumers and expose all selectors.
                entry['assigned'] = None
            if t.direction is not None:
                # Unit bearing (frame-invariant) so GCS draws a fixed-length
                # arrow from the ray point — no projected far endpoint.
                d = np.asarray(t.direction, dtype=float)
                entry['dx'], entry['dy'], entry['dz'] = (
                    float(d[0]), float(d[1]), float(d[2]))
            available.append(entry)
        # Per-robot table snapshot to the log (throttled, global ENU so the three
        # robots' logs are directly comparable) — diff across robots to check
        # table agreement (existence, status, and assignment).
        def _own(e):
            if e['assigned'] is None:
                return '_'
            return 'r%d%s' % (e['assigned'], 'q' if e['queued'] else '')
        rows = " ".join(sorted(
            f"{e['label']}:{e['status']}@({e['x']:.0f},{e['y']:.0f})"
            f"->{_own(e)}"
            for e in available))
        self.get_logger().info(
            f"[table] avail={len(available)} visited={len(visited)} | {rows}",
            throttle_duration_sec=5.0)
        self._auction_table_pub.publish(String(data=json.dumps(
            {'robot': self._robot_name, 'my_id': self._my_id, 'frame': frame,
             'visited_bbs': visited, 'available': available})))

    def _publish_ray_leads(self):
        """Gossip the accumulated ray-lead bearings (origin in global ENU; unit
        direction is frame-invariant) so the persistent memory is team-shared."""
        if self._boot_enu is None:
            return
        out = []
        for L in self._ray_leads:
            g = self._local_to_world(np.asarray(L['o'], dtype=float))
            d = np.asarray(L['d'], dtype=float)
            out.append({'label': L['label'],
                        'ox': float(g[0]), 'oy': float(g[1]), 'oz': float(g[2]),
                        'dx': float(d[0]), 'dy': float(d[1]), 'dz': float(d[2]),
                        'score': float(L.get('score', 0.0))})
        self._ray_leads_pub.publish(String(data=json.dumps(out)))

    def _publish_served_leads(self):
        """Gossip serviced ray-leads (global ENU) so peers drop them too."""
        if self._boot_enu is None:
            return
        out = []
        for lab, c in self._served_leads:
            g = np.asarray(c, dtype=float) + self._boot_enu
            out.append({'label': lab, 'x': float(g[0]),
                        'y': float(g[1]), 'z': float(g[2])})
        self._served_leads_pub.publish(String(data=json.dumps(out)))

    def _column_labels(self) -> 'list[str]':
        """Authoritative per-column label list: detected rayfronts labels if
        present, otherwise the configured query_labels. Padded with col_N if
        sim_K column count exceeds the label list."""
        return self._detected_query_labels or self._query_labels

    def _debug_print_ray_table(self):
        """Per-tick (throttled) softmax score table.
        Rows = own rays. Columns = sim_0..sim_(Q-1) in rayfronts order.
        Last two columns: argmax label + max score."""
        scores = self._ray_scores
        if scores is None or len(scores) == 0:
            self._ray_table_pub.publish(String(data='(no rays)'))
            return
        labels = self._column_labels()
        K = scores.shape[1]
        col_labels = [labels[i] if i < len(labels) else f'col_{i}' for i in range(K)]
        target_set = set(self._target_objects or [])
        # Mark target columns with [T], background with [B]; column header
        # itself includes the marker so it's obvious in the printed table.
        col_kinds = ['T' if lbl in target_set else 'B' for lbl in col_labels]
        col_headers = [f'[{k}]{lbl}' for k, lbl in zip(col_kinds, col_labels)]
        col_w = max(10, max(len(s) for s in col_headers))
        target_idxs = [j for j, k in enumerate(col_kinds) if k == 'T']
        n_show = min(len(scores), self._debug_table_max_rows)

        header = (['ray#'.rjust(5)]
                  + [s.rjust(col_w) for s in col_headers]
                  + ['argmax'.rjust(col_w + 3), 'max'.rjust(7), 'pass'.rjust(5)])
        lines = ['  '.join(header)]
        for i in range(n_show):
            row = scores[i]
            ax = int(np.argmax(row))
            ax_label = f'[{col_kinds[ax]}]{col_labels[ax]}'
            mx = float(row[ax])
            # Matches ray_groups.py: argmax must land on a target column AND
            # exceed threshold.
            passes = bool(target_idxs
                          and ax in target_idxs
                          and mx > self._score_threshold)
            cells = ([str(i).rjust(5)]
                     + [f'{v:.3f}'.rjust(col_w) for v in row]
                     + [ax_label.rjust(col_w + 3), f'{mx:.3f}'.rjust(7),
                        ('Y' if passes else 'n').rjust(5)])
            lines.append('  '.join(cells))
        if len(scores) > n_show:
            lines.append(f'  ... ({len(scores) - n_show} more rays, '
                         f'increase debug_table_max_rows to see all)')
        n_pass = int(sum(
            1 for i in range(len(scores))
            if int(np.argmax(scores[i])) in target_idxs
            and scores[i, int(np.argmax(scores[i]))] > self._score_threshold))
        lines.append(
            f'  threshold={self._score_threshold} | '
            f'targets={[col_labels[j] for j in target_idxs]} | '
            f'background={[col_labels[j] for j in range(K) if j not in target_idxs]} | '
            f'passing={n_pass}/{len(scores)}')
        # Per-target max ray: best evidence ray for each target column,
        # whether or not it actually passes the filter. Useful to see "is
        # this target even visible?" when filter rejects everything.
        max_lines = ['', 'per-target max ray:']
        origins = self._ray_origins
        dirs = self._ray_dirs
        if not target_idxs:
            max_lines.append('  (no targets configured)')
        else:
            tlabel_w = max(len(col_labels[j]) for j in target_idxs)
            for j in target_idxs:
                col = scores[:, j]
                k = int(np.argmax(col))
                row = scores[k]
                ax = int(np.argmax(row))
                ax_label = f'[{col_kinds[ax]}]{col_labels[ax]}'
                target_label = f'[T]{col_labels[j]}'
                pieces = [
                    f'  {target_label.ljust(tlabel_w + 3)}',
                    f'score={float(col[k]):.3f}',
                    f'argmax={ax_label}',
                ]
                if origins is not None and k < len(origins):
                    o = origins[k]
                    pieces.append(
                        f'origin=({o[0]:7.2f},{o[1]:7.2f},{o[2]:7.2f})')
                if dirs is not None and k < len(dirs):
                    d = dirs[k]
                    pieces.append(
                        f'dir=({d[0]:6.2f},{d[1]:6.2f},{d[2]:6.2f})')
                max_lines.append('  '.join(pieces))
        body = (f'{len(scores)} own rays\n'
                + '\n'.join(lines)
                + '\n' + '\n'.join(max_lines))
        self._ray_table_pub.publish(String(data=body))

    def _debug_print_groups_table(self, groups):
        """Filtered ray groups summary.
        Columns: group#, num_rays, avg_score, max_score, min_score,
                 label_idx (in rayfronts column order), label, min_dist."""
        labels = self._column_labels()
        if not groups:
            self._groups_table_pub.publish(String(data='(no groups passed filter)'))
            return
        header = ['group#', 'num_rays', 'avg', 'max', 'min', 'col_idx', 'label', 'min_dist']
        widths = [6, 8, 6, 6, 6, 7, 18, 8]
        lines = ['  '.join(h.rjust(w) for h, w in zip(header, widths))]
        for i, g in enumerate(groups):
            min_s = float(g.ray_scores.min()) if len(g.ray_scores) > 0 else 0.0
            try:
                col_idx = labels.index(g.label)
            except ValueError:
                col_idx = -1
            cells = [str(i), str(g.num_rays),
                     f'{g.avg_score:.3f}', f'{g.max_score:.3f}', f'{min_s:.3f}',
                     str(col_idx), g.label, f'{g.min_dist_to_robot:.2f}']
            lines.append('  '.join(c.rjust(w) for c, w in zip(cells, widths)))
        body = (f'{len(groups)} groups (threshold={self._score_threshold})\n'
                + '\n'.join(lines))
        self._groups_table_pub.publish(String(data=body))

    def _debug_print_voxel_table(self):
        """Per-target voxel summary so the user can tune voxel-mode thresholds.

        Columns: target, map_total, per-threshold voxel counts, cc_max (size of
        the biggest connected high-conf component at the live
        voxel_score_threshold), and cc_n (instance count)."""
        vox_xyz = self._vox_xyz
        vox_scores = self._vox_scores
        if vox_xyz is None or vox_scores is None or len(vox_xyz) == 0:
            self._voxel_table_pub.publish(String(data='(no voxels yet)'))
            self.get_logger().info('[voxel-table] (no voxels yet)',
                                   throttle_duration_sec=10.0)
            return
        labels = self._column_labels()
        K = vox_scores.shape[1]
        col_labels = [labels[i] if i < len(labels) else f'col_{i}' for i in range(K)]
        target_set = set(self._target_objects or [])
        target_idxs = [j for j, lbl in enumerate(col_labels) if lbl in target_set]
        if not target_idxs:
            self._voxel_table_pub.publish(String(data='(no targets configured)'))
            self.get_logger().info('[voxel-table] (no targets configured)',
                                   throttle_duration_sec=10.0)
            return

        n_total = int(len(vox_xyz))
        thresholds = [0.3, 0.5, 0.7, 0.9]
        # Mirror the live voxel-mode params so cc counts reflect what mode
        # selection is actually doing this tick.
        cc_threshold = self._voxel_score_threshold
        min_samples_default = self._voxel_min_cluster_size

        # Column meanings:
        #   map_total   — total voxels in the whole map (NOT label-specific)
        #   >T columns  — count of voxels where this label's score exceeds T
        #   cc_max      — size of the single largest connected component
        #                 above cc_threshold (this is ONE cluster, not the
        #                 total above-threshold voxel count)
        #   cc_n>=N     — number of distinct clusters at least N voxels in
        #                 size — this is how many instances the system thinks
        #                 it sees of this label
        header_cells = (['target'.ljust(18), 'map_total'.rjust(9)]
                        + [f'>{t}'.rjust(7) for t in thresholds]
                        + ['cc_max'.rjust(7),
                           f'cc_n>={min_samples_default}'.rjust(9)])
        lines = ['  '.join(header_cells)]
        # Per-target cluster size list (filled in below). Surfaced after the
        # main table so the operator sees the size distribution at a glance.
        cluster_size_lines: list = []

        # Connected-component count per target above cc_threshold (mirrors
        # voxel_behavior.condition_check). Only do this when there's data.
        try:
            import scipy.ndimage
            have_scipy = True
        except ImportError:
            have_scipy = False

        for j in target_idxs:
            col = vox_scores[:, j]
            counts = [int((col > t).sum()) for t in thresholds]
            cc_max = 0
            cc_n_big = 0
            mask = col > cc_threshold
            if have_scipy and mask.any():
                import scipy.ndimage as sn
                pts = vox_xyz[mask]
                vox_size = 0.5
                pts_round = np.round(pts, 3)
                min_c = pts_round.min(axis=0)
                norm = ((pts_round - min_c) / vox_size).astype(int)
                max_c = norm.max(axis=0) + 1
                occ = np.zeros(tuple(max_c.tolist()), dtype=np.uint8)
                for x, y, z in norm:
                    occ[x, y, z] = 1
                lab, ncomp = sn.label(occ, structure=np.ones((3, 3, 3), dtype=np.uint8))
                comp_sizes = []
                for c in range(1, ncomp + 1):
                    comp_sizes.append(int((lab == c).sum()))
                if comp_sizes:
                    cc_max = max(comp_sizes)
                    cc_n_big = sum(1 for s in comp_sizes if s >= min_samples_default)
                    # Per-cluster breakdown: only the ones that pass the
                    # min_cluster_size gate (i.e., real instances, not noise).
                    big_sizes = sorted(
                        (s for s in comp_sizes if s >= min_samples_default),
                        reverse=True)
                    if big_sizes:
                        sizes_str = ', '.join(str(s) for s in big_sizes[:20])
                        if len(big_sizes) > 20:
                            sizes_str += f', ... ({len(big_sizes) - 20} more)'
                        cluster_size_lines.append(
                            f'  {col_labels[j]}: {len(big_sizes)} cluster(s) '
                            f'sizes=[{sizes_str}]')
            cells = ([col_labels[j].ljust(18), str(n_total).rjust(9)]
                     + [str(c).rjust(7) for c in counts]
                     + [str(cc_max).rjust(7), str(cc_n_big).rjust(9)])
            lines.append('  '.join(cells))
        lines.append(
            f'  cc_threshold={cc_threshold}  min_cluster_size={min_samples_default}'
            f'  → voxel-mode fires when the drone is committed to a ray AND '
            f'a cluster geometrically matches that ray'
        )
        if cluster_size_lines:
            lines.append('')
            lines.append('per-target cluster sizes (each cluster = one detected instance):')
            lines.extend(cluster_size_lines)
        body = (f'{n_total} voxels in map  |  '
                f'targets={[col_labels[j] for j in target_idxs]}\n'
                f'(map_total counts ALL voxels regardless of label; '
                f'cc_n column is the per-instance count)\n' + '\n'.join(lines))
        self._voxel_table_pub.publish(String(data=body))
        self.get_logger().info('[voxel-table]\n' + body,
                               throttle_duration_sec=10.0)

    def _timer_cb(self):
        if self._cur_pose is None:
            self.get_logger().warn('waiting for odometry...', throttle_duration_sec=5.0)
            self._nav_mode_pub.publish(String(data='idle'))
            return

        # Mission start = first tick with odometry; metrics are reported
        # relative to it.
        if self._mission_start_ts is None:
            self._mission_start_ts = self.get_clock().now().nanoseconds * 1e-9

        self._dropped_bbs = []

        # Peer rays already converted to local frame in PeerState.
        merged_origins, merged_dirs, merged_scores = self._merge_own_and_peer_rays()

        # Shared between the bid auction and ray_behavior waypoint selection.
        ray_groups = compute_ray_groups(
            merged_origins, merged_dirs, merged_scores,
            self._query_labels, self._target_objects,
            self._score_threshold, self._cur_pose,
            min_altitude=self._min_altitude,
            max_altitude=self._max_altitude)
        if self._ray_confirmer is not None:
            ray_groups = self._ray_confirmer.update(
                ray_groups, match=same_ray_group)
        self._publish_ray_groups_viz(ray_groups)

        self._update_discoveries(ray_groups)

        if self._debug_ray_table:
            self._debug_print_ray_table()
            self._debug_print_groups_table(ray_groups)
            self._debug_print_voxel_table()

        own_completed = set(self._behavior_manager.completed_queries)
        all_completed = self._completed_target_labels()

        now = self.get_clock().now().nanoseconds * 1e-9
        fresh_peers = self._fresh_peers(now)
        polygon_xy = (self._search_area_xy
                      if isinstance(self._search_area_xy, np.ndarray)
                      and len(self._search_area_xy) >= 3 else None)
        peer_committed_instances = self._fresh_peer_committed_instances(now)

        # Hard-exclude rays at a target already visited (any drone) or one a peer
        # is committed to. Everything else competes by weight (distance + bearing
        # continuity), so off-limits targets are removed from bidding and nav.
        ray_groups = [g for g in ray_groups
                      if not self._ray_off_limits(
                          g, polygon_xy, peer_committed_instances)]
        self._behavior_manager.ray_behavior.ray_groups = ray_groups

        heading_xy = np.array([np.cos(self._cur_yaw), np.sin(self._cur_yaw)])
        # Exploration bids on RAYS only (unconfirmed detections). Confirmed-target
        # (BB) assignment is handled by the consensus below, not this bid auction.
        my_bid_entries = [b for b in bid_manager.compute_my_bids(ray_groups)
                          if b.label not in all_completed]
        bid_manager.finalize_bid_values(
            my_bid_entries, heading_xy,
            self._ray_reach_factor, self._target_behind_penalty_weight)
        peer_bid_entries = {
            name: [e for e in entries
                   if e.label not in all_completed and e.num_rays > 0]
            for name, entries in self._peer_state.peer_bids.items()
            if name in fresh_peers and self._use_peer_allocation_state
        }

        # Consensus over the unified task table (ray-leads + confirmed BBs):
        # every robot solves the same shared task set with the same gossiped
        # inputs (positions, ages, explore scalars), so all reach the same
        # conflict-free bundles. Winner retention keeps it stable tick-to-tick.
        agent_pos = self._agent_positions(fresh_peers)
        agent_w = self._agent_weights(now, fresh_peers)
        my_explore = self._explore_bid_dist()
        self._explore_bid_pub.publish(
            String(data=json.dumps({'d': my_explore})))
        explore_dists = self._agent_explore_dists(my_explore, fresh_peers)
        tasks = self._build_consensus_tasks(
            ray_groups, all_completed, polygon_xy, now, agent_pos)
        assigned_map = self._consensus.assign(
            tasks, agent_pos, self._commit_switch_margin_m, self._TASK_MATCH_M,
            agent_weight=agent_w, explore_dist=explore_dists,
            agent_waypoints=self._agent_waypoints(fresh_peers),
            ray_penalty=self._ray_cost_penalty,
            distance_weight=self._distance_cost_weight,
            task_repulsion=self._task_repulsion,
            destination_repulsion=self._destination_repulsion)
        my_task = self._consensus.my_task(assigned_map, self._my_id, tasks)
        if self._debug_auction:
            dbg = dict(self._consensus.last_debug)
            dbg.update(robot=self._robot_name, my_id=self._my_id,
                       ts=round(now, 2))
            dbg.setdefault('params', {}).update(
                share_rays=self._share_rays, share_bbs=self._share_bbs,
                share_raw_rays=self._share_raw_rays,
                raw_ray_delta=self._raw_ray_delta,
                ray_share_stats=dict(self._ray_share_stats),
                own_ray_rows=(len(self._ray_origins) if self._ray_origins is not None else 0),
                peer_ray_updates=dict(self._peer_state.peer_ray_updates),
                peer_ray_age_wall_s={name: round(time.monotonic()-t, 3)
                                     for name, t in self._peer_state.peer_ray_received_at.items()},
                peer_ray_rows={name: len(pr.origins)
                               for name, pr in self._peer_state.peer_rays.items()},
                merged_ray_rows=(len(merged_origins) if merged_origins is not None else 0),
                semantic_map_sharing=self._semantic_map_sharing,
                batch_peer_map_fusion=os.getenv('RAVEN_MAP_BATCH_FUSION', 'false').lower() == 'true',
                reusable_feature_map=self._reusable_feature_map,
                feature_dimension=(len(self._semantic_feature_labels)-4 if self._semantic_feature_labels else 0),
                feature_reference_error=self._feature_reference_error,
                native_compressed_map=self._native_compressed_map and not self._wire_pca_map,
                wire_pca_map=self._wire_pca_map,
                wire_pca_query_distortion=self._native_reference_error if self._wire_pca_map else None,
                wire_pca_feature_rmse=self._wire_pca_rmse,
                wire_pca_fit_voxels=self._wire_pca_fit_voxels,
                native_dimension=(self._native_wire_snapshot['basis'].shape[1] if self._native_wire_snapshot else 0),
                native_reference_error=self._native_reference_error,
                semantic_map_sources=len(self._semantic_fusion.sources),
                semantic_map_rejections=self._semantic_map_rejections,
                semantic_map_peer_updates=dict(self._semantic_map_updates),
                semantic_map_peer_age_wall_s={name: round(time.monotonic()-t, 3)
                                               for name, t in self._semantic_map_received_at.items()},
                semantic_map_cells_by_source={name: len(data[0])
                                              for name, data in self._semantic_fusion.sources.items()},
                assignment_mode=self._assignment_mode, bundle_len=self._bundle_len,
                ray_penalty=self._ray_cost_penalty,
                distance_weight=self._distance_cost_weight,
                task_repulsion=self._task_repulsion,
                destination_repulsion=self._destination_repulsion,
                switch_margin=self._commit_switch_margin_m,
                ray_bearing_persistence=self._ray_bearing_persistence,
                use_shared_completion=self._use_shared_completion,
                use_peer_allocation_state=self._use_peer_allocation_state,
                associate_bbs=self._associate_bbs,
                associate_ray_bbs=self._associate_ray_bbs,
                associate_rays=self._associate_rays)
            dbg['bundle_occupancy'] = {str(a): len(assigned_map.get(a, []))
                                       for a in agent_pos}
            dbg['task_count'] = len(tasks)
            dbg['task_counts_by_status'] = {
                status: sum(t.status == status for t in tasks)
                for status in sorted({t.status for t in tasks})}
            dbg['dropped_bbs'] = list(self._dropped_bbs)
            dbg['visited_fragments'] = [
                {'label': str(lab),
                 'xy': [float(b[0]), float(b[1])],
                 'size': ([float(b[3]), float(b[4])]
                          if np.asarray(b).size >= 6 else [0.0, 0.0])}
                for lab, b in self._peer_visited_bbs]
            dbg['all_completed'] = sorted(all_completed)
            dbg['own_completed'] = sorted(own_completed)
            dbg['my_task'] = (list(my_task.key) if my_task is not None
                              else None)
            self._auction_solve_pub.publish(String(data=json.dumps(dbg)))
            # mode/waypoint are decided later this tick; _flush_auction_trace
            # appends the JSONL line at end of tick with them attached.
            self._pending_trace = dbg
            tl = {t.key: (f'{t.label}@{t.centroid[0]:.0f},'
                          f'{t.centroid[1]:.0f}[{t.status}]') for t in tasks}
            parts = []
            for a in sorted(agent_pos):
                ks = assigned_map.get(a)
                if ks:
                    parts.append(f'r{a}:' + ' > '.join(
                        tl.get(k, str(k)) for k in ks))
                elif ks == []:
                    parts.append(
                        f'r{a}:explore(d={explore_dists.get(a, -1):.0f})')
                else:
                    parts.append(f'r{a}:-')
            ages = ' '.join(
                f'{n}:{now - self._peer_state.peer_last_seen[n]:.1f}s'
                for n in sorted(fresh_peers))
            if not self._is_baseline:
                self.get_logger().info(
                    f'[auction] L={self._bundle_len} ' + ' | '.join(parts)
                    + (f' | ages {ages}' if ages else '')
                    + f' | unassigned={len(dbg.get("unassigned_tasks", []))}',
                    throttle_duration_sec=5.0)

        won = None   # ray exploration is now a consensus task, not a side auction
        if my_task is not None:
            prev = self._assigned_target
            self._assigned_target = my_task.label
            self._committed_to_assigned = True
            if my_task.status == 'ray' and my_task.direction is not None:
                # Lone bearing: follow the ray (origin + dir), no BB point. Seed the
                # committed bearing only on a NEW lead; while continuing the same
                # one, leave it to the bearing-block hysteresis (no per-tick reset)
                # so the hold is strictly persistent.
                self._committed_bb_center = None
                base = np.asarray(my_task.origin if my_task.origin is not None
                                  else my_task.centroid, dtype=float)
                nd = np.asarray(my_task.direction, dtype=float)
                # Re-seed on a NEW lead: a different query, or a different
                # origin/bearing. Same query + same bearing -> hold (hysteresis).
                if prev != my_task.label or not self._is_same_committed_lead(base, nd):
                    self._committed_target_last_origin = base.copy()
                    self._committed_target_last_dir = nd.copy()
                self._ensure_followable_lead(my_task)
            else:
                # Localized target (BB or triangulated ray): head to the point.
                self._committed_bb_center = np.asarray(my_task.centroid, float).copy()
            if prev != my_task.label:
                self._committed_bearing_lock_ts = now
                if self._debug_coord and not self._is_baseline:
                    self.get_logger().info(
                        f'[coord] consensus assigned {my_task.label} '
                        f'[{my_task.status}] @ '
                        f'({my_task.centroid[0]:.0f},{my_task.centroid[1]:.0f})')
            self._mark_lead_serviced_if_reached(my_task, ray_groups)
            self._release_stalled_commitment(my_task)
        else:
            # Nothing assigned to me -> frontier exploration (downstream).
            self._assigned_target = None
            self._committed_to_assigned = False
            self._committed_bb_center = None
            self._committed_target_last_origin = None
            self._committed_target_last_dir = None
            self._goal_progress.reset()

        self._publish_served_leads()
        self._publish_ray_leads()
        self._publish_auction_table(tasks, assigned_map)

        # Ray bids lost to a peer's same-target bid this tick (debug table only).
        from raven_nav.bid_manager import _GroupView
        from raven_nav.ray_targets import is_same_target as _is_same_target
        rays_avoided = 0
        avoided_breakdown: list = []
        for mine in my_bid_entries:
            best_peer = None
            best_peer_value = mine.value
            for peer_name, p_entries in peer_bid_entries.items():
                pid = self._peer_state.peer_ids.get(peer_name)
                if pid is None:
                    continue
                for p in p_entries:
                    if p.label != mine.label:
                        continue
                    same, _, _ = _is_same_target(
                        _GroupView(mine), _GroupView(p), polygon_xy)
                    if not same:
                        continue
                    if p.value > best_peer_value or (
                            p.value == best_peer_value and pid < self._my_id):
                        best_peer_value = p.value
                        best_peer = peer_name
            if best_peer is not None:
                rays_avoided += 1
                avoided_breakdown.append((mine.label, best_peer))

        # Committed instance bearing. BB: point drone -> BB centre so voxel keeps
        # pursuing this instance. Ray: follow the most-aligned ray group, with
        # hysteresis to avoid flip-flop between near-equal rays.
        if self._committed_bb_center is not None:
            rel = self._committed_bb_center - np.asarray(self._cur_pose, float)
            rn = float(np.linalg.norm(rel))
            if rn > 1e-6:
                self._committed_target_last_origin = np.asarray(
                    self._cur_pose, float).copy()
                self._committed_target_last_dir = rel / rn
        elif self._assigned_target is not None and ray_groups:
            cands = [g for g in ray_groups
                     if g.label == self._assigned_target and g.num_rays > 0]
            if cands:
                chosen = self._select_ray_group(cands, now)
                self._committed_target_last_dir = np.asarray(
                    chosen.avg_dir, dtype=np.float64).copy()
                self._committed_target_last_origin = np.asarray(
                    chosen.avg_origin, dtype=np.float64).copy()

        self._behavior_manager.ray_behavior.assigned_target = self._assigned_target

        bv = BidVector()
        bv.robot_name = self._robot_name
        bv.labels = [e.label for e in my_bid_entries]
        bv.values = [float(e.value) for e in my_bid_entries]
        bv.origin_x = [float(e.avg_origin[0]) for e in my_bid_entries]
        bv.origin_y = [float(e.avg_origin[1]) for e in my_bid_entries]
        bv.origin_z = [float(e.avg_origin[2]) for e in my_bid_entries]
        bv.dir_x = [float(e.avg_dir[0]) for e in my_bid_entries]
        bv.dir_y = [float(e.avg_dir[1]) for e in my_bid_entries]
        bv.dir_z = [float(e.avg_dir[2]) for e in my_bid_entries]
        bv.num_rays = [int(e.num_rays) for e in my_bid_entries]
        bv.avg_score = [float(e.avg_score) for e in my_bid_entries]
        self._my_bids_pub.publish(bv)
        # Broadcast our committed instance (label + bearing in global ENU) so
        # peers can dedup per-instance, not just by label. '' = uncommitted.
        committed_str = ''
        if (self._assigned_target is not None and self._committed_to_assigned
                and self._committed_target_last_origin is not None
                and self._boot_enu is not None):
            o = np.asarray(self._committed_target_last_origin, float) + self._boot_enu
            d = np.asarray(self._committed_target_last_dir, float)
            committed_str = json.dumps({
                'label': self._assigned_target,
                'ox': float(o[0]), 'oy': float(o[1]), 'oz': float(o[2]),
                'dx': float(d[0]), 'dy': float(d[1]), 'dz': float(d[2])})
        self._committed_target_pub.publish(String(data=committed_str))

        own_done = sorted(self._behavior_manager.completed_queries)
        peer_done_lines = []
        for pname in sorted(self._peer_state.peer_completed.keys()):
            pdone = sorted(self._peer_state.peer_completed[pname])
            if pdone:
                peer_done_lines.append(f'  {pname}: {pdone}')
        bids_lines = [f'assigned: {self._assigned_target} '
                      f'(committed={self._committed_to_assigned})',
                      f'completed (own): {own_done if own_done else "none"}']
        if peer_done_lines:
            bids_lines.append('completed (peers):')
            bids_lines.extend(peer_done_lines)
        else:
            bids_lines.append('completed (peers): none')

        if rays_avoided > 0:
            by_peer: dict = {}
            for lbl, pname in avoided_breakdown:
                by_peer.setdefault(pname, []).append(lbl)
            parts = []
            for pname in sorted(by_peer):
                lbls = by_peer[pname]
                parts.append(f'{pname}:{len(lbls)} ({",".join(sorted(set(lbls)))})')
            bids_lines.append(
                f'rays_avoided={rays_avoided} (lost to peers — {"; ".join(parts)})')
        else:
            bids_lines.append('rays_avoided=0')
        bids_lines.extend([
            '',
            f'my_bids ({self._robot_name}, id={self._my_id}):',
        ])
        if my_bid_entries:
            for e in sorted(my_bid_entries,
                            key=lambda x: (x.label, -x.value)):
                bids_lines.append(
                    f'  {e.label:<14}  {e.value:>10.3f} '
                    f'(rays={e.num_rays:<3} '
                    f'dir=({e.avg_dir[0]:+.2f},{e.avg_dir[1]:+.2f}))')
        else:
            bids_lines.append('  (none)')
        bids_lines.append('')
        bids_lines.append(f'peer_bids ({len(self._peer_state.peer_bids)} peers):')
        if self._peer_state.peer_bids:
            for peer_name in sorted(self._peer_state.peer_bids.keys()):
                pb = self._peer_state.peer_bids[peer_name]
                pid = self._peer_state.peer_ids.get(peer_name, '?')
                bids_lines.append(f'  {peer_name} (id={pid}):')
                if pb:
                    for e in sorted(pb, key=lambda x: (x.label, -x.value)):
                        bids_lines.append(
                            f'    {e.label:<14}  {e.value:>10.3f} '
                            f'(rays={e.num_rays:<3} '
                            f'dir=({e.avg_dir[0]:+.2f},{e.avg_dir[1]:+.2f}))')
                else:
                    bids_lines.append('    (empty)')
        else:
            bids_lines.append('  (none — no peers heard yet)')
        self._bids_table_pub.publish(String(data='\n'.join(bids_lines)))
        if self._debug_coord and self._is_baseline:
            # Baselines ignore the auction — log a concise heartbeat instead of
            # the assigned/committed/bids spam (the behavior logs its own choice).
            self.get_logger().info(
                f'[coord] mode={self._behavior_mode} (baseline) '
                f'targets={self._target_objects}',
                throttle_duration_sec=2.0)
        elif self._debug_coord:
            def _fmt_bid_list(entries):
                if not entries:
                    return '[]'
                return '[' + ', '.join(f'{e.label}:{e.value:.1f}'
                                       for e in entries) + ']'

            _pcommit = self._peer_state.peer_committed_target
            peer_str = ', '.join(
                f'{n}={_fmt_bid_list(b)}'
                + (f' commit={_pcommit[n]}' if _pcommit.get(n) else '')
                for n, b in self._peer_state.peer_bids.items()
            ) or '(none)'

            self.get_logger().info(
                f'[coord] mode={self._behavior_mode} '
                f'assigned={self._assigned_target} '
                f'committed={self._committed_to_assigned} | '
                f'my_bids={_fmt_bid_list(my_bid_entries)} | '
                f'peer_bids={peer_str}',
                throttle_duration_sec=2.0)

        # Proximity-voxel deconfliction: peers' positions + committed points so a
        # drone defers a nearby cluster to a closer / committed peer.
        vb = self._behavior_manager.voxel_behavior
        vb.my_id = self._my_id
        vb.fresh_peer_points = [
            (self._peer_state.peer_ids.get(n), self._peer_state.peer_positions[n])
            for n in fresh_peers if n in self._peer_state.peer_positions
            and not self._independent_greedy and self._use_peer_allocation_state]
        vb.peer_committed_points = [
            self._ray_point(po, pd)
            for (_n, _lbl, po, pd, _pid) in peer_committed_instances]

        prev_mode = self._behavior_mode
        # Cluster over EVERY configured target label so confirmed_targets /
        # AABBs publish from tick 1.
        voxel_targets = list(self._target_objects or [])
        if self._frontier_only_baseline:
            # Baseline = pure-frontier navigation, but we still want PASSIVE
            # detection: run the voxel clustering so target_voxel_clusters
            # populates and AABBs / confirmed_targets publish to Foxglove for
            # anything the drone happens to fly past. Pass no committed ray so
            # EVERY detected cluster is recorded (not just one tied to an
            # auction commitment), and ignore the return value — voxel-MODE
            # must never activate here, so we hard-force Frontier-based.
            self._behavior_manager.voxel_behavior.condition_check(
                self._vox_xyz, self._vox_scores, self._query_labels,
                voxel_targets, committed_origin=None, committed_dir=None)
            # Passive arrival: clusters within 3 m flip to 'visited'; never
            # touches the nav candidate pool, so baseline stays pure frontier.
            self._mark_reached(self._cur_pose)
            self._behavior_manager.behavior_mode = 'Frontier-based'
        elif self._vlfm_baseline:
            # VLFM baseline. Navigation is VLFMBehavior's; hard-force VLFM-based
            # so voxel-MODE never activates.
            #
            # vlfm_use_voxel_targets gates the 3D semantic voxel field for
            # EVERYTHING, not just go-to-object navigation. Off = the published
            # method's capability set: it has no 3D semantic map, so it cannot
            # cluster one into AABBs either. That costs the passive detection
            # channel — no confirmed_targets, hence no CONFIRMED/VISITED events
            # and no groundtruth_comparison for this run — which is the honest
            # consequence, not a regression. What VLFM *can* say about a target
            # is ray-derived and still recorded: intent_events carries the
            # pursue record (what it went after) and the release record with
            # why='arrived, rays gone' (its own arrival signal — reached the
            # lead and its supporting rays fell silent).
            if self._vlfm_use_voxel_targets:
                self._behavior_manager.voxel_behavior.condition_check(
                    self._vox_xyz, self._vox_scores, self._query_labels,
                    voxel_targets, committed_origin=None, committed_dir=None)
                self._mark_reached(self._cur_pose)
            self._drain_intent_log(
                self._behavior_manager.vlfm_behavior)
            self._behavior_manager.behavior_mode = 'VLFM-based'
        elif self._conavgpt_baseline:
            # Co-NavGPT baseline. Selection is the VLM's; everything else is
            # frontier exploration, so hard-force CoNavGPT-based and let voxel
            # MODE stay off. The published method carries a 2D detector, and
            # passive voxel detection is its honest analog: clusters populate
            # for anything the drone flies past, but never steer it.
            self._behavior_manager.voxel_behavior.condition_check(
                self._vox_xyz, self._vox_scores, self._query_labels,
                voxel_targets, committed_origin=None, committed_dir=None)
            self._mark_reached(self._cur_pose)
            # Peers relay the leader's assignment; a non-leader has no local
            # assigner, so this is its only source.
            for _pname, _praw in \
                    self._peer_state.peer_conavgpt_assignment.items():
                self._conavgpt_apply_assignment(_praw, _pname)
            self._drain_intent_log(
                self._behavior_manager.conavgpt_behavior)
            self._behavior_manager.behavior_mode = 'CoNavGPT-based'
        else:
            self._behavior_manager.mode_select(
                query_labels=self._query_labels,
                target_objects=voxel_targets,
                vox_xyz=self._vox_xyz,
                vox_scores=self._vox_scores,
                committed_origin=self._committed_target_last_origin,
                committed_dir=self._committed_target_last_dir,
                cur_pose=self._cur_pose,
                committed_bb_center=self._committed_bb_center,
            )
            # Passive arrival: a BB within VISIT_REACH_M of the drone flips to
            # 'visited' (accidental close passes count; status-only, nav unaffected).
            self._mark_reached(self._cur_pose)
        self._behavior_mode = self._behavior_manager.behavior_mode

        if self._behavior_mode != prev_mode:
            self.get_logger().info(f'behavior mode: {prev_mode} -> {self._behavior_mode}')
            self._waypoint_locked = False
            self._target_waypoint = None
            self._target_waypoint2 = None

        if self._cur_pose is not None:
            self._stamp_cells_xy(self._cur_pose[:2].reshape(1, 2))
            if self._vox_xyz is not None and self._vox_xyz.shape[0] > 0:
                self._stamp_cells_xy(self._vox_xyz[:, :2])
            if self._frontiers is not None and self._frontiers.shape[0] > 0:
                # Skip raycast stamping unless the drone has moved at least
                # coverage_raycast_min_step_m since the last stamp. Hover
                # otherwise re-paints the same starburst every tick.
                cur_xy = self._cur_pose[:2]
                moved_enough = (
                    self._last_raycast_xy is None
                    or float(np.linalg.norm(cur_xy - self._last_raycast_xy))
                       >= self._raycast_min_step_m)
                if moved_enough:
                    # frontiers cols 0:3 are RDF; convert to FLU XY for raycast.
                    fr_rdf = self._frontiers[:, :3]
                    fr_flu_xy = np.stack(
                        [fr_rdf[:, 2], -fr_rdf[:, 0]], axis=1)
                    self._stamp_raycast_cells(cur_xy, fr_flu_xy)
                    self._last_raycast_xy = cur_xy.copy()

        own_centers = self._own_cell_centers_xy()
        zone_chunks = [own_centers] if own_centers.shape[0] > 0 else []
        for pz in self._peer_state.peer_completed_zones.values():
            if pz is not None and pz.shape[0] > 0:
                zone_chunks.append(pz)
        completed_zones_xy = np.vstack(zone_chunks) if zone_chunks else None

        self._publish_completed_zones()

        # Polygon-area completion gate. Uses merged own+peer cells so a swarm
        # can finish together. Once tripped, stays tripped for the run.
        if self._search_area_xy is not None and completed_zones_xy is not None:
            frac = self._coverage_fraction(
                self._search_area_xy, completed_zones_xy)
            self._last_coverage_frac = frac
            # Log every new 10% bucket crossed, once each.
            bucket = min(int(frac * 10), 10)
            while self._coverage_milestone < bucket:
                self._coverage_milestone += 1
                pct = self._coverage_milestone * 10
                if pct > 0:
                    self.get_logger().info(
                        f'[coverage] reached {pct}% of polygon '
                        f'(actual {frac * 100:.1f}%)')
            if not self._search_complete and frac >= self._coverage_threshold:
                self._search_complete = True
                self._completion_reason = 'coverage'
                self.get_logger().info(
                    f'search complete: coverage {frac * 100:.1f}% '
                    f'>= {self._coverage_threshold * 100:.1f}% '
                    f'of polygon area — hovering in place')
            elif self._debug_coord:
                self.get_logger().info(
                    f'[coverage] {frac * 100:.1f}% '
                    f'(threshold {self._coverage_threshold * 100:.1f}%)',
                    throttle_duration_sec=2.0)

        if self._search_complete:
            # Final dump on the coverage path, forced to capture the reason.
            self._maybe_dump_results(force=True)
            if self._cur_pose is not None:
                hover = Path()
                hover.header.stamp = self.get_clock().now().to_msg()
                hover.header.frame_id = 'map'
                ps = PoseStamped()
                ps.header = hover.header
                ps.pose.position.x = float(self._cur_pose[0])
                ps.pose.position.y = float(self._cur_pose[1])
                ps.pose.position.z = float(self._cur_pose[2])
                ps.pose.orientation.w = 1.0
                hover.poses.append(ps)
                self._path_pub.publish(hover)
            self._waypoint_locked = True
            self._target_waypoint = (self._cur_pose.copy()
                                     if self._cur_pose is not None else None)
            self._target_waypoint2 = self._target_waypoint
            self._nav_mode_pub.publish(
                String(data=_NAV_MODE_TAG['Complete']))
            completed = sorted(self._behavior_manager.completed_queries)
            self._completed_targets_pub.publish(
                String(data=json.dumps(completed)))
            self._last_completed = completed
            self._flush_auction_trace()
            return

        self._waypoint_locked, self._target_waypoint, self._target_waypoint2 = \
            self._behavior_manager.behavior_execute(
                behavior_mode=self._behavior_mode,
                frontiers=self._frontiers,
                cur_pose_np=self._cur_pose,
                waypoint_locked=self._waypoint_locked,
                target_waypoint=self._target_waypoint,
                target_waypoint2=self._target_waypoint2,
                publisher_dict=self._publisher_dict,
                vox_xyz=self._vox_xyz,
                vox_scores=self._vox_scores,
                query_labels=self._query_labels,
                peer_state=self._planning_peer_state(),
                peer_weights=self._peer_weights_by_name(now),
                completed_zones_xy=completed_zones_xy,
                cell_size_m=self._cell_size_m,
                my_id=self._my_id,
                search_area_xy=self._search_area_xy,
                debug_logger=(self.get_logger() if self._debug_coord else None),
                assigned_target=self._assigned_target,
                committed_target_dir=(
                    None if self._frontier_only_baseline
                    else self._committed_target_last_dir),
                committed_target_origin=(
                    None if self._frontier_only_baseline
                    else self._committed_target_last_origin),
                committed_bb_center=(
                    None if self._frontier_only_baseline
                    else self._committed_bb_center),
                ray_origins=self._ray_origins,
                ray_scores=self._ray_scores,
                ray_dirs=self._ray_dirs,
                target_objects=self._target_objects,
                conavgpt_ctx=(self._conavgpt_ctx(fresh_peers)
                              if self._conavgpt_baseline else None),
            )

        if self._conavgpt_baseline:
            self._conavgpt_publish_round()

        self._nav_mode_pub.publish(
            String(data=_NAV_MODE_TAG.get(self._behavior_mode, 'idle')))

        # Pursuit stuck watchdog: if the drone can't reach the current approach
        # waypoint in a target-pursuit mode, tell the active behavior to try a
        # different approach for the same target (a real target with a bad
        # viewpoint) rather than sit against the obstacle. Frontier mode keeps
        # its own blacklist watchdog, so this only covers ray/voxel.
        if self._behavior_mode == 'Ray-based':
            if self._pursuit_stuck.update(self._cur_pose, self._target_waypoint2):
                self._behavior_manager.ray_behavior.note_stuck()
                if self._debug_coord:
                    self.get_logger().warn(
                        '[stuck] ray approach unreachable — trying alternate '
                        'approach for the same lead')
        elif self._behavior_mode == 'Voxel-based':
            if self._pursuit_stuck.update(self._cur_pose, self._target_waypoint2):
                self._behavior_manager.voxel_behavior.note_stuck()
                self._waypoint_locked = False   # force re-plan from new azimuth
                if self._debug_coord:
                    self.get_logger().warn(
                        '[stuck] voxel standoff unreachable — rotating approach '
                        'azimuth around the cluster')
        else:
            self._pursuit_stuck.reset()

        # Dead-assignment watchdog: assigned a confirmed BB but the behavior fell
        # through to Frontier (won't pursue it) for _bb_release_timeout_s. If the
        # behavior's own visited test agrees the box is visited, the auction and
        # behavior disagree on 'visited' (a merge/propagation gap) — reconcile by
        # propagating visited so the task drops fleet-wide and the auction re-
        # solves. Only release when the behavior itself deems it visited, so a
        # genuinely-unvisited target is never dropped (that case is Ray/Voxel
        # mode, not Frontier, and never trips this).
        if (my_task is not None and my_task.status not in ('ray', 'ray-localized')
                and self._behavior_mode == 'Frontier-based'):
            if self._bb_dead_since is None:
                self._bb_dead_since = now
            elif now - self._bb_dead_since >= self._bb_release_timeout_s:
                c = np.asarray(my_task.centroid, dtype=float)[:3]
                s = np.asarray(my_task.size, dtype=float)[:3]
                vb = self._behavior_manager.voxel_behavior
                if (vb.is_visited(c, s, my_task.label)
                        or self._bb_is_visited(my_task.label, c, s)):
                    self._add_visited(my_task.label, np.concatenate([c, s]))
                    if not vb.is_visited(c, s, my_task.label):
                        vb.visited_instances.append((my_task.label, c, s))
                    if self._debug_coord:
                        self.get_logger().warn(
                            f'[dead-bb] released already-visited assignment '
                            f'{my_task.label} @ ({c[0]:.0f},{c[1]:.0f}) after '
                            f'{self._bb_release_timeout_s:.0f}s parked in Frontier')
                self._bb_dead_since = None
        else:
            self._bb_dead_since = None

        completed = sorted(self._behavior_manager.completed_queries)
        # Publish every tick (not just on change) so peers and any restarted
        # gossip_node always see the latest list of completed targets.
        self._completed_targets_pub.publish(String(data=json.dumps(completed)))
        self._last_completed = completed

        # Compact mode-tagged status line. Verbose ray/voxel/wp counts are in
        # the debug topics now; this line drives action feedback so keep it
        # short.
        ray_beh = self._behavior_manager.ray_behavior
        parts = [f'[{self._behavior_mode}]']
        if ray_beh.current_target:
            parts.append(f'target={ray_beh.current_target}')
        if completed:
            parts.append(f'completed={completed}')
        self.get_logger().info(' '.join(parts), throttle_duration_sec=2.0)

        # Keep the result file fresh so a cancel has current data to compile.
        self._maybe_dump_results()

        self._flush_auction_trace()


def main(args=None):
    rclpy.init(args=args)
    node = RavenNavNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Best-effort final dump on shutdown (e.g. SIGTERM on task cancel).
        try:
            node._maybe_dump_results(force=True)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()
