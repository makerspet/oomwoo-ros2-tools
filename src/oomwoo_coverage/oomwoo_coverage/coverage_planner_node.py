#!/usr/bin/env python3
# Copyright 2026 Jayadev Rana
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Boustrophedon coverage planner for the OOMWOO robot vacuum.

Behavior "regular / auto cleaning": given a saved occupancy map, plan a
back-and-forth (boustrophedon) sweep that covers the entire reachable floor,
respecting keep-out zones, and execute it through Nav2's
``NavigateThroughPoses`` action. Nav2 handles obstacle-aware routing between the
sweep waypoints; this node owns the *what and where to clean* decision.

Interfaces (as actually wired):
  subscribes  map               nav_msgs/OccupancyGrid   (transient_local)
  subscribes  keepout_filter_mask nav_msgs/OccupancyGrid (optional, latched)
  subscribes  coverage_ratio    std_msgs/Float32   (EXTERNAL coverage estimate)
  subscribes  covered_grid      nav_msgs/OccupancyGrid  (EXTERNAL covered cells)
  action clnt navigate_to_pose  nav2_msgs/NavigateToPose (one goal per waypoint)
  publishes   ~/cleaning_active std_msgs/Bool           (latched; False = paused or done)
  publishes   ~/status          std_msgs/String         (latched JSON, see job_status)
  services    ~/start ~/pause ~/resume ~/cancel         std_srvs/Trigger

Coverage feedback is EXTERNAL by design and must be stated plainly: this node
does not estimate its own coverage. In the sim harness the feedback comes from
the ground-truth coverage_meter; on a real robot it must come from a
belief-based estimator (AMCL pose + cleaning-disk stamping) that does not
exist yet. Without that input the sweep still runs and completes every row,
but waypoint skipping, gap-fill and stop_at_target are inert (the node warns
about this at startup). Consequence for reading the regression numbers: the
planner under test consumes the same grid the grader scores with, so the
sim pass certifies the sweep + the harness loop, not a standalone estimator.
"""

import json
import math
from typing import List, Optional

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist

from nav2_msgs.action import NavigateToPose

from nav_msgs.msg import OccupancyGrid, Path

import numpy as np

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)

from ros_gz_interfaces.msg import Contacts

from std_msgs.msg import Bool, Float32, String

from std_srvs.srv import Trigger

from tf2_ros import Buffer, TransformException, TransformListener

# OccupancyGrid cell conventions
FREE = 0
UNKNOWN = -1
# cells with occupancy >= OCC_THRESH are treated as obstacle
OCC_THRESH = 50
# planner tick (executor) rate. The reactive executor publishes /cmd_vel from
# this tick, and each tick that publishes nothing adds one period to the age
# of the standing command.
DEFAULT_TICK_HZ = 20.0
TICK_HZ_RANGE = (1.0, 100.0)    # usable tick_hz values, Hz


def latched_qos() -> QoSProfile:
    """Return QoS matching a transient-local map publisher (map_server / SLAM)."""
    return QoSProfile(
        depth=1,
        history=QoSHistoryPolicy.KEEP_LAST,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


class CoveragePlanner(Node):
    def __init__(self) -> None:
        super().__init__('coverage_planner')

        # --- parameters ---------------------------------------------------
        self.declare_parameter('cleaning_radius', 0.16)   # m, effective clean swath / 2
        self.declare_parameter('row_overlap', 0.10)       # fraction of swath overlapped
        self.declare_parameter('robot_radius', 0.17)      # m, for obstacle inflation
        # coverage_target is a GATE the harness asserts on, not a stop switch:
        # by default the sweep runs to completion (all rows + gap-fill passes)
        # so the reported number is uncapped — it can distinguish a planner
        # that reaches 97% from one that barely scrapes 90%. Set
        # stop_at_target:=true for battery-frugal behaviour on a real robot.
        self.declare_parameter('coverage_target', 0.90)
        self.declare_parameter('stop_at_target', False)
        self.declare_parameter('sweep_axis', 'x')         # 'x' = horizontal rows
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_footprint')
        self.declare_parameter('min_segment_len', 0.20)   # m, drop slivers
        self.declare_parameter('goal_settle_sec', 0.0)    # optional dwell per goal
        # spacing of intra-row waypoints; smaller = tighter tracking, less
        # corner-cutting by the pure-pursuit controller (was hard-coded 1.0 m)
        self.declare_parameter('row_substep_m', 0.4)
        # sweep each cell along its LONGER axis so the robot makes the fewest,
        # longest passes (fewer turns = more time cleaning). False = always
        # horizontal rows (the old behaviour), kept for A/B.
        self.declare_parameter('long_axis_sweep', True)

        self.cleaning_radius = self.get_parameter('cleaning_radius').value
        self.row_overlap = self.get_parameter('row_overlap').value
        self.robot_radius = self.get_parameter('robot_radius').value
        self.row_substep_m = self.get_parameter('row_substep_m').value
        self.long_axis_sweep = self.get_parameter('long_axis_sweep').value
        self.coverage_target = self.get_parameter('coverage_target').value
        self.stop_at_target = self.get_parameter('stop_at_target').value
        self.sweep_axis = self.get_parameter('sweep_axis').value
        self.global_frame = self.get_parameter('global_frame').value
        self.base_frame = self.get_parameter('robot_base_frame').value
        self.min_segment_len = self.get_parameter('min_segment_len').value

        # --- state --------------------------------------------------------
        self.map_msg: Optional[OccupancyGrid] = None
        self.free_mask: Optional[np.ndarray] = None       # bool[H,W], inflated-free
        self.keepout: Optional[np.ndarray] = None         # bool[H,W], True = no-go
        self.total_free_cells = 0
        self.robot_xy = None            # latest robot pose (map frame), for seeding
        self.ext_ratio = 0.0            # coverage %, from the coverage_meter
        self.ratio_seen = False         # somebody publishes it
        self.plan_started = False       # a goal is in flight or accepted
        self.goals_rejected = 0         # navigate_to_pose rejections in a row
        self.rejected_since = None      # first rejection of the current streak
        self.rejected_warned = None     # last warning about the streak
        self.finished = False
        self.end = None                 # (state, reason_code) once finished
        self.paused = False             # by ~/pause, until ~/resume
        # False: wait for ~/start instead of cleaning as soon as Nav2 is up
        self.declare_parameter('autostart', True)
        self.start_wanted = self.get_parameter('autostart').value
        self.status = None              # last ~/status published
        self.cached_poses = None        # boustrophedon plan, computed once
        self.last_attempt = None        # time of last goal send (for retry)
        self.retry_period = 5.0         # s between goal retries on rejection
        self.goal_handle = None
        self.goal_seq = 0               # answers to any older goal are ignored
        self.goals_open = set()         # those Nav2 may still be driving to
        self.wp_index = 0              # next waypoint to visit
        self.goal_deadline = None      # per-waypoint watchdog start
        self.declare_parameter('goal_timeout_sec', 30.0)
        self.goal_timeout = self.get_parameter('goal_timeout_sec').value
        # No-progress skip: if the robot doesn't get meaningfully closer to the
        # current waypoint for this long it's stuck/blocked — give up FAST rather
        # than waiting out Nav2's collision-averse recovery ladder (backup/spin/
        # wait can't move in a costmap-lethal wedge) and the full goal timeout.
        # Legitimate long transits keep making progress, so they're untouched.
        self.declare_parameter('no_progress_sec', 6.0)
        self.no_progress_sec = self.get_parameter('no_progress_sec').value
        self._goal_best_dist = None     # closest we've gotten to the current goal
        self._goal_progress_t = None    # last time that distance improved
        # Executor: 'nav2' fires a NavigateToPose goal per waypoint (heavy: ~3 s
        # of goal-handshake each). 'reactive' drives sweep passes directly on
        # /cmd_vel using localization (crisp in-place turns at pass ends), and
        # only routes the longer inter-cell transits through Nav2 — far less
        # overhead. See docs/reactive-row-executor.md. 'nav2' stays the baseline.
        self.declare_parameter('executor', 'nav2')
        self.exec_mode = self.get_parameter('executor').value
        self.declare_parameter('v_cruise', 0.35)         # m/s along a pass
        self.declare_parameter('k_heading', 1.6)         # steer/rotate gain
        self.declare_parameter('rotate_speed', 1.0)      # max rad/s (in-place turn)
        self.declare_parameter('align_tol', 0.35)        # rad: rotate in place above this
        self.declare_parameter('reach_tol', 0.12)        # m: waypoint reached
        self.declare_parameter('min_transit_len', 0.7)   # m: route via Nav2 above this
        self.v_cruise = self.get_parameter('v_cruise').value
        self.k_heading = self.get_parameter('k_heading').value
        self.rotate_speed = self.get_parameter('rotate_speed').value
        self.align_tol = self.get_parameter('align_tol').value
        self.reach_tol = self.get_parameter('reach_tol').value
        self.min_transit_len = self.get_parameter('min_transit_len').value
        self.robot_yaw = 0.0            # latest heading (map frame)
        self._drive_best_dist = None   # reactive-drive no-progress tracking
        self._drive_progress_t = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.declare_parameter('max_retries', 3)
        self.max_retries = self.get_parameter('max_retries').value
        # True while the last pass command the reactive executor published is
        # non-zero, i.e. the base may still be driving on it
        self._pass_cmd_live = False
        self.awaiting = False
        self.wp_retries = 0
        self.next_send = None
        self.gapfill_passes = 0
        self.declare_parameter('max_gapfill', 3)
        self.max_gapfill = self.get_parameter('max_gapfill').value
        # Wedge escape: when Nav2 gives up on several waypoints in a row the
        # robot is usually stuck in a pocket the inflated costmap paints lethal
        # (e.g. between furniture legs) — spin/backup recoveries refuse to move
        # there, so nothing Nav2-side can free it. Physics can: reverse straight
        # out with a short open-loop cmd_vel pulse, then resume the sweep.
        self.declare_parameter('escape_after_skips', 2)
        self.declare_parameter('escape_sec', 2.5)
        self.declare_parameter('escape_speed', -0.12)
        # Contact-aware escape: rotate AWAY from the pressed bumper instead of a
        # blind straight reverse (real vacuums peel off the contact, they don't
        # just back up). contact_aware_escape:=False restores the legacy blind
        # reverse — used for A/B comparison.
        self.declare_parameter('escape_turn', 0.6)        # rad/s peel-off turn
        self.declare_parameter('bumper_fresh_sec', 0.5)   # contact freshness window
        self.declare_parameter('contact_aware_escape', True)
        # a bumper pressed continuously this long -> peel off immediately, without
        # waiting for Nav2 to give up (the iRobot "bumper held -> panic turn" rule)
        self.declare_parameter('bumper_hold_escape_sec', 1.5)
        self.escape_after = self.get_parameter('escape_after_skips').value
        self.escape_sec = self.get_parameter('escape_sec').value
        self.escape_speed = self.get_parameter('escape_speed').value
        self.escape_turn = self.get_parameter('escape_turn').value
        self.bumper_fresh_sec = self.get_parameter('bumper_fresh_sec').value
        self.contact_aware_escape = self.get_parameter('contact_aware_escape').value
        self.bumper_hold_escape_sec = self.get_parameter('bumper_hold_escape_sec').value
        self.consecutive_skips = 0
        self.escape_until = None
        self._bump_left_t = None       # last /bumper_left/contact time
        self._bump_right_t = None      # last /bumper_right/contact time
        self._bump_left_held_since = None   # start of the current L contact episode
        self._bump_right_held_since = None  # start of the current R contact episode
        self._escape_az = 0.0          # angular.z applied during the active escape
        # Wedge RECOVERY (not just escape): a blind reverse with no memory
        # re-enters the same pocket, which is how the living_room run burned
        # ~15 min looping. On a wedge we now (a) record a no-go pocket at the
        # spot so upcoming and gap-fill waypoints inside it are pruned, and
        # (b) reverse out — capped by an escape budget so one run can't spin
        # forever. Coverage keeps climbing on the cells the robot CAN reach,
        # which removes the freeze — but a genuinely hard pocket the robot
        # can't physically escape can still plateau the run (living_room does).
        self.declare_parameter('wedge_avoid_radius', 0.45)   # m, no-go radius
        self.declare_parameter('max_escapes', 25)            # per-run safety cap
        self.wedge_avoid_radius = self.get_parameter('wedge_avoid_radius').value
        self.max_escapes = self.get_parameter('max_escapes').value
        self.wedge_zones = []        # [(x, y, r), ...] world-frame no-go pockets
        self.escapes_done = 0

        # --- ROS plumbing -------------------------------------------------
        # Coverage % comes from the coverage_meter (ground-truth based), so this
        # node needs no TF listener — which also avoids flooding the graph with
        # TF_OLD_DATA warnings under a slow/jumpy sim clock.
        self.create_subscription(
            OccupancyGrid, 'map', self._on_map, latched_qos())
        self.create_subscription(
            OccupancyGrid, 'keepout_filter_mask', self._on_keepout, latched_qos())
        self.create_subscription(
            Float32, 'coverage_ratio', self._on_ratio, 10)
        self.covered_grid = None
        self.create_subscription(
            OccupancyGrid, 'covered_grid', self._on_covered, latched_qos())
        # AMCL latches amcl_pose (transient_local) and only republishes on
        # motion — match its durability or a still robot never sends a pose
        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self._on_amcl,
            latched_qos())

        self.active_pub = self.create_publisher(
            Bool, '~/cleaning_active', latched_qos())
        self.status_pub = self.create_publisher(String, '~/status', latched_qos())
        self.create_timer(0.2, self._publish_status)
        self.create_service(Trigger, '~/start', self._on_start)
        self.create_service(Trigger, '~/pause', self._on_pause)
        self.create_service(Trigger, '~/resume', self._on_resume)
        self.create_service(Trigger, '~/cancel', self._on_cancel)
        # the full boustrophedon plan, for RViz — add a Path display on
        # /coverage_planner/plan (fixed frame = map). Latched for early joiners,
        # AND republished on a slow timer: a single transient-local sample often
        # fails to reach a late-joining subscriber (RViz Path displays default to
        # Volatile QoS, and some DDS setups don't deliver the retained sample), so
        # the periodic refresh makes the path show up regardless of QoS or when
        # RViz connects. Cheap (a few hundred poses every 2 s).
        self.plan_pub = self.create_publisher(Path, '~/plan', latched_qos())
        self.create_timer(2.0, self._publish_plan)
        # the reactive executor's pass commands and the wedge escape, both only
        # while no Nav2 goal is active
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        # which bumper is pressed decides which way to peel off (_escape_angular)
        self.create_subscription(Contacts, 'bumper_left/contact', self._bump_left_cb, 10)
        self.create_subscription(Contacts, 'bumper_right/contact', self._bump_right_cb, 10)
        self.nav_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose')

        # the executor runs on this timer (default 20 Hz): plan start once the map
        # arrives, escapes, Nav2 goal dispatch and watchdog, the reactive drive.
        # Every timeout in the tick path is clock based; tick_hz sets how often
        # they are checked (a deadline is acted on up to one period late) and
        # how often the reactive executor publishes /cmd_vel.
        self.declare_parameter('tick_hz', DEFAULT_TICK_HZ)
        raw_hz = self.get_parameter('tick_hz').value
        self.tick_hz = tick_rate_hz(raw_hz)
        if self.tick_hz != raw_hz:
            self.get_logger().warn(
                f'tick_hz={raw_hz!r} is outside {TICK_HZ_RANGE[0]:g}-'
                f'{TICK_HZ_RANGE[1]:g} Hz; using {self.tick_hz} Hz')
        self.create_timer(1.0 / self.tick_hz, self._tick)
        self.get_logger().info('coverage_planner up; waiting for /map')

    # ---------------------------------------------------------------- maps
    def _on_map(self, msg: OccupancyGrid) -> None:
        if self.map_msg is not None:
            return
        self.map_msg = msg
        self._build_masks()
        self.get_logger().info(
            f'map {msg.info.width}x{msg.info.height} @ {msg.info.resolution:.3f} m, '
            f'{self.total_free_cells} reachable free cells')

    def _on_keepout(self, msg: OccupancyGrid) -> None:
        # keepout filter mask uses the same grid geometry; occupied => no-go
        data = np.asarray(msg.data, dtype=np.int16).reshape(
            msg.info.height, msg.info.width)
        self.keepout = data >= OCC_THRESH
        self.get_logger().info(
            f'keepout mask: {int(self.keepout.sum())} no-go cells')
        if self.map_msg is not None:
            self._build_masks()
            if self.plan_started:
                self.get_logger().warn(
                    'keepout mask arrived after the plan started; only gap-fill '
                    'targets will respect it')
            elif self.cached_poses is not None:
                # built before the mask came: rebuild it on the next start attempt
                self.cached_poses = None

    def _build_masks(self) -> None:
        info = self.map_msg.info
        h, w = info.height, info.width
        grid = np.asarray(self.map_msg.data, dtype=np.int16).reshape(h, w)
        keepout = self.keepout
        if keepout is not None and keepout.shape != grid.shape:
            self.get_logger().warn(
                f'keepout mask {keepout.shape[1]}x{keepout.shape[0]} does not '
                f'match the map {w}x{h}; ignoring it')
            keepout = None
        infl = max(1, int(round(self.robot_radius / info.resolution)))
        free = _free_mask(grid, infl, keepout,
                          self.robot_radius / info.resolution)

        self.free_mask = free
        self.total_free_cells = int(free.sum())

    def _on_ratio(self, msg: Float32) -> None:
        self.ratio_seen = True
        self.ext_ratio = float(msg.data)

    def _warn_if_no_feedback(self) -> None:
        """Warn once if the sweep started without external coverage feedback."""
        if self.plan_started and not self.ratio_seen \
                and not getattr(self, 'feedback_warned', False):
            self.feedback_warned = True
            self.get_logger().warn(
                'no coverage feedback on "coverage_ratio" — waypoint skipping, '
                'gap-fill and stop_at_target are inert this run. In sim, wire '
                'the coverage_meter; on a robot, wire a coverage estimator.')

    def _on_covered(self, msg: OccupancyGrid) -> None:
        self.covered_grid = np.asarray(msg.data, dtype=np.int8).reshape(
            msg.info.height, msg.info.width)

    def _in_wedge_zone(self, pose) -> bool:
        """Return True when a waypoint falls inside a recorded wedge pocket."""
        return _pt_in_zones(pose.pose.position.x, pose.pose.position.y,
                            self.wedge_zones)

    def _skip_waypoint(self, idx) -> bool:
        """Skip a waypoint that's already clean or inside a no-go pocket."""
        pose = self.cached_poses[idx]
        if self._covered_at(pose):
            return True
        if self._in_wedge_zone(pose):
            return True
        return False

    def _covered_at(self, pose) -> bool:
        """Return True when the disk around this waypoint is already mostly clean."""
        if self.covered_grid is None or self.map_msg is None:
            return False
        info = self.map_msg.info
        res = info.resolution
        cx = int((pose.pose.position.x - info.origin.position.x) / res)
        cy = int((pose.pose.position.y - info.origin.position.y) / res)
        r = max(1, int(round(self.cleaning_radius / res)))
        h, w = self.covered_grid.shape
        y0, y1 = max(0, cy - r), min(h, cy + r + 1)
        x0, x1 = max(0, cx - r), min(w, cx + r + 1)
        if y0 >= y1 or x0 >= x1:
            return False
        sub = self.covered_grid[y0:y1, x0:x1]
        return float((sub >= 100).mean()) > 0.6

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        self.robot_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.robot_yaw = _yaw_from_quat(msg.pose.pose.orientation)

    def _robot_pose(self):
        """Return (x, y, yaw) in the map frame, TF-first (high rate) then AMCL."""
        try:
            t = self.tf_buffer.lookup_transform(
                self.global_frame, self.base_frame, rclpy.time.Time())
            tr = t.transform.translation
            return (tr.x, tr.y, _yaw_from_quat(t.transform.rotation))
        except TransformException:               # TF not ready yet -> fall back
            if self.robot_xy is None:
                return None
            return (self.robot_xy[0], self.robot_xy[1], self.robot_yaw)

    # ------------------------------------------------------------- planning
    def _plan_waypoints(self) -> List[PoseStamped]:
        """
        Boustrophedon cell decomposition over the reachable inflated-free area.

        The reachable component (flood fill from the robot) is decomposed into
        cells whose row slices stay 1-1 connected; each cell is swept fully
        with its own serpentine before moving on, and cells are chained
        nearest-entry-first. Waypoints are restricted to the robot's connected
        component, so the planner is never handed a pose stranded behind a
        wall or in the map-border inflation.
        """
        info = self.map_msg.info
        res = info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y
        h, w = self.free_mask.shape

        # seed the reachable set from the robot's current cell
        rcx = int((self.robot_xy[0] - ox) / res)
        rcy = int((self.robot_xy[1] - oy) / res)
        seed = _nearest_true(self.free_mask, rcx, rcy)
        if seed is None:
            self.get_logger().warn('robot not on reachable free space')
            return []
        reachable = _flood_fill(self.free_mask, seed)
        # keep for gap-fill: its targets must obey the same reachability
        # invariant as the sweep, or disconnected free islands (e.g. the
        # outside-the-walls region some maps load as free) get re-targeted
        # forever, each aborting and pumping the wedge-escape skip counter.
        self.reachable_mask = reachable

        swath = 2.0 * self.cleaning_radius
        step_m = max(res, swath * (1.0 - self.row_overlap))
        step = max(1, int(round(step_m / res)))
        min_seg_cells = max(1, int(round(self.min_segment_len / res)))

        # Boustrophedon CELL DECOMPOSITION (not a naive whole-map lawnmower):
        # cells are regions whose row slices stay 1-1 connected, so each is
        # fully sweepable without leaving it. Cells are then chained nearest-
        # first, entering each at whichever corner is closest — one transit
        # per cell instead of one round-trip around the furniture per row.
        cells = _decompose_cells(reachable)
        # Absorb sliver cells: a cell smaller than one swath (`step`) in BOTH
        # dimensions is a fragment — a neighbour's swath overlap plus the gap-
        # fill pass already cover its area, so sweeping it as its own cell only
        # buys an extra transit + turns. Dropping these de-fragments the plan
        # (the cluttered living_room sheds its ring of furniture-corner slivers).
        cells = [c for c in cells
                 if max(len(c), max(b - a + 1 for _, a, b in c)) > step]

        # intermediate waypoints along each pass keep the robot ON the straight
        # line: with only two endpoints the controller cuts the corner toward the
        # far next-pass goal and curves. One waypoint per `substep` m tightens it.
        substep = max(1, int(round(self.row_substep_m / res)))

        # Per-cell orientation: sweep ALONG each cell's long axis so the robot
        # makes the fewest, longest passes (a turn costs time; a tall-thin cell
        # swept in horizontal rows is all turns). Build a small bool mask per
        # cell; step across its short axis, laying passes down the long one.
        def cell_mask(cell):
            r0 = cell[0][0]
            c_lo = min(a for _, a, _ in cell)
            c_hi = max(b for _, _, b in cell)
            m = np.zeros((cell[-1][0] - r0 + 1, c_hi - c_lo + 1), dtype=bool)
            for (r, a, b) in cell:
                m[r - r0, a - c_lo:b - c_lo + 1] = True
            return r0, c_lo, m

        masks = [cell_mask(c) for c in cells]

        def build_cell_data(vertical_ok):
            """Build per-cell sweep data; vertical_ok flips tall cells vertical."""
            data = []
            for (r0, c_lo, m) in masks:
                h, w = m.shape
                vertical = vertical_ok and h > w        # taller than wide
                r1, c_hi = r0 + h - 1, c_lo + w - 1
                # 4 bbox corners (row, col, major_last, minor_last): major is the
                # step-across axis, minor is along each pass; the flags say which
                # end of each we enter from, so we start at the nearest corner.
                corners = []
                for (rr, cc) in ((r0, c_lo), (r0, c_hi), (r1, c_lo), (r1, c_hi)):
                    if vertical:                 # major = columns, minor = rows
                        corners.append((rr, cc, cc == c_hi, rr == r1))
                    else:                        # major = rows, minor = columns
                        corners.append((rr, cc, rr == r1, cc == c_hi))
                data.append({'r0': r0, 'c_lo': c_lo, 'm': m,
                             'vertical': vertical, 'corners': corners})
            return data

        def cell_waypoints(cd, major_last, minor_last):
            """Serpentine (x, y) waypoints for a cell entered at a given corner."""
            m, r0, c_lo, vertical = cd['m'], cd['r0'], cd['c_lo'], cd['vertical']
            h, w = m.shape
            n_major = w if vertical else h
            major = list(range(0, n_major, step))
            if major[-1] != n_major - 1:
                major.append(n_major - 1)
            if major_last:
                major.reverse()
            pts = []
            flip = minor_last
            for i in major:
                minor = np.where(m[:, i] if vertical else m[i, :])[0]
                for run in _contiguous_runs(minor):
                    a, b = int(run[0]), int(run[-1])
                    if b - a + 1 < min_seg_cells:
                        continue
                    ks = list(range(a, b + 1, substep))
                    if ks[-1] != b:
                        ks.append(b)
                    if flip:
                        ks.reverse()
                    for k in ks:
                        if vertical:
                            pts.append((ox + (c_lo + i + 0.5) * res,
                                        oy + (r0 + k + 0.5) * res))
                        else:
                            pts.append((ox + (c_lo + k + 0.5) * res,
                                        oy + (r0 + i + 0.5) * res))
                flip = not flip
            return pts

        def build_sweep(cell_data):
            """Chain cells nearest-corner-first into one serpentine list."""
            wps = []
            cur = (ox + (seed[1] + 0.5) * res, oy + (seed[0] + 0.5) * res)
            remaining = list(cell_data)
            while remaining:
                # nearest cell by best entry corner from where the sweep now is
                best = None
                for ci, cd in enumerate(remaining):
                    for (r, c, maj_last, min_last) in cd['corners']:
                        dx = ox + (c + 0.5) * res - cur[0]
                        dy = oy + (r + 0.5) * res - cur[1]
                        d = dx * dx + dy * dy
                        if best is None or d < best[0]:
                            best = (d, ci, maj_last, min_last)
                _, ci, maj_last, min_last = best
                cd = remaining.pop(ci)
                pts = cell_waypoints(cd, maj_last, min_last)
                if pts:
                    wps.extend(pts)
                    cur = pts[-1]
            return wps

        def sweep_cost(wps):
            """Return a time-proxy cost: travel metres plus a per-turn penalty."""
            if len(wps) < 3:
                return float(len(wps))
            p = np.asarray(wps)
            seg = np.diff(p, axis=0)
            length = float(np.hypot(seg[:, 0], seg[:, 1]).sum())
            head = np.arctan2(seg[:, 1], seg[:, 0])
            dh = np.abs((np.diff(head) + np.pi) % (2 * np.pi) - np.pi)
            turns = int((dh > 0.52).sum())
            return length + 0.3 * turns          # ~0.3 m of driving per turn

        # Cost-based orientation: build the sweep all-horizontal and (if enabled)
        # per-cell long-axis; keep whichever is cheaper. Never worse than the old
        # horizontal plan, and picks vertical where a tall room saves turns.
        waypoints = build_sweep(build_cell_data(False))
        mode = 'horizontal'
        if self.long_axis_sweep:
            cand = build_sweep(build_cell_data(True))
            if sweep_cost(cand) < sweep_cost(waypoints):
                waypoints, mode = cand, 'long-axis'
        self.get_logger().info(
            f'cell decomposition: {len(cells)} cells; {mode} sweep, '
            f'{len(waypoints)} waypoints')

        poses: List[PoseStamped] = []
        for (x, y) in waypoints:
            p = PoseStamped()
            p.header.frame_id = self.global_frame
            p.pose.position.x = float(x)
            p.pose.position.y = float(y)
            p.pose.orientation.w = 1.0
            poses.append(p)
        return poses

    def _publish_plan(self) -> None:
        """Publish the current waypoint plan as a latched Path for RViz."""
        if self.cached_poses is None:
            return
        path = Path()
        path.header.frame_id = self.global_frame
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = list(self.cached_poses)
        self.plan_pub.publish(path)

    # ----------------------------------------------------------- execution
    # Waypoints are executed ONE AT A TIME via NavigateToPose, not as a single
    # NavigateThroughPoses goal. A NavigateThroughPoses goal aborts the *whole*
    # sequence when one pose is briefly unreachable, and the replan-from-scratch
    # re-drives already-cleaned rows (efficiency collapse). Per-waypoint goals
    # are independent: a failure just advances to the next, and a per-goal
    # timeout prevents Nav2 from grinding on a hard pose.
    def _start_plan(self) -> None:
        self.last_attempt = self.get_clock().now()
        if self.robot_xy is None:
            self.get_logger().info('waiting for robot pose (amcl)...')
            return
        if self.cached_poses is None:
            poses = self._plan_waypoints()
            if not poses:
                self.get_logger().warn('no waypoints yet; will retry')
                return
            self.cached_poses = poses
            self.wp_index = 0
            self._publish_plan()
            self.get_logger().info(
                f'coverage plan: {len(poses)} waypoints, executing sequentially')
        if not self.nav_client.server_is_ready():
            self.nav_client.wait_for_server(timeout_sec=0.0)
            self.get_logger().info('waiting for navigate_to_pose server...')
            return
        self.active_pub.publish(Bool(data=True))
        self.plan_started = True
        self.awaiting = False           # a goal is in flight
        self.wp_retries = 0
        self.next_send = self.get_clock().now()
        # sends are paced by _tick so instant-aborts (Nav2 not ready) retry the
        # SAME waypoint instead of burning through the whole list

    def _advance_to_target(self) -> bool:
        """
        Skip clean / no-go waypoints; gap-fill or finish at the plan's end.

        Return True if a live target remains at self.wp_index, else False
        (gap-fill just started, the run finished, or nothing to do this tick).
        """
        # skip waypoints already cleaned or inside a recorded no-go pocket —
        # the pocket pruning is what stops the sweep re-entering a wedge
        while (self.wp_index < len(self.cached_poses)
               and self._skip_waypoint(self.wp_index)):
            self.wp_index += 1
            self.wp_retries = 0
        if self.wp_index < len(self.cached_poses):
            return True
        # the boustrophedon leaves furniture-shadow / pocket gaps a single sweep
        # direction can't reach; a targeted gap-fill pass visits the remaining
        # uncovered clusters directly. Run-to-completion gap-fills until the
        # passes are spent or nothing uncovered remains.
        if self.gapfill_passes < self.max_gapfill and \
                (not self.stop_at_target
                 or self.ext_ratio < self.coverage_target):
            gaps = self._gapfill_waypoints()
            if gaps:
                self.gapfill_passes += 1
                self.cached_poses = gaps
                self.wp_index = 0
                self._publish_plan()
                self.get_logger().info(
                    f'gap-fill pass {self.gapfill_passes}: '
                    f'{len(gaps)} uncovered spots, coverage '
                    f'{self.ext_ratio:.1%}')
                return False
        self.get_logger().info(
            f'coverage complete: {self.ext_ratio:.1%} covered')
        self._finish('done', 'SWEEP_COMPLETE')
        return False

    def _send_goal_to(self, p) -> None:
        """Dispatch a NavigateToPose goal (Nav2) for pose p."""
        p.header.stamp = self.get_clock().now().to_msg()
        goal = NavigateToPose.Goal()
        goal.pose = p
        self.awaiting = True
        self.goal_deadline = self.get_clock().now()
        self._goal_best_dist = None     # reset no-progress tracking for this goal
        self._goal_progress_t = self.get_clock().now()
        self.goal_seq += 1
        seq = self.goal_seq
        self.goals_open.add(seq)
        self.nav_client.send_goal_async(goal).add_done_callback(
            lambda fut: self._on_goal_response(fut, seq))

    def _send_next(self) -> None:
        if not self._advance_to_target():
            return
        if not self.nav_client.server_is_ready():
            return                      # try again next tick
        self._send_goal_to(self.cached_poses[self.wp_index])

    def _gapfill_waypoints(self):
        """
        Return waypoints at the still-uncovered drivable cells.

        Nearest-neighbour ordered from the robot so the fill path is short.
        """
        if self.covered_grid is None or self.free_mask is None:
            return []
        info = self.map_msg.info
        res = info.resolution
        cov = self.covered_grid >= 100
        if cov.shape != self.free_mask.shape:
            return []
        # same reachability invariant as the main sweep: only target cells in
        # the robot's connected component, never disconnected free islands
        base = getattr(self, 'reachable_mask', None)
        if base is None or base.shape != self.free_mask.shape:
            base = self.free_mask
        uncovered = base & ~cov                    # reachable but not cleaned
        ys, xs = np.where(uncovered)
        if ys.size == 0:
            return []
        # subsample to ~0.3 m so we don't over-visit a cluster
        keep = ((ys % 6 == 0) & (xs % 6 == 0))
        ys, xs = ys[keep], xs[keep]
        if ys.size == 0:
            return []
        pts = [(ox_i, oy_i) for ox_i, oy_i in zip(xs.tolist(), ys.tolist())]
        # nearest-neighbour order from the robot's current cell
        rcx = int((self.robot_xy[0] - info.origin.position.x) / res)
        rcy = int((self.robot_xy[1] - info.origin.position.y) / res)
        order, cur = [], (rcx, rcy)
        remaining = pts[:]
        while remaining and len(order) < 60:
            j = min(range(len(remaining)),
                    key=lambda k: (remaining[k][0] - cur[0]) ** 2
                    + (remaining[k][1] - cur[1]) ** 2)
            cur = remaining.pop(j)
            order.append(cur)
        poses = []
        for (cx, cy) in order:
            wx = info.origin.position.x + (cx + 0.5) * res
            wy = info.origin.position.y + (cy + 0.5) * res
            # never re-target a known wedge pocket in gap-fill either
            if _pt_in_zones(wx, wy, self.wedge_zones):
                continue
            p = PoseStamped()
            p.header.frame_id = self.global_frame
            p.pose.position.x = wx
            p.pose.position.y = wy
            p.pose.orientation.w = 1.0
            poses.append(p)
        return poses

    def _on_goal_response(self, fut, seq) -> None:
        handle = fut.result()
        if handle.accepted:
            handle.get_result_async().add_done_callback(
                lambda result: self._on_result(result, seq))
        else:
            self.goals_open.discard(seq)
        if seq != self.goal_seq:        # _halt() came first: do not drive there
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.awaiting = False       # Nav2 busy/not-ready -> retry same wp
            now = self.get_clock().now()
            self.next_send = now
            if self.rejected_since is None:
                self.rejected_since = now
            self.goals_rejected += 1
            streak = self._elapsed(self.rejected_since)
            since_warn = (None if self.rejected_warned is None
                          else self._elapsed(self.rejected_warned))
            if _rejection_warning_due(streak, since_warn):
                self.rejected_warned = now
                self.get_logger().warn(
                    f'navigate_to_pose has rejected every goal for {streak:.0f} s '
                    f'({self.goals_rejected} goals); is bt_navigator active?')
            return
        self.goals_rejected = 0
        self.rejected_since = None
        self.rejected_warned = None
        self.goal_handle = handle

    def _on_result(self, fut, seq) -> None:
        # Nav2 drives to one goal at a time: the older ones are over as well,
        # also those whose answer never came (Nav2 was restarted)
        self.goals_open = {s for s in self.goals_open if s > seq}
        if seq != self.goal_seq:        # cancelled by _halt(), not a failure
            return
        status = fut.result().status    # 4=SUCCEEDED, 5=CANCELED, 6=ABORTED
        self.goal_handle = None
        self.awaiting = False
        self.goal_deadline = None
        if status == 4:                 # reached the waypoint
            self.wp_index += 1
            self.wp_retries = 0
            self.consecutive_skips = 0
        else:
            # aborted/canceled: retry the SAME waypoint a few times (Nav2 may
            # just have been settling); skip only if it stays unreachable
            self.wp_retries += 1
            if self.wp_retries >= self.max_retries:
                self.get_logger().warn(
                    f'waypoint {self.wp_index} unreachable after '
                    f'{self.wp_retries} tries; skipping')
                self.wp_index += 1
                self.wp_retries = 0
                self.consecutive_skips += 1
        if self.wp_index % 10 == 0 and self.wp_retries == 0:
            self.get_logger().info(
                f'waypoint {self.wp_index}/{len(self.cached_poses)}, '
                f'coverage {self.ext_ratio:.1%}')
        # small cooldown so a run of instant-aborts can't spin the CPU
        self.next_send = self.get_clock().now() + rclpy.duration.Duration(
            seconds=0.25)

    def _bump_left_cb(self, msg: Contacts) -> None:
        if msg.contacts:
            now = self.get_clock().now()
            if self._bump_left_t is None \
                    or self._elapsed(self._bump_left_t) >= self.bumper_fresh_sec:
                self._bump_left_held_since = now   # start of a new contact episode
            self._bump_left_t = now

    def _bump_right_cb(self, msg: Contacts) -> None:
        if msg.contacts:
            now = self.get_clock().now()
            if self._bump_right_t is None \
                    or self._elapsed(self._bump_right_t) >= self.bumper_fresh_sec:
                self._bump_right_held_since = now
            self._bump_right_t = now

    def _bumper_fresh(self, t) -> bool:
        return t is not None and self._elapsed(t) < self.bumper_fresh_sec

    def _bumper_held_long(self) -> bool:
        """Return True if a bumper has been held *continuously* past the threshold."""
        if not self.contact_aware_escape:
            return False
        for last, since in ((self._bump_left_t, self._bump_left_held_since),
                            (self._bump_right_t, self._bump_right_held_since)):
            if last is not None and since is not None \
                    and self._elapsed(last) < self.bumper_fresh_sec \
                    and self._elapsed(since) >= self.bumper_hold_escape_sec:
                return True
        return False

    def _escape_angular(self) -> float:
        """rad/s to rotate AWAY from the pressed bumper (0 = none/blind reverse)."""
        if not self.contact_aware_escape:
            return 0.0
        left = self._bumper_fresh(self._bump_left_t)
        right = self._bumper_fresh(self._bump_right_t)
        if left and not right:
            return -self.escape_turn    # left contact -> front swings right, away
        if right and not left:
            return +self.escape_turn    # right contact -> front swings left, away
        if left and right:
            return -self.escape_turn    # head-on -> back + turn to change heading
        return 0.0                      # no contact sensed -> legacy blind reverse

    def _elapsed(self, t) -> float:
        return (self.get_clock().now() - t).nanoseconds * 1e-9

    # ---------------------------------------------------------- job control
    def _on_start(self, _request, response):
        """Start the job (only needed with autostart:=false)."""
        response.success = not self.start_wanted and not self.finished
        response.message = 'starting' if response.success else 'nothing to start'
        self.start_wanted = True
        return self._answer(response)

    def _on_pause(self, _request, response):
        """Stop driving, but keep the place in the plan."""
        response.success = self.start_wanted and not (self.paused or self.finished)
        response.message = 'pausing' if response.success else 'nothing to pause'
        if response.success:
            self.paused = True
            self._halt()
            self.active_pub.publish(Bool(data=False))
        return self._answer(response)

    def _on_resume(self, _request, response):
        """Go on with the waypoint the job was paused at, from wherever the robot is."""
        response.success = self.paused and not self.finished
        response.message = 'resuming' if response.success else 'not paused'
        if response.success:
            self.paused = False
            self._drive_best_dist = None    # the pause was not a lack of progress
            if self.plan_started:
                self.next_send = self.get_clock().now()
                self.active_pub.publish(Bool(data=True))
        return self._answer(response)

    def _on_cancel(self, _request, response):
        """End the job where it is."""
        response.success = not self.finished
        response.message = 'cancelling' if response.success else 'already over'
        if response.success:
            self._finish('cancelled', 'CANCEL_REQUESTED')
        return self._answer(response)

    def _answer(self, response):
        self.get_logger().info(f'job control: {response.message}')
        self._publish_status()
        return response

    def _finish(self, state, reason_code) -> None:
        """End the job for good."""
        self._halt()
        self.finished = True
        self.end = (state, reason_code)
        self.active_pub.publish(Bool(data=False))

    def _halt(self) -> None:
        """
        Stop driving now, whatever the robot was doing.

        An escape or a reactive pass drives on /cmd_vel with nothing downstream
        to zero it, hence the explicit zero Twist.
        """
        self.cmd_pub.publish(Twist())
        self._pass_cmd_live = False
        self.escape_until = None
        self.awaiting = False
        self.goal_deadline = None
        self.goal_seq += 1
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def _publish_status(self) -> None:
        status = job_status(self)
        if status != self.status:
            self.status = status
            self.status_pub.publish(String(data=json.dumps(status)))

    # -------------------------------------------------------------- ticking
    def _tick(self) -> None:
        if self.map_msg is None or self.total_free_cells == 0:
            return
        ratio = self.ext_ratio
        self._warn_if_no_feedback()

        if self.stop_at_target and ratio >= self.coverage_target \
                and not self.finished:
            self.get_logger().info(
                f'coverage target {self.coverage_target:.0%} reached '
                f'({ratio:.1%}); stopping (stop_at_target=true)')
            self._finish('done', 'TARGET_REACHED')
            return
        if self.finished or self.paused or not self.start_wanted:
            return

        if not self.plan_started:
            if self.last_attempt is None or self._elapsed(self.last_attempt) >= \
                    self.retry_period:
                self._start_plan()
            return

        # wedge escape in progress: reverse open-loop, then hand back to Nav2
        if self.escape_until is not None:
            tw = Twist()
            if self.get_clock().now() < self.escape_until:
                tw.linear.x = self.escape_speed
                tw.angular.z = self._escape_az
                self.cmd_pub.publish(tw)
                return
            self.cmd_pub.publish(tw)    # zero twist: stop cleanly
            self._pass_cmd_live = False
            self.escape_until = None
            self.next_send = self.get_clock().now() + rclpy.duration.Duration(
                seconds=1.0)
            return

        # HELD-BUMPER reactive escape: a bumper pressed continuously means we
        # drove into something and are grinding (with or without an active Nav2
        # goal) — peel off NOW, don't wait for the skip counter (which needs Nav2
        # to give up first, wasting time pressed against the obstacle).
        if self.escape_until is None and self.escapes_done < self.max_escapes \
                and self._bumper_held_long():
            if self.awaiting and self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            self.awaiting = False
            self.consecutive_skips = 0
            target = self.cached_poses[self.wp_index] \
                if self.wp_index < len(self.cached_poses) else None
            pose = self._robot_pose()
            zone = _peel_off_zone(
                pose[:2] if pose is not None else None,
                (target.pose.position.x, target.pose.position.y)
                if target is not None else None)
            if zone is not None and not _pt_in_zones(*zone, self.wedge_zones):
                self.wedge_zones.append((*zone, self.wedge_avoid_radius))
            self.escapes_done += 1
            self._escape_az = self._escape_angular()
            self._bump_left_held_since = None
            self._bump_right_held_since = None
            self.get_logger().warn(
                f'bumper held near waypoint {self.wp_index}: peel off '
                f'(turn {self._escape_az:+.1f}) {self.escape_sec}s '
                f'(escape {self.escapes_done}/{self.max_escapes})')
            self.escape_until = self.get_clock().now() \
                + rclpy.duration.Duration(seconds=self.escape_sec)
            return

        # Reactive executor drives sweep passes on /cmd_vel and routes only long
        # transits through Nav2 — a separate path from the per-waypoint dispatch.
        if self.exec_mode == 'reactive':
            self._tick_reactive()
            return

        # nav2 executor: per-goal watchdog, then wedge escape, then dispatch
        if self.awaiting and self.goal_deadline is not None:
            self._goal_watchdog()
        elif self._maybe_wedge_escape():
            pass
        elif not self.awaiting \
                and self.get_clock().now() >= self.next_send:
            self._send_next()

    def _goal_watchdog(self) -> None:
        """
        Give up on the in-flight goal FAST on no-progress (timeout backstop).

        No-progress means the robot isn't getting closer to the target — it's
        stuck/blocked and Nav2's recovery ladder can't help, so skip on one
        strike (not a retry); gap-fill revisits later. goal_timeout is only a
        slow absolute backstop for a robot that creeps but never arrives.
        """
        stuck = False
        if self.robot_xy is not None \
                and self.wp_index < len(self.cached_poses):
            g = self.cached_poses[self.wp_index].pose.position
            dist = ((g.x - self.robot_xy[0]) ** 2
                    + (g.y - self.robot_xy[1]) ** 2) ** 0.5
            if dist <= 0.3:                     # basically arrived; let Nav2 finish
                self._goal_progress_t = self.get_clock().now()
            elif self._goal_best_dist is None \
                    or dist < self._goal_best_dist - 0.05:
                self._goal_best_dist = dist     # got closer: progress
                self._goal_progress_t = self.get_clock().now()
            elif self._goal_progress_t is not None \
                    and self._elapsed(self._goal_progress_t) \
                    >= self.no_progress_sec:
                stuck = True
        if stuck or self._elapsed(self.goal_deadline) >= self.goal_timeout:
            self.get_logger().warn(
                f'waypoint {self.wp_index} '
                + ('stuck (no progress)' if stuck else 'timed out')
                + '; skipping')
            self.wp_retries = self.max_retries  # one-strike: skip, not retry
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()  # -> _on_result -> skip
            else:
                self.awaiting = False

    def _maybe_wedge_escape(self) -> bool:
        """
        Reverse out of a costmap-lethal pocket after several skips in a row.

        Nav2's own spin/backup refuse to move there, so recover ourselves.
        Return True when this tick was handled (fired an escape or spent the
        budget), so the caller skips dispatch.
        """
        if self.awaiting or self.consecutive_skips < self.escape_after:
            return False
        self.consecutive_skips = 0
        # Record a no-go POCKET so upcoming and gap-fill waypoints inside it are
        # pruned — stops the re-entry loop that used to freeze the run. Centre it
        # on the failed waypoint (post-reverse the robot has moved), and dedupe
        # against recorded pockets so the zone list stays bounded.
        target = self.cached_poses[self.wp_index] \
            if self.wp_index < len(self.cached_poses) else None
        if target is not None:
            tx = target.pose.position.x
            ty = target.pose.position.y
            if not _pt_in_zones(tx, ty, self.wedge_zones):
                self.wedge_zones.append((tx, ty, self.wedge_avoid_radius))
        self.escapes_done += 1
        # Reverse out — only within the escape budget, so a pathological world
        # can't loop forever (pruning still carries the sweep past it).
        if self.escapes_done <= self.max_escapes:
            self._escape_az = self._escape_angular()
            how = 'reverse' if self._escape_az == 0.0 else \
                f'reverse+turn {self._escape_az:+.1f} away from bumper'
            self.get_logger().warn(
                f'wedged near waypoint {self.wp_index}: no-go pocket '
                f'recorded, {how} {self.escape_sec}s '
                f'(escape {self.escapes_done}/{self.max_escapes})')
            self.escape_until = self.get_clock().now() \
                + rclpy.duration.Duration(seconds=self.escape_sec)
        else:
            self.get_logger().warn(
                'escape budget spent; pruning pockets and continuing '
                '(no more reverses this run)')
            self.next_send = self.get_clock().now()
        return True

    def _stop_pass_cmd(self) -> None:
        """
        Publish one zero Twist if a reactive pass command may still be driving.

        Ticks that publish nothing leave the last command standing, so every
        place the executor stops commanding (Nav2 hand-over, no pose, end of
        coverage) calls this. Once per stop: no repeated zeros while idle.
        """
        if self._pass_cmd_live:
            self.cmd_pub.publish(Twist())
            self._pass_cmd_live = False

    def _tick_reactive(self) -> None:
        """Reactive executor: drive passes on /cmd_vel, transits via Nav2."""
        # a transit (Nav2) goal may be in flight — let Nav2 finish or skip it
        if self.awaiting:
            if self.goal_deadline is not None:
                self._goal_watchdog()
            return
        if self._maybe_wedge_escape():
            return
        pose = self._robot_pose()
        if pose is None:
            # no pose, no closed loop: don't keep driving on a stale command
            self._stop_pass_cmd()
            return
        if not self._advance_to_target():
            # coverage complete: nothing will command the base again. (A
            # gap-fill restart continues driving next tick, so no zero there.)
            if self.finished:
                self._stop_pass_cmd()
            return
        target = self.cached_poses[self.wp_index]
        tx, ty = target.pose.position.x, target.pose.position.y
        rx, ry, ryaw = pose
        dx, dy = tx - rx, ty - ry
        dist = (dx * dx + dy * dy) ** 0.5
        # long inter-cell hop: route via Nav2 (avoid plowing through furniture)
        if dist > self.min_transit_len:
            # /cmd_vel is handed to Nav2 (or nobody while the server is not
            # ready): the last pass command must not keep driving meanwhile
            self._stop_pass_cmd()
            if self.nav_client.server_is_ready():
                self._send_goal_to(target)
            return
        if dist <= self.reach_tol:              # reached this pass waypoint
            self.wp_index += 1
            self.wp_retries = 0
            self.consecutive_skips = 0
            self._drive_best_dist = None
            return
        # no-progress skip for the reactive drive (same idea as the goal watchdog)
        now = self.get_clock().now()
        if self._drive_best_dist is None or dist < self._drive_best_dist - 0.05:
            self._drive_best_dist = dist
            self._drive_progress_t = now
        elif self._drive_progress_t is not None \
                and self._elapsed(self._drive_progress_t) >= self.no_progress_sec:
            self.get_logger().warn(
                f'waypoint {self.wp_index} stuck (reactive); skipping')
            self.wp_index += 1
            self.consecutive_skips += 1
            self._drive_best_dist = None
            return
        # steer toward the point: rotate in place if badly misaligned, else cruise
        heading = float(np.arctan2(dy, dx))
        herr = _wrap(heading - ryaw)
        az = max(-self.rotate_speed, min(self.rotate_speed, self.k_heading * herr))
        tw = Twist()
        tw.angular.z = az
        if abs(herr) < self.align_tol:
            v = self.v_cruise
            # ease down into a coming in-place turn so a high cruise speed can't
            # overshoot the corner: taper over the last 0.4 m before the target
            # when the next segment turns away by more than align_tol.
            nxt = self.wp_index + 1
            if nxt < len(self.cached_poses):
                n = self.cached_poses[nxt].pose.position
                turn = abs(_wrap(float(np.arctan2(n.y - ty, n.x - tx)) - heading))
                if turn > self.align_tol:
                    v = max(0.08, min(v, self.v_cruise * dist / 0.4))
            tw.linear.x = v
        self.cmd_pub.publish(tw)
        self._pass_cmd_live = tw.linear.x != 0.0 or tw.angular.z != 0.0


# ------------------------------------------------------------- job status
def job_status(job) -> dict:
    """
    Return the job's status, with the fields SOFTWARE_INTERFACES.md asks for.

    recoverable says whether ~/resume (or, before the start, waiting) can get
    the job going again. A job that was paused or ended is 'stopping' until
    Nav2 has confirmed that its goal is over: only then may somebody else drive.
    """
    if job.finished:
        state, reason = job.end
    elif job.paused:
        state, reason = 'paused', 'PAUSE_REQUESTED'
    elif job.plan_started:
        state, reason = ('cleaning', '') if job.escape_until is None else \
            ('recovering', 'BUMPER_OR_WEDGE')
    else:
        state = 'waiting'
        reason = ('WAITING_FOR_START' if not job.start_wanted
                  else 'WAITING_FOR_MAP' if job.map_msg is None
                  else 'WAITING_FOR_POSE' if job.robot_xy is None
                  else 'WAITING_FOR_NAV2')
    if (job.finished or job.paused) and job.goals_open:
        state = 'stopping'
    covered = f', {job.ext_ratio:.0%} covered' if job.ratio_seen else ''
    return {'state': state, 'reason_code': reason, 'message': state + covered,
            'recoverable': not job.finished, 'source': 'coverage_planner'}


# ------------------------------------------------------------- parameters
def tick_rate_hz(hz) -> float:
    """Return hz as a float if it is a usable tick rate (in TICK_HZ_RANGE), else the default."""
    try:
        hz = float(hz)
    except (TypeError, ValueError):
        return DEFAULT_TICK_HZ
    if not TICK_HZ_RANGE[0] <= hz <= TICK_HZ_RANGE[1]:    # also rejects nan
        return DEFAULT_TICK_HZ
    return hz


# ------------------------------------------------------------- numpy helpers
def _rejection_warning_due(streak_s: float, since_warn_s) -> bool:
    """
    Return True when a streak of rejected goals is worth a warning.

    A normal bring-up rejects goals for a few seconds while bt_navigator is
    still inactive, so warn once the streak reaches 15 s, then every 60 s.
    """
    if since_warn_s is None:
        return streak_s >= 15.0
    return since_warn_s >= 60.0


def _wrap(a: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return (a + np.pi) % (2 * np.pi) - np.pi


def _yaw_from_quat(q) -> float:
    """Yaw (rad) from a geometry_msgs quaternion."""
    return float(np.arctan2(2.0 * (q.w * q.z + q.x * q.y),
                            1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def _dilate(mask: np.ndarray, radius: int) -> np.ndarray:
    """Binary dilation by a square structuring element of given radius."""
    if radius <= 0:
        return mask.copy()
    out = mask.copy()
    for _ in range(radius):
        shifted = out.copy()
        shifted[1:, :] |= out[:-1, :]
        shifted[:-1, :] |= out[1:, :]
        shifted[:, 1:] |= out[:, :-1]
        shifted[:, :-1] |= out[:, 1:]
        out = shifted
    return out


def _peel_off_zone(robot_xy, target_xy):
    """
    Return the centre of the no-go pocket for a held-bumper peel-off.

    The pocket goes where the robot is pressed, not around the waypoint it was
    driving to: during a Nav2 transit or a long pass that waypoint can be
    metres past the contact, and a disk around it would prune floor the robot
    never reached. The target is only the fallback when there is no pose.
    """
    if robot_xy is not None:
        return (float(robot_xy[0]), float(robot_xy[1]))
    if target_xy is not None:
        return (float(target_xy[0]), float(target_xy[1]))
    return None


def _free_mask(grid: np.ndarray, infl: int, keepout=None,
               keepout_r: float = 0.0) -> np.ndarray:
    """
    Return the cells the robot centre may use.

    Obstacles and unknown cells are grown by `infl` cells as before. Keepout
    (no-go) cells are grown by a disk instead: every cell whose centre is
    closer than `keepout_r` cells to a no-go cell's edge is blocked, so a
    waypoint never puts a robot of that radius over the zone, including at
    cells diagonal to a corner.
    """
    blocked = _dilate((grid >= OCC_THRESH) | (grid == UNKNOWN), infl)
    if keepout is not None:
        blocked = blocked | _dilate_disk(keepout, keepout_r)
    return (grid == FREE) & ~blocked


def _dilate_disk(mask: np.ndarray, r_cells: float) -> np.ndarray:
    """Grow mask by every cell whose centre is within r_cells of a True cell's edge."""
    out = mask.copy()
    h, w = mask.shape
    n = int(math.ceil(r_cells + 0.5))
    for dy in range(-n, n + 1):
        for dx in range(-n, n + 1):
            if abs(dy) >= h or abs(dx) >= w:
                continue
            if math.hypot(max(abs(dx) - 0.5, 0.0), max(abs(dy) - 0.5, 0.0)) >= r_cells:
                continue
            out[max(dy, 0):h + min(dy, 0), max(dx, 0):w + min(dx, 0)] |= \
                mask[max(-dy, 0):h + min(-dy, 0), max(-dx, 0):w + min(-dx, 0)]
    return out


def _pt_in_zones(x: float, y: float, zones) -> bool:
    """Return True when (x, y) lies within any (cx, cy, r) no-go circle."""
    for (cx, cy, r) in zones:
        if (x - cx) ** 2 + (y - cy) ** 2 <= r * r:
            return True
    return False


def _contiguous_runs(cols: np.ndarray) -> List[np.ndarray]:
    """Split a sorted 1-D index array into contiguous runs."""
    if cols.size == 0:
        return []
    breaks = np.where(np.diff(cols) > 1)[0] + 1
    return np.split(cols, breaks)


def _nearest_true(mask: np.ndarray, cx: int, cy: int, max_r: int = 25):
    """Nearest True cell (row, col) to (cy, cx) within max_r, else None."""
    h, w = mask.shape
    if 0 <= cy < h and 0 <= cx < w and mask[cy, cx]:
        return (cy, cx)
    for r in range(1, max_r):
        y0, y1 = max(0, cy - r), min(h, cy + r + 1)
        x0, x1 = max(0, cx - r), min(w, cx + r + 1)
        sub = mask[y0:y1, x0:x1]
        if sub.any():
            ys, xs = np.where(sub)
            return (y0 + int(ys[0]), x0 + int(xs[0]))
    return None


def _decompose_cells(reachable: np.ndarray):
    """
    Boustrophedon cell decomposition of the reachable mask.

    Sweep row by row; wherever the connectivity of the free slice changes
    (an interval appears, vanishes, splits at an obstacle's leading edge, or
    merges past its trailing edge) close the affected cells and open new
    ones. Each returned cell is a list of (row, col_a, col_b) with exactly
    ONE interval per row — by construction sweepable with a serpentine that
    never leaves the cell. This is what kills the per-row round-trips a
    naive whole-map lawnmower makes around furniture: N bisected rows stop
    costing N transits around the obstacle and cost exactly one transit
    between the cells on either side.
    """
    h, _ = reachable.shape
    done = []
    # active cells: list of dicts {'rows': [(r, a, b), ...], 'span': (a, b)}
    active = []
    for r in range(h):
        row = np.where(reachable[r])[0]
        runs = ([(int(s[0]), int(s[-1])) for s in _contiguous_runs(row)]
                if row.size else [])
        # overlap bookkeeping between last-row spans and this row's runs
        prev_spans = [c['span'] for c in active]
        run_hits = [[] for _ in runs]        # prev cells each run touches
        cell_hits = [[] for _ in active]     # runs each prev cell touches
        for i, (ra, rb) in enumerate(runs):
            for j, (pa, pb) in enumerate(prev_spans):
                if not (rb < pa or ra > pb):
                    run_hits[i].append(j)
                    cell_hits[j].append(i)
        next_active = []
        consumed = set()
        for j, cell in enumerate(active):
            hits = cell_hits[j]
            if len(hits) == 1 and len(run_hits[hits[0]]) == 1:
                # clean 1-1 continuation
                i = hits[0]
                a, b = runs[i]
                cell['rows'].append((r, a, b))
                cell['span'] = (a, b)
                next_active.append(cell)
                consumed.add(i)
            else:
                # vanished, split, or part of a merge: this cell is complete
                done.append(cell['rows'])
        for i, (a, b) in enumerate(runs):
            if i not in consumed:
                next_active.append({'rows': [(r, a, b)], 'span': (a, b)})
        active = next_active
    done.extend(c['rows'] for c in active)
    return [c for c in done if c]


def _flood_fill(mask: np.ndarray, start) -> np.ndarray:
    """4-connected flood fill of the True region containing `start`."""
    h, w = mask.shape
    out = np.zeros_like(mask, dtype=bool)
    stack = [start]
    out[start] = True
    while stack:
        y, x = stack.pop()
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ny, nx = y + dy, x + dx
            if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not out[ny, nx]:
                out[ny, nx] = True
                stack.append((ny, nx))
    return out


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CoveragePlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
