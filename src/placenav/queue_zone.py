"""Queue sections before white stop lines, independent of ROS.

Robots wait in line before the white stop lines. OmniVLA and TEB both steer
around a stopped robot, so in a queue section (placenav.yaml white_line
queue_sections: [start node, stop line node], entered and left by the
stop_line_stop node, which also stops at the white line) the robot instead
drives forward along the recorded node headings and keeps a gap to whatever
is ahead in its own lane; it does not steer around it.

- Heading: forward, turning toward the recorded heading of the current subgoal
  node. The odometry heading of that node comes from the latest heading_align
  image measurement (dpsi = live - node heading), carried to later nodes with
  the recorded heading differences, like heading_align's anchor prediction; it
  expires after `heading_max_distance` metres of travel. No metric position is
  used, so a lateral offset stays. The topomap (node_odometry.json) is only read.
- Gap: free distance from the front bumper to the nearest obstacle in the lane,
  from the monocular C2 depth cloud rescaled per frame so that the fitted floor
  plane lies at the known camera height (the depth model's own scale is not
  reliable).
- Stuck: the rules disqualify a robot that stays still for 90 s. After
  `stuck_time` s without forward motion, the normal navigation (OmniVLA + TEB)
  takes over, so it can go around a pillar; once the subgoal has advanced
  `resume_after_nodes` nodes the queue mode returns (a queue may wait beyond
  the pillar).

Crosswalk sections (placenav.yaml crosswalk_sections: {map: [[a, b], ...]}) use
the same driving without the gap (use_gap: false): from node a to node b the
robot goes straight along the recorded headings instead of following OmniVLA +
TEB. The crosswalk_zone node enters and leaves them by the subgoal number
(section_containing).
"""
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clip(value, limit):
    return max(-limit, min(limit, value))


# ---------------------------------------------------------------- topomap
def load_node_poses(topomap_dir):
    data = json.loads((Path(topomap_dir) / 'node_odometry.json').read_text(encoding='utf-8'))
    return np.array([[n['pose'][k] for k in ('x', 'y', 'yaw')] for n in data['nodes']], dtype=float)


# ---------------------------------------------------------------- crosswalk sections
def parse_sections(sections):
    """[[a, b], ...] node numbers: ordered, disjoint, a < b. Returns a list of (a, b) tuples."""
    parsed, previous = [], 0
    for section in sections or []:
        if (not isinstance(section, (list, tuple)) or len(section) != 2 or
                not all(type(n) is int for n in section)):
            raise ValueError('crosswalk sections must be [start node, end node] pairs of integers: %r' % (section,))
        a, b = section
        if not previous <= a < b:
            raise ValueError('crosswalk sections must be ordered and disjoint with start < end: %r' % (sections,))
        parsed.append((a, b))
        previous = b
    return parsed


def section_containing(sections, subgoal):
    """The section (a, b) the robot is driving through: a < subgoal <= b, i.e. after it reached node a
    and before it reaches node b. None outside every section."""
    if subgoal is None:
        return None
    for a, b in sections:
        if a < subgoal <= b:
            return (a, b)
    return None


# ---------------------------------------------------------------- gap from the depth cloud
@dataclass(frozen=True)
class GapConfig:
    camera_height: float = 0.6075   # m, camera above the floor (base_link z of the camera)
    front_x: float = 0.85           # m, front bumper in base_link
    half_width: float = 0.50        # m, lane half width (robot 0.30 + margin)
    min_height: float = 0.15        # m above the floor
    max_height: float = 1.80
    # m from the bumper. The rescaled floor is flat (+-0.01 m) to about 3 m; beyond that the
    # depth model squeezes far scenery into 3-4 m, where it would look like an obstacle
    # (tsukuba 11/28 and indoor 12/01 bags, results/queue_zone_1202).
    max_range: float = 2.5
    min_points: int = 8             # obstacle points needed (the k-th nearest is the gap)
    floor_min_depression_deg: float = 10.  # floor candidates: rays this far below horizontal
    floor_max_azimuth_deg: float = 40.
    floor_tolerance: float = 0.05   # plane inlier distance / plane offset
    floor_max_tilt_deg: float = 15.  # plane normal vs base_link up
    floor_min_inliers: int = 200
    ransac_iterations: int = 80
    min_scale: float = 0.2
    max_scale: float = 3.0           # observed 0.41-0.80 (live UniK3D reads about 2x too far)


@dataclass
class GapResult:
    gap: float                       # own lane, m from the bumper; inf when clear; nan when unknown
    status: str
    scale: float = float('nan')
    floor_inliers: int = 0
    obstacle_points: int = 0


def _fit_floor(p, rng, cfg, up):
    """RANSAC plane n.p + c = 0 (n toward the camera, c > 0) in the camera frame.

    Only near-horizontal hypotheses (n within floor_max_tilt_deg of `up`) count, so a
    wall filling the view is not taken for the floor.
    """
    min_dot = math.cos(math.radians(cfg.floor_max_tilt_deg))
    best, best_count = None, 0
    n_pts = len(p)
    for _ in range(cfg.ransac_iterations):
        a, b, c3 = p[rng.choice(n_pts, 3, replace=False)]
        n = np.cross(b - a, c3 - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        c = -float(n @ a)
        if c < 0:
            n, c = -n, -c
        if c < 1e-6 or n @ up < min_dot:
            continue
        count = int(np.count_nonzero(np.abs(p @ n + c) < cfg.floor_tolerance * c))
        if count > best_count:
            best, best_count = (n, c), count
    if best is None:
        return None
    n, c = best
    inliers = np.abs(p @ n + c) < cfg.floor_tolerance * c
    # Least-squares refinement on the inliers.
    q = p[inliers]
    centroid = q.mean(axis=0)
    _, _, vt = np.linalg.svd(q - centroid, full_matrices=False)
    n = vt[-1]
    c = -float(n @ centroid)
    if c < 0:
        n, c = -n, -c
    inliers = np.abs(p @ n + c) < cfg.floor_tolerance * c
    return n, c, inliers


def measure_gap(points_cam, rotation, translation, cfg=GapConfig(), rng=None):
    """Lane gap from a camera-frame cloud (N, 3) and the camera pose in base_link (R, t)."""
    rng = rng if rng is not None else np.random.default_rng(0)
    p = np.asarray(points_cam, dtype=float)
    p = p[np.isfinite(p).all(axis=1)]
    rotation = np.asarray(rotation, dtype=float)
    if len(p) < cfg.floor_min_inliers:
        return GapResult(float('nan'), 'FEW_POINTS')
    rays = p / np.linalg.norm(p, axis=1, keepdims=True)
    rays_b = rays @ rotation.T
    candidates = ((rays_b[:, 2] < -math.sin(math.radians(cfg.floor_min_depression_deg))) &
                  (np.abs(np.arctan2(rays_b[:, 1], rays_b[:, 0])) < math.radians(cfg.floor_max_azimuth_deg)))
    if np.count_nonzero(candidates) < cfg.floor_min_inliers:
        return GapResult(float('nan'), 'NO_FLOOR_RAYS')
    fit = _fit_floor(p[candidates], rng, cfg, rotation.T @ np.array([0., 0., 1.]))
    if fit is None:
        return GapResult(float('nan'), 'NO_FLOOR')
    n, c, floor_inliers = fit
    count = int(np.count_nonzero(floor_inliers))
    up_b = rotation @ n
    if count < cfg.floor_min_inliers:
        return GapResult(float('nan'), 'NO_FLOOR', floor_inliers=count)
    if up_b[2] < math.cos(math.radians(cfg.floor_max_tilt_deg)):
        return GapResult(float('nan'), 'FLOOR_TILTED', floor_inliers=count)
    scale = cfg.camera_height / c
    if not cfg.min_scale <= scale <= cfg.max_scale:
        return GapResult(float('nan'), 'SCALE_OUT_OF_RANGE', scale, count)
    height = scale * (p @ n + c)
    base = scale * p @ rotation.T + np.asarray(translation, dtype=float)
    ahead = base[:, 0] - cfg.front_x
    obstacle = ((height >= cfg.min_height) & (height <= cfg.max_height) &
                (np.abs(base[:, 1]) <= cfg.half_width) & (ahead >= -0.1) & (ahead <= cfg.max_range))
    k = int(np.count_nonzero(obstacle))
    if k < cfg.min_points:
        return GapResult(float('inf'), 'CLEAR', scale, count, k)
    gap = float(np.partition(ahead[obstacle], cfg.min_points - 1)[cfg.min_points - 1])
    return GapResult(max(gap, 0.), 'OBSTACLE', scale, count, k)


# ---------------------------------------------------------------- controller
@dataclass(frozen=True)
class QueueConfig:
    max_speed: float = 0.30          # m/s inside a queue section
    min_speed: float = 0.05          # m/s while closing in (reaches stop_gap instead of creeping forever)
    max_angular: float = 0.40        # rad/s
    accel: float = 0.30              # m/s^2 (speed up; slowing down is immediate)
    heading_gain: float = 1.0        # rad/s per rad of heading error
    rotate_in_place_deg: float = 35.  # larger heading error: turn on the spot ...
    rotate_done_deg: float = 15.     # ... until it is below this
    rotate_speed: float = 0.30       # rad/s on the spot
    heading_max_distance: float = 10.  # m travelled before a heading reference expires
    heading_max_nodes: int = 8       # nodes between the reference node and the subgoal
    stop_gap: float = 1.5            # m from the bumper: stop at or below
    resume_gap: float = 2.0          # m: move again after resume_time above it
    resume_time: float = 1.0         # s
    slow_gap: float = 2.5            # m: full speed above, slower below (keep <= GapConfig.max_range)
    gap_timeout: float = 1.0         # s since the image: an older gap counts as unknown (-> stop).
                                     # On the robot the cloud is ~0.3 s old on arrival (12/02).
    stuck_time: float = 75.          # s without forward motion before the normal navigation takes over
                                     # (the rules disqualify a robot still for 90 s)
    resume_after_nodes: int = 1      # subgoal advance after which the queue mode returns (0: not in this section)
    use_gap: bool = True             # false (crosswalks): never stop or slow down for the depth gap

    def __post_init__(self):
        if not 0 < self.stop_gap < self.resume_gap <= self.slow_gap:
            raise ValueError('Queue gaps need 0 < stop_gap < resume_gap <= slow_gap')
        if not 0 <= self.min_speed <= self.max_speed:
            raise ValueError('Queue min_speed must be between 0 and max_speed')
        if not 0 < self.rotate_done_deg <= self.rotate_in_place_deg:
            raise ValueError('Queue rotation needs 0 < rotate_done_deg <= rotate_in_place_deg')
        if self.resume_after_nodes < 0:
            raise ValueError('Queue resume_after_nodes must not be negative')
        if min(self.max_speed, self.max_angular, self.accel, self.gap_timeout, self.stuck_time,
               self.heading_max_distance) <= 0:
            raise ValueError('Queue speeds, distances and timeouts must be positive')


@dataclass
class Command:
    v: float
    w: float
    reason: str


class QueueZoneController:
    """IDLE <-> ACTIVE (the stop_line_stop node's queue mode). Outside ACTIVE, step() returns None.

    node_yaws: recorded heading of every topomap node (node_odometry.json).
    """

    def __init__(self, node_yaws, config=QueueConfig()):
        self.node_yaws = np.asarray(node_yaws, dtype=float)
        self.config = config
        self.subgoal = None
        self.reset()

    def reset(self):
        self.state = 'IDLE'
        self.gap_stopped = True
        self.clear_since = None
        self.last_v = 0.
        self.rotating = False
        self.reference = None         # (topomap -> odom yaw offset, node, odometer, source)
        self.odometer = 0.
        self.last_xy = None
        self.still_since = None       # time since when the robot has not moved forward
        self.yield_from = None        # subgoal when the normal navigation took over
        self.heading_error = float('nan')

    def update_node(self, subgoal):
        """Subgoal node from localization."""
        self.subgoal = int(subgoal)

    def activate(self, speed=0.):
        """Queue mode on. speed: current forward speed, so the robot does not stop at the entry.

        Set the heading reference (set_reference) right after, from a recent measurement.
        """
        self.reset()
        self.state = 'ACTIVE'
        self.gap_stopped = False
        self.last_v = max(0., min(float(speed), self.config.max_speed))

    def deactivate(self):
        self.reset()

    # --- heading reference
    def heading_offset_from(self, robot_yaw, node, node_rel_yaw):
        """topomap -> odom yaw offset when `node` faces robot_yaw + node_rel_yaw in odom.

        Image: node_rel_yaw = -dpsi (dpsi = live - node heading).
        Local pose: node_rel_yaw = the subgoal's relative yaw.
        """
        return wrap(robot_yaw + node_rel_yaw - self.node_yaws[node])

    def reference_valid(self):
        ref, cfg = self.reference, self.config
        return (ref is not None and self.odometer - ref[2] <= cfg.heading_max_distance and
                (self.subgoal is None or abs(self.subgoal - ref[1]) <= cfg.heading_max_nodes))

    def set_reference(self, offset, node, source):
        """Image measurements always replace; others only replace an invalid or non-image one."""
        if source != 'image' and self.reference_valid() and self.reference[3] == 'image':
            return False
        self.reference = (float(offset), int(node), self.odometer, source)
        return True

    def target_yaw(self):
        """Odometry heading of the current subgoal's recorded heading, or None."""
        if not self.reference_valid() or self.subgoal is None:
            return None
        node = min(max(self.subgoal, 0), len(self.node_yaws) - 1)
        return wrap(self.node_yaws[node] + self.reference[0])

    # --- gap
    def gap_cap(self, gap, gap_age, now):
        cfg = self.config
        if not cfg.use_gap:
            return cfg.max_speed, 'FOLLOW'
        if gap is None or gap_age is None or gap_age > cfg.gap_timeout or math.isnan(gap):
            # Stop, but keep the resume state: a short dropout must not restart resume_time,
            # or intermittent dropouts keep the robot waiting forever (12/02 robot test).
            self.last_v = 0.
            return 0., 'GAP_UNKNOWN'
        if gap <= cfg.stop_gap:
            self.gap_stopped, self.clear_since = True, None
            return 0., 'GAP_STOP'
        if self.gap_stopped:
            if gap < cfg.resume_gap:
                self.clear_since = None
                return 0., 'GAP_WAIT'
            if self.clear_since is None:
                self.clear_since = now
            if now - self.clear_since < cfg.resume_time:
                return 0., 'GAP_WAIT'
            self.gap_stopped = False
        if gap >= cfg.slow_gap:
            return cfg.max_speed, 'FOLLOW'
        ratio = (gap - cfg.stop_gap) / (cfg.slow_gap - cfg.stop_gap)
        return max(cfg.min_speed, cfg.max_speed * min(1., ratio)), 'FOLLOW_SLOW'

    def still_for(self, now):
        return 0. if self.still_since is None or now is None else now - self.still_since

    @property
    def yielding(self):
        """The normal navigation drives (after stuck_time) until the subgoal advances."""
        return self.yield_from is not None

    def _update_still(self, now, command):
        if command.v > 0.:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now
        return self.still_since is not None and now - self.still_since >= self.config.stuck_time

    # --- control
    def _turn(self, error, cap, reason):
        """On-the-spot turn with hysteresis; returns a Command or None to drive normally."""
        cfg = self.config
        limit = cfg.rotate_done_deg if self.rotating else cfg.rotate_in_place_deg
        self.rotating = abs(error) > math.radians(limit)
        if not self.rotating:
            return None
        self.last_v = 0.
        if reason in ('GAP_STOP', 'GAP_UNKNOWN'):
            return Command(0., 0., reason)
        return Command(0., math.copysign(min(cfg.rotate_speed, cfg.max_angular), error), 'ROTATE')

    def _drive(self, cap, error, dt, reason):
        cfg = self.config
        v = min(cap, self.last_v + cfg.accel * max(dt, 0.))
        self.last_v = v
        return Command(v, clip(cfg.heading_gain * error, cfg.max_angular), reason)

    def step(self, robot_odom, now, dt, gap_result, gap_age):
        """Command for the robot at robot_odom (x, y, yaw in odom).

        None: the normal navigation drives (queue mode off, or yielding after stuck_time).
        gap_result: the latest GapResult (or None); gap_age: its age in seconds.
        """
        if self.state != 'ACTIVE':
            return None
        cfg = self.config
        x, y, _ = robot_odom
        if self.last_xy is not None:
            self.odometer += math.hypot(x - self.last_xy[0], y - self.last_xy[1])
        self.last_xy = (x, y)
        if self.yielding:
            if (cfg.resume_after_nodes == 0 or self.subgoal is None or
                    self.subgoal < self.yield_from + cfg.resume_after_nodes):
                return None
            self.yield_from, self.still_since = None, None  # passed it: queue mode again
            self.gap_stopped, self.last_v = False, 0.
        command = self._command(robot_odom, now, dt, gap_result, gap_age)
        if self._update_still(now, command):
            self.yield_from, self.still_since, self.rotating = self.subgoal, None, False
            return None
        return command

    def _command(self, robot_odom, now, dt, gap_result, gap_age):
        yaw = robot_odom[2]
        target = self.target_yaw()
        gap = None if gap_result is None else gap_result.gap
        cap, reason = self.gap_cap(gap, gap_age, now)
        error = 0. if target is None else wrap(target - yaw)
        self.heading_error = float('nan') if target is None else error
        turn = self._turn(error, cap, reason)
        if turn is not None:
            return turn
        return self._drive(cap, error, dt, reason if target is not None else reason + '_NO_HEADING')
