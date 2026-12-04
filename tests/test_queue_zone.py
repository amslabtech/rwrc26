import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from placenav import queue_zone as qz  # noqa: E402


def lanes(own):
    """A GapResult with the own-lane gap."""
    return qz.GapResult(own, 'CLEAR' if math.isinf(own) else 'OBSTACLE', 1., 1000, 0)


class World:
    """Unicycle with a scripted world: obstacles as (x, y, half_width) in odom, the zone along +x."""

    def __init__(self, controller, robot=(10., 0., 0.), obstacles=(), node_spacing=1.0):
        self.c, self.robot, self.obstacles, self.spacing = controller, list(robot), list(obstacles), node_spacing
        self.t = 0.

    def lanes(self):
        x, y, yaw = self.robot
        best = float('inf')
        for ox, oy, half in self.obstacles:
            dx, dy = ox - x, oy - y
            ahead = math.cos(yaw) * dx + math.sin(yaw) * dy - 0.85 - half
            lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy
            if -0.1 <= ahead <= 2.5 and abs(lateral) <= 0.5 + half:
                best = min(best, max(ahead, 0.))
        return lanes(best)

    def run(self, seconds, dt=0.1, until=None, normal=None):
        """normal: the planner's (v, w) used while the controller yields (None: stop there)."""
        log = []
        end = self.t + seconds
        while self.t < end:
            self.c.update_node(int(self.robot[0] // self.spacing) + 1)
            command = self.c.step(tuple(self.robot), self.t, dt, self.lanes(), 0.)
            if command is None:
                if self.c.state != 'ACTIVE' or normal is None:
                    break
                command = qz.Command(*normal(self), 'NORMAL_NAV')
            log.append((self.t, tuple(self.robot), command))
            x, y, yaw = self.robot
            self.robot = [x + command.v * math.cos(yaw) * dt, y + command.v * math.sin(yaw) * dt,
                          yaw + command.w * dt]
            self.t += dt
            if until and until(command):
                break
        return log


class HeadingTest(unittest.TestCase):
    def setUp(self):
        self.yaws = np.zeros(30)
        self.yaws[15:] = math.radians(40)  # the route turns 40 deg at node 15
        self.c = qz.QueueZoneController(self.yaws)

    def test_image_offset_and_target(self):
        # Robot at odom yaw 0.3 sees dpsi = +0.1 against node 10 (recorded yaw 0): node 10 faces 0.2 in odom.
        offset = self.c.heading_offset_from(0.3, 10, -0.1)
        self.assertAlmostEqual(offset, 0.2)
        self.c.update_node(11)
        self.c.activate()
        self.c.set_reference(offset, 10, 'image')
        self.assertAlmostEqual(self.c.target_yaw(), 0.2)
        self.c.update_node(16)
        self.assertAlmostEqual(self.c.target_yaw(), 0.2 + math.radians(40))

    def test_image_reference_wins_over_local_pose(self):
        self.c.update_node(11)
        self.c.activate()
        self.assertTrue(self.c.set_reference(0.1, 10, 'local_pose'))
        self.assertTrue(self.c.set_reference(0.2, 10, 'image'))
        self.assertFalse(self.c.set_reference(0.3, 11, 'local_pose'))
        self.assertAlmostEqual(self.c.reference[0], 0.2)

    def test_reference_expires_with_distance(self):
        self.c.update_node(11)
        self.c.activate()
        self.c.set_reference(0., 10, 'image')
        self.c.step((10., 0., 0.), 0., 0.1, lanes(float('inf')), 0.)
        self.c.step((21., 0., 0.), 0.1, 0.1, lanes(float('inf')), 0.)
        self.assertIsNone(self.c.target_yaw())

    def test_turns_toward_recorded_heading(self):
        self.c.update_node(11)
        self.c.activate()
        self.c.set_reference(0., 10, 'image')
        world = World(self.c, robot=(10., 0., math.radians(-20)))
        log = world.run(5.)
        self.assertLess(abs(world.robot[2]), math.radians(3))
        self.assertTrue(all(abs(entry[2].w) <= 0.4 + 1e-9 for entry in log))

    def test_large_heading_error_turns_on_the_spot(self):
        self.c.update_node(11)
        self.c.activate()
        self.c.set_reference(math.radians(60), 10, 'image')
        command = self.c.step((10., 0., 0.), 0., 0.1, lanes(float('inf')), 0.)
        self.assertEqual((command.v, command.reason), (0., 'ROTATE'))
        self.assertGreater(command.w, 0)

    def test_without_heading_drives_straight(self):
        self.c.update_node(11)
        self.c.activate(speed=0.3)
        command = self.c.step((10., 0., 0.5), 0., 0.1, lanes(float('inf')), 0.)
        self.assertEqual((command.w, command.reason), (0., 'FOLLOW_NO_HEADING'))
        self.assertGreater(command.v, 0.25)


class ControllerTest(unittest.TestCase):
    def make(self, **config):
        c = qz.QueueZoneController(np.zeros(30), qz.QueueConfig(**config))
        self.assertIsNone(c.step((10., 0., 0.), 0., 0.1, lanes(float('inf')), 0.))  # queue mode off
        c.update_node(11)
        c.activate(speed=0.3)
        c.set_reference(0., 10, 'image')
        return c

    def test_stops_behind_and_never_steers_around(self):
        c = self.make()
        world = World(c, robot=(10., 0.3, 0.), obstacles=[(17., 0.3, 0.3)])
        log = world.run(60.)
        gap = 17. - 0.3 - (world.robot[0] + 0.85)
        self.assertGreater(gap, 1.2)
        self.assertLessEqual(gap, 1.55)
        self.assertAlmostEqual(world.robot[1], 0.3, delta=0.02)
        self.assertEqual(log[-1][2].reason, 'GAP_STOP')

    def test_follows_when_the_queue_moves(self):
        c = self.make()
        world = World(c, obstacles=[(15., 0., 0.3)])
        world.run(30.)
        x_before = world.robot[0]
        world.obstacles = [(17., 0., 0.3)]  # the robot ahead moved 2 m
        world.run(30.)
        self.assertGreater(world.robot[0], x_before + 1.5)
        self.assertFalse(c.yielding)

    def test_entry_keeps_speed(self):
        c = self.make()
        command = c.step((10., 0., 0.), 0., 0.1, lanes(float('inf')), 0.)
        self.assertEqual(command.reason, 'FOLLOW')
        self.assertGreater(command.v, 0.25)

    def test_unknown_gap_stops(self):
        c = self.make()
        self.assertEqual(c.step((10., 0., 0.), 0., 0.1, lanes(float('nan')), 0.).reason, 'GAP_UNKNOWN')
        self.assertEqual(c.step((10., 0., 0.), 0., 0.1, lanes(5.), 5.).reason, 'GAP_UNKNOWN')
        self.assertEqual(c.step((10., 0., 0.), 0., 0.1, None, None).reason, 'GAP_UNKNOWN')

    def test_short_dropouts_do_not_block_resuming(self):
        # 12/02 robot test: the gap was stale every few frames, which restarted the resume wait forever.
        c = self.make()
        self.assertEqual(c.step((10., 0., 0.), 0., 0.1, lanes(1.2), 0.).reason, 'GAP_STOP')
        reasons = []
        for k in range(1, 40):
            age = 1.5 if k % 3 == 0 else 0.3      # every third tick too old
            reasons.append(c.step((10., 0., 0.), k * 0.1, 0.1, lanes(2.2), age).reason)
        self.assertIn('GAP_UNKNOWN', reasons)
        self.assertIn('FOLLOW_SLOW', reasons)
        self.assertLess(reasons.index('FOLLOW_SLOW'), 15)  # about resume_time after the gap opened

    def test_deactivate_hands_back(self):
        c = self.make()
        self.assertIsNotNone(c.step((10., 0., 0.), 0., 0.1, lanes(float('inf')), 0.))
        c.deactivate()
        self.assertEqual(c.state, 'IDLE')
        self.assertIsNone(c.step((10., 0., 0.), 0.1, 0.1, lanes(float('inf')), 0.))


class StuckTest(unittest.TestCase):
    def make(self, **config):
        c = qz.QueueZoneController(np.zeros(40), qz.QueueConfig(**config))
        c.update_node(11)
        c.activate(speed=0.3)
        c.set_reference(0., 10, 'image')
        return c

    @staticmethod
    def around(world):
        """A stand-in for the normal navigation: drive 0.3 m/s, ignoring obstacles."""
        return 0.3, 0.

    def test_yields_after_stuck_time_and_returns_when_the_subgoal_advances(self):
        c = self.make(stuck_time=75.)
        world = World(c, obstacles=[(15., 0., 0.3)])  # a pillar in the lane
        world.run(60., until=lambda command: command.reason == 'GAP_STOP')
        log = world.run(74.)
        self.assertEqual(log[-1][2].reason, 'GAP_STOP')
        self.assertFalse(c.yielding)
        log = world.run(1.2, normal=self.around)
        self.assertTrue(c.yielding)
        self.assertEqual(log[-1][2].reason, 'NORMAL_NAV')
        start_subgoal = c.yield_from
        world.obstacles = []  # the normal navigation went around it
        log = world.run(10., normal=self.around)
        self.assertFalse(c.yielding)
        self.assertGreaterEqual(c.subgoal, start_subgoal + 1)
        self.assertIn(log[-1][2].reason, ('FOLLOW', 'FOLLOW_SLOW'))

    def test_moving_queue_never_yields(self):
        c = self.make(stuck_time=20.)
        world = World(c, obstacles=[(14.3, 0., 0.3)])
        for k in range(12):  # the robot ahead moves 0.6 m every 15 s
            world.run(15.)
            world.obstacles = [(14.3 + 0.6 * (k + 1), 0., 0.3)]
        self.assertFalse(c.yielding)
        self.assertGreater(world.robot[0], 17.)

    def test_any_stop_reason_counts(self):
        c = self.make(stuck_time=10.)
        for k in range(101):
            command = c.step((10., 0., 0.), k * 0.1, 0.1, lanes(float('nan')), 0.)  # gap unknown
        self.assertIsNone(command)
        self.assertTrue(c.yielding)

    def test_never_returns_when_resume_after_nodes_is_zero(self):
        c = self.make(stuck_time=5., resume_after_nodes=0)
        world = World(c, obstacles=[(15., 0., 0.3)])
        world.run(60., until=lambda command: command.reason == 'GAP_STOP')
        world.run(6., normal=self.around)
        self.assertTrue(c.yielding)
        world.obstacles = []
        world.run(20., normal=self.around)
        self.assertTrue(c.yielding)


class CrosswalkTest(unittest.TestCase):
    def test_sections_are_validated(self):
        self.assertEqual(qz.parse_sections([[120, 123], [123, 126]]), [(120, 123), (123, 126)])
        self.assertEqual(qz.parse_sections([]), [])
        self.assertEqual(qz.parse_sections(None), [])
        for bad in ([[5, 5]], [[6, 5]], [[3, 8], [6, 9]], [[3]], [[1.0, 2]], [7, 8], [[-1, 2]]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                qz.parse_sections(bad)

    def test_section_runs_from_node_a_to_node_b(self):
        sections = qz.parse_sections([[120, 123], [129, 132]])
        inside = {k: qz.section_containing(sections, k) for k in (None, 119, 120, 121, 123, 124, 130, 133)}
        self.assertEqual(inside, {None: None, 119: None, 120: None, 121: (120, 123), 123: (120, 123),
                                  124: None, 130: (129, 132), 133: None})

    def make(self):
        c = qz.QueueZoneController(np.zeros(30), qz.QueueConfig(use_gap=False))
        c.update_node(11)
        c.activate(speed=0.3)
        c.set_reference(0., 10, 'image')
        return c

    def test_no_gap_never_stops_for_obstacles(self):
        c = self.make()
        world = World(c, robot=(10., 0.3, 0.), obstacles=[(13., 0.3, 0.3)])
        log = world.run(20.)
        self.assertGreater(world.robot[0], 15.)  # drove through: no gap stop in crosswalks
        self.assertEqual({entry[2].reason for entry in log}, {'FOLLOW'})
        self.assertAlmostEqual(world.robot[1], 0.3, delta=0.02)  # straight, no steering around

    def test_no_gap_ignores_unknown_depth(self):
        c = self.make()
        for gap, age in ((float('nan'), 0.), (5., 5.), (None, None)):
            result = None if gap is None else lanes(gap)
            command = c.step((10., 0., 0.), 0., 0.1, result, age)
            self.assertEqual(command.reason, 'FOLLOW')
            self.assertGreater(command.v, 0.25)

    def test_no_gap_still_turns_to_the_recorded_heading(self):
        yaws = np.zeros(30)
        yaws[12:] = math.radians(20)
        c = qz.QueueZoneController(yaws, qz.QueueConfig(use_gap=False))
        c.update_node(12)
        c.activate(speed=0.3)
        c.set_reference(0., 10, 'image')
        command = c.step((10., 0., 0.), 0., 0.1, None, None)
        self.assertEqual(command.reason, 'FOLLOW')
        self.assertAlmostEqual(command.w, math.radians(20), places=6)
        command = c.step((10., 0., math.radians(-30)), 0.1, 0.1, None, None)
        self.assertEqual(command.reason, 'ROTATE')  # 50 deg: on the spot first
        self.assertGreater(command.w, 0.)


class GapTest(unittest.TestCase):
    # Camera 0.62 m ahead of base_link, 0.6075 m up, optical frame (x right, y down, z forward), level.
    R = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    t = np.array([0.62, 0., 0.6075])

    def scene(self, obstacle_x=None, depth_scale=1.0, seed=0, y=0.):
        rng = np.random.default_rng(seed)
        floor = np.column_stack([rng.uniform(0.7, 8., 4000), rng.uniform(-3., 3., 4000), np.zeros(4000)])
        pts = [floor]
        if obstacle_x is not None:  # a 0.6 m wide, 1 m tall box face
            n = 600
            pts.append(np.column_stack([np.full(n, obstacle_x), y + rng.uniform(-0.3, 0.3, n), rng.uniform(0., 1., n)]))
        base = np.vstack(pts)
        return (base - self.t) @ self.R * depth_scale  # base -> camera: R^T (p - t)

    def test_gap_is_scale_free(self):
        for scale in (0.5, 1.0, 1.7):
            result = qz.measure_gap(self.scene(2.85, scale), self.R, self.t)
            self.assertEqual(result.status, 'OBSTACLE')
            self.assertAlmostEqual(result.gap, 2.0, delta=0.05)
            self.assertAlmostEqual(result.scale, 1 / scale, delta=0.02)

    def test_beyond_range_is_clear(self):
        self.assertEqual(qz.measure_gap(self.scene(4.0), self.R, self.t).status, 'CLEAR')

    def test_clear_lane(self):
        result = qz.measure_gap(self.scene(None), self.R, self.t)
        self.assertEqual(result.status, 'CLEAR')
        self.assertEqual(result.gap, float('inf'))

    def test_no_floor_is_unknown(self):
        self.assertTrue(math.isnan(qz.measure_gap(np.zeros((10, 3)) + 1., self.R, self.t).gap))


if __name__ == '__main__':
    unittest.main()
