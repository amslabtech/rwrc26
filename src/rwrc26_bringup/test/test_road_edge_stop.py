import importlib.util
import json
from pathlib import Path
import unittest
from unittest.mock import MagicMock, patch

from sensor_msgs.msg import Joy, PointCloud2
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist


spec = importlib.util.spec_from_file_location(
    "road_edge_stop", Path(__file__).resolve().parents[1] / "scripts/road_edge_stop.py")
stop = importlib.util.module_from_spec(spec)
spec.loader.exec_module(stop)


class RoadEdgeStopTest(unittest.TestCase):
    def setUp(self):
        ros = patch.object(stop, "rospy")
        self.ros = ros.start()
        self.addCleanup(ros.stop)
        self.ros.get_param.side_effect = lambda name, default: default
        self.node = stop.RoadEdgeStop()
        self.move = Twist()
        self.move.linear.x = .2

    def observe(self, target, detected):
        self.node.observe_target(String(data=json.dumps(dict(target=target, detected=detected))))

    def output_speed(self):
        self.node.command(self.move)
        return self.node.output.publish.call_args[0][0].linear.x

    def test_queue_control_until_white_line_release(self):
        config = {"~once_per_target": True, "~queue_sections": [[309,310],[738,741]]}
        self.ros.get_param.side_effect = lambda name, default: config.get(name, default)
        self.ros.Publisher.side_effect = lambda *args, **kwargs: MagicMock()
        self.node = stop.RoadEdgeStop()
        self.assertNotIn(PointCloud2, [call.args[1] for call in self.ros.Subscriber.call_args_list])

        def status(node, target=None, detected=False):
            self.node.observe_target(String(data=json.dumps(
                dict(node=node, target=target, detected=detected))))
        status(308)
        self.assertEqual(self.output_speed(), .2)
        for start, end in config["~queue_sections"]:
            status(start)
            self.node.queue_mode.publish.assert_called_with(True)
            self.node.command(self.move)
            self.assertEqual(self.node.output.publish.call_args.args[0].linear.x, 0.)
            self.node.last_observation = float("-inf")
            self.node.queue_command(self.move)
            self.assertEqual(self.node.output.publish.call_args.args[0].linear.x, 0.)
            status(start)
            self.node.queue_command(self.move)
            self.assertEqual(self.node.output.publish.call_args.args[0].linear.x, .2)
            status(end, end, True)
            self.node.queue_command(self.move)
            self.assertEqual(self.node.output.publish.call_args.args[0].linear.x, 0.)
            self.assertTrue(self.node.reset(None).success)
            self.node.queue_mode.publish.assert_called_with(False)
            status(end, end, True)
            self.assertIsNone(self.node.queue_target)
            self.assertEqual(self.output_speed(), .2)

    def test_detection_stop_disabled_keeps_queue_and_holds_only_on_miss(self):
        for advance in (0., 1.):
            with self.subTest(advance=advance):
                config = {"~once_per_target": True, "~queue_sections": [[8, 9], [12, 13]],
                          "~stop_line_stop_on_detection": False, "~white_line_advance_distance": advance}
                self.ros.get_param.side_effect = config.get
                self.node = stop.RoadEdgeStop()
                def status(node, target=None, detected=False):
                    self.node.observe_target(String(data=json.dumps(
                        dict(node=node, target=target, detected=detected))))
                status(8)
                status(9, 9, True)
                self.node.queue_command(self.move)
                self.assertEqual(self.node.output.publish.call_args.args[0].linear.x, .2)
                status(10)
                self.assertIsNone(self.node.queue_target)
                self.assertFalse(self.node.held)
                status(12)
                status(14)
                self.assertTrue(self.node.held)

    def test_touching_sections_with_opposite_stop_policies(self):
        for first_detected in (True, False):
            for second_detected in (True, False):
                with self.subTest(first=first_detected, second=second_detected):
                    config = {"~once_per_target": True, "~node_after": 1,
                              "~stop_line_stop_on_detection": False, "~stop_line_hold_if_passed": False,
                              "~queue_sections": [[229, 233], {"nodes": [233, 247],
                                  "stop_line_stop_on_detection": True, "stop_line_hold_if_passed": True,
                                  "min_speed": .05, "stop_gap": 1.5}]}
                    self.ros.get_param.side_effect = config.get
                    self.ros.Publisher.side_effect = lambda *args, **kwargs: MagicMock()
                    self.node = stop.RoadEdgeStop()

                    def status(node, target=None, detected=False):
                        self.node.observe_target(String(data=json.dumps(
                            dict(node=node, target=target, detected=detected))))

                    status(229)
                    self.assertEqual(json.loads(self.node.queue_section.publish.call_args.args[0]),
                                     {"nodes": [229, 233]})
                    status(233, 233, first_detected)
                    self.node.queue_command(self.move)
                    self.assertEqual(self.node.output.publish.call_args.args[0].linear.x, .2)
                    status(234, 233, first_detected)
                    self.assertEqual(self.node.queue_target, 233)
                    self.node.queue_mode.publish.reset_mock()
                    status(235)
                    self.assertEqual(self.node.queue_target, 247)
                    self.assertEqual(json.loads(self.node.queue_section.publish.call_args.args[0]),
                                     {"nodes": [233, 247], "min_speed": .05, "stop_gap": 1.5})
                    self.node.queue_mode.publish.assert_not_called()
                    self.assertFalse(self.node.held)
                    status(247, 247, second_detected)
                    self.assertEqual(self.node.held, second_detected)
                    status(249)
                    self.assertTrue(self.node.held)
                    self.assertEqual(self.node.held_target, 247)

    def test_release_at_shared_node_then_cross_without_stopping(self):
        config = {"~once_per_target": True, "~queue_sections": [
            [229, 233], {"nodes": [233, 247], "stop_line_stop_on_detection": False,
                         "stop_line_hold_if_passed": False}]}
        self.ros.get_param.side_effect = config.get
        self.node = stop.RoadEdgeStop()

        def status(node, target, detected):
            self.node.observe_target(String(data=json.dumps(
                dict(node=node, target=target, detected=detected))))

        status(233, 233, True)
        self.assertTrue(self.node.held)
        self.assertTrue(self.node.reset(None).success)
        status(233, 233, True)
        self.assertEqual(self.node.queue_target, 247)
        status(247, 247, True)
        self.assertFalse(self.node.held)
        status(248, None, False)
        self.assertIsNone(self.node.queue_target)
        self.assertEqual(self.output_speed(), .2)

    def test_queue_yield_passes_the_planner_command(self):
        config = {"~once_per_target": True, "~queue_sections": [[309, 310]]}
        self.ros.get_param.side_effect = lambda name, default: config.get(name, default)
        self.ros.Publisher.side_effect = lambda *args, **kwargs: MagicMock()
        self.node = stop.RoadEdgeStop()
        turn = Twist()
        turn.linear.x = .1

        def status(node, target=None, detected=False):
            self.node.observe_target(String(data=json.dumps(dict(node=node, target=target, detected=detected))))

        def sent():
            return self.node.output.publish.call_args.args[0].linear.x
        status(309)
        self.node.queue_command(turn)
        self.assertEqual(sent(), .1)
        self.node.command(self.move)                 # TEB's command is ignored in the queue section
        self.assertEqual(sent(), .1)
        self.node.queue_yield_changed(Bool(data=True))  # queue_zone: stuck too long
        self.node.command(self.move)
        self.assertEqual(sent(), .2)
        self.node.queue_command(turn)                # queue commands are ignored while yielding
        self.assertEqual(sent(), .2)
        self.node.last_queue_command = float("-inf")  # no queue command is not stale while yielding
        self.assertFalse(self.node.queue_target is not None and not self.node.queue_yield)
        self.node.queue_yield_changed(Bool(data=False))
        self.node.command(self.move)
        self.assertEqual(sent(), .2)                 # unchanged: TEB ignored again
        self.node.queue_command(turn)
        self.assertEqual(sent(), .1)
        status(310, 310, True)                       # white line: stopped and released by the operator
        self.node.queue_yield_changed(Bool(data=True))
        self.node.command(self.move)
        self.assertEqual(sent(), 0.)                 # yielding never overrides the white-line hold
        self.assertTrue(self.node.reset(None).success)
        self.assertFalse(self.node.queue_yield)
        self.node.queue_yield_changed(Bool(data=True))  # outside a section the flag is ignored
        self.assertFalse(self.node.queue_yield)

    def test_release_applies_only_to_target_that_stopped(self):
        self.observe(1, True)
        self.assertEqual(self.output_speed(), 0.)
        self.observe(1, True)
        self.assertEqual(self.output_speed(), 0.)
        self.assertTrue(self.node.reset(None).success)
        self.observe(1, True)
        self.assertEqual(self.output_speed(), .2)
        self.observe(2, True)
        self.assertEqual(self.output_speed(), 0.)
        self.observe(2, False)
        self.assertTrue(self.node.reset(None).success)
        for target in (1, 2):
            self.observe(target, True)
            self.assertEqual(self.output_speed(), .2)
        self.node.last_observation = float("-inf")
        self.assertEqual(self.output_speed(), 0.)
        self.assertFalse(self.node.reset(None).success)

    def test_different_active_target_cannot_be_released_by_mistake(self):
        self.observe(1, True)
        self.observe(2, True)
        self.assertFalse(self.node.reset(None).success)
        self.assertEqual(self.output_speed(), 0.)
        self.observe(None, False)
        self.assertTrue(self.node.reset(None).success)
        self.observe(2, True)
        self.assertEqual(self.output_speed(), 0.)

    def test_reset_without_stop_does_not_consume_target(self):
        self.observe(1, False)
        self.assertTrue(self.node.reset(None).success)
        self.observe(1, True)
        self.assertEqual(self.output_speed(), 0.)

    def test_ungated_detections_can_stop_again(self):
        self.node.observe(Bool(data=True))
        self.assertFalse(self.node.reset(None).success)
        self.node.observe(Bool(data=False))
        self.assertTrue(self.node.reset(None).success)
        self.node.observe(Bool(data=True))
        self.assertEqual(self.output_speed(), 0.)


    def test_circle_releases_once_per_press(self):
        self.observe(120, True)
        self.node.joy(Joy(buttons=[0, 1]))
        self.assertEqual(self.output_speed(), .2)
        self.observe(130, True)
        self.node.joy(Joy(buttons=[0, 1]))
        self.assertEqual(self.output_speed(), 0.)
        self.node.joy(Joy(buttons=[0, 0]))
        self.node.joy(Joy(buttons=[0, 1]))
        self.assertEqual(self.output_speed(), .2)

    def test_release_interfaces_are_exclusive(self):
        self.ros.Service.assert_not_called()
        self.assertIn("/joy", [c.args[0] for c in self.ros.Subscriber.call_args_list])
        self.ros.Subscriber.reset_mock()
        self.ros.get_param.side_effect = lambda name, default: {
            "~release_mode": "service", "~once_per_target": True}.get(name, default)
        self.node = stop.RoadEdgeStop()
        self.assertNotIn("/joy", [c.args[0] for c in self.ros.Subscriber.call_args_list])
        self.assertEqual(self.ros.Service.call_args.args[0], "~reset")
        self.observe(120, True)
        self.assertEqual(self.output_speed(), 0.)
        self.assertTrue(self.node.reset(None).success)
        self.observe(120, True)
        self.assertEqual(self.output_speed(), .2)
        self.observe(130, True)
        self.assertEqual(self.output_speed(), 0.)

    def test_short_joy_cannot_release_or_rearm(self):
        self.observe(120, True)
        self.node.joy(Joy(buttons=[1]))
        self.assertEqual(self.output_speed(), 0.)
        self.node.joy(Joy(buttons=[0, 1]))
        self.observe(130, True)
        self.node.joy(Joy(buttons=[]))
        self.node.joy(Joy(buttons=[0, 1]))
        self.assertEqual(self.output_speed(), 0.)


class ApproachTest(unittest.TestCase):
    def setUp(self):
        ros = patch.object(stop, "rospy")
        self.ros = ros.start()
        self.addCleanup(ros.stop)
        params = {"~approach": True, "~once_per_target": True}
        self.ros.get_param.side_effect = lambda key, default: params.get(key, default)
        self.ros.Time.now.return_value.to_sec.return_value = 5.
        self.node = stop.RoadEdgeStop()
        self.odom(4.9, 0.)

    def odom(self, stamp, x):
        sample = stop.Odometry()
        sample.header.stamp = stop.Odometry().header.stamp.from_sec(stamp)
        sample.pose.pose.position.x = x
        self.node.odometry(sample)

    def observe(self, stamp=4.9, y=.8, angle=0., **extra):
        status = dict(target=120, detected=True, measured=True, track_id=2,
                      image_stamp=stamp, y=y, angle=angle)
        status.update(extra)
        self.node.observe_target(String(data=json.dumps(status)))

    def command(self, speed, angular=0.):
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = speed, angular
        self.node.command(cmd)
        return self.node.output.publish.call_args[0][0]

    def test_white_line_advances_on_queue_commands_until_odometry_limit(self):
        params = {"~white_line_advance_distance": .5, "~once_per_target": True,
                  "~queue_sections": [[7, 8]], "~node_after": 1}
        self.ros.get_param.side_effect = lambda key, default: params.get(key, default)
        self.node = stop.RoadEdgeStop()
        self.odom(4.85, 0.)
        self.observe(stamp=4.9, node=9, target=8, detected=False)
        self.observe(stamp=4.91, node=8, target=8, measured=False)
        self.assertEqual(self.node.active_target, 8)
        move = Twist()
        move.linear.x = .2
        self.node.queue_command(move)
        self.assertAlmostEqual(self.node.output.publish.call_args.args[0].linear.x, .05)
        self.node.queue_command(Twist())
        self.assertEqual(self.node.output.publish.call_args.args[0], Twist())
        self.odom(4.95, .49)
        self.observe(stamp=4.97, node=10, target=None, detected=False)
        self.assertFalse(self.node.held)
        self.odom(5., .5)
        self.assertTrue(self.node.held)
        self.assertEqual(self.node.held_target, 8)
        self.assertTrue(self.node.reset(None).success)
        self.assertIsNone(self.node.queue_target)

    def test_limited_command_and_planner_stop(self):
        self.observe()
        self.assertFalse(self.node.held)
        self.assertAlmostEqual(self.command(.2, .4).angular.z, .1)
        self.assertAlmostEqual(self.command(.2).linear.x, .05)
        self.assertEqual(self.command(0., .5), Twist())
        self.assertEqual(self.command(-.1), Twist())
        self.assertAlmostEqual(self.command(.02).linear.x, .02)

    def test_distance_and_release(self):
        self.observe()
        self.odom(4.95, .99)
        self.assertFalse(self.node.held)
        self.odom(5., 1.)
        self.assertTrue(self.node.held)
        self.assertEqual(self.command(.2), Twist())
        self.assertTrue(self.node.reset(None).success)
        self.observe(5.)
        self.assertAlmostEqual(self.command(.2).linear.x, .2)

    def test_height_does_not_stop_approach(self):
        self.observe(y=.92)
        self.observe(5., y=.935)
        self.assertFalse(self.node.held)

    def test_loss_and_jump_continue_original_approach(self):
        for change in [dict(measured=False), dict(target=121), dict(y=.87),
                       dict(angle=11.), dict(track_id=3), dict(detected=False)]:
            with self.subTest(change=change):
                self.node = stop.RoadEdgeStop()
                self.odom(4.9, 0.)
                self.observe()
                self.observe(5., **change)
                self.assertFalse(self.node.held)
                self.assertEqual(self.node.active_target, 120)
                self.assertAlmostEqual(self.command(.2).linear.x, .05)

    def test_stale_image_and_missing_command_stop_active_approach(self):
        for missing in ("image", "command"):
            with self.subTest(missing=missing):
                self.node = stop.RoadEdgeStop()
                self.odom(4.9, 0.)
                self.observe()
                self.command(.2)
                if missing == "image":
                    self.node.image_stamp = 1.
                else:
                    self.node.last_command = float("-inf")
                self.ros.is_shutdown.side_effect = [False, True]
                self.node.run()
                self.assertTrue(self.node.held)
                self.assertEqual(self.command(.2), Twist())

    def test_stale_image_or_missing_odometry(self):
        self.node.position = None
        self.observe()
        self.assertTrue(self.node.held)
        self.node = stop.RoadEdgeStop()
        self.odom(4.9, 0.)
        self.observe(stamp=1.)
        self.assertTrue(self.node.held)


if __name__ == "__main__":
    unittest.main()
