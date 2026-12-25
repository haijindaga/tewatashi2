"""Offline geometry and planning tests. No robot or running ROS nodes."""
import importlib.util
import unittest
from unittest.mock import Mock

import numpy as np

from tewatashi_task.pick_plan import PickPath, highest_score, plan_candidate

DOWN = [0., 0., 0.4, 1., 0., 0., 0.]
SIDE = [0., 0., 0.4, 0., 2**-0.5, 0., 2**-0.5]


def all_clear(rows):
    return highest_score(rows, collision_check=lambda poses: np.ones(len(poses), dtype=bool),
                         log=Mock())


class PickTest(unittest.TestCase):
    def test_preview_includes_rejections_before_planning(self):
        rows = [("base_link", .99, SIDE), ("base_link", .5, DOWN)]
        for mask in ([False, True], [False, False]):
            show = Mock()
            chosen = highest_score(rows, collision_check=Mock(return_value=mask),
                                   log=Mock(), show=show)
            show.assert_called_once()
            valid, keep, selected = show.call_args.args
            self.assertEqual([c.index for c in valid], [1, 2])
            np.testing.assert_array_equal(keep, mask)
            self.assertIs(selected, chosen)
            self.assertIs(selected, valid[1] if mask[1] else None)

    def test_best_survivor_keeps_original_index(self):
        rows = [("base_link", .99, SIDE), ("camera", 1., DOWN),
                ("base_link", .5, DOWN), ("base_link", .7, SIDE)]
        check = Mock(return_value=[False, True, True])
        log = Mock()
        chosen = highest_score(rows, collision_check=check, log=log)
        self.assertEqual(check.call_args.args[0].shape, (3, 4, 4))
        self.assertEqual(chosen.index, 4)
        self.assertIn("KEEP 2, DROP 1", log.call_args.args[0])

    def test_no_fallback_if_blocked_or_filter_fails(self):
        rows = [("base_link", .9, DOWN), ("base_link", .8, SIDE)]
        self.assertIsNone(highest_score(rows, collision_check=Mock(return_value=[False, False]),
                                        log=Mock()))
        for invalid in ([True], [1, 0]):
            with self.assertRaises(ValueError):
                highest_score(rows, collision_check=Mock(return_value=invalid), log=Mock())
        with self.assertRaises(TimeoutError):
            highest_score(rows, collision_check=Mock(side_effect=TimeoutError), log=Mock())

    def test_filter(self):
        rows = [("camera", 1., DOWN), ("base_link", np.nan, DOWN),
                ("base_link", 1., [0.] * 7), ("base_link", .4, SIDE),
                ("base_link", .8, DOWN), ("base_link", .9, [0., 0., .41, -1., 0., 0., 0.])]
        a = all_clear(rows)
        self.assertEqual(a.index, 6)
        np.testing.assert_allclose(a.angles(), [0., 0.])
        self.assertIsNone(all_clear(rows[:3]))
        self.assertIsNone(all_clear([]))

    def test_tie_keeps_first_without_angle_preference(self):
        c = all_clear([("base_link", .9, SIDE), ("base_link", .9, DOWN)])
        self.assertEqual(c.index, 1)
        np.testing.assert_allclose(c.angles(), [90., 90.])

    def test_tool_frame_and_directions(self):
        c = all_clear([("base_link", .5, SIDE)])
        offset = np.eye(4)
        offset[2, 3] = .105
        pre, grasp, lift = [m[:3, 3] for _, _, m in c.stages(offset)]
        np.testing.assert_allclose(grasp, [-.105, 0., .4])
        np.testing.assert_allclose(pre, [-.175, 0., .4])
        np.testing.assert_allclose(lift, [-.105, 0., .5])

    def test_lift_failure_stops_after_top_score(self):
        calls = []

        def plan(planner, start, target):
            calls.append((planner, start))
            if len(calls) == 3:
                raise ValueError("blocked lift")
            return start + 1, len(calls)

        selected = all_clear([("base_link", .9, DOWN), ("base_link", .7, SIDE)])
        logs = []
        self.assertIsNone(plan_candidate(selected, 0, np.eye(4), plan, logs.append))
        self.assertEqual(selected.index, 1)
        self.assertEqual(calls, [("PTP", 0), ("LIN", 1), ("LIN", 2)])
        self.assertIn("lift NG", logs[0])

    def test_step_plan_requires_predecessor_and_preserves_partial_display(self):
        c = all_clear([("base_link", .9, DOWN)])
        path = PickPath(c, 0, np.eye(4))
        plan = Mock(side_effect=[(1, "pre"), (2, "grasp"), (3, "lift")])
        for stage in ("lift", "grasp"):
            with self.assertRaises(ValueError):
                path.append(stage, plan)
        plan.assert_not_called()
        snapshots = []
        for stage in ("pre", "grasp", "lift"):
            path.append(stage, plan)
            snapshots.append(list(path.paths))
            with self.assertRaises(ValueError):
                path.append(stage, plan)
        self.assertEqual(snapshots, [["pre"], ["pre", "grasp"], ["pre", "grasp", "lift"]])
        self.assertEqual([call.args[1] for call in plan.call_args_list], [0, 1, 2])

    def test_complete_plan(self):
        c = all_clear([("base_link", .5, SIDE), ("base_link", .9, DOWN)])
        plan = Mock(side_effect=[(1, "pre"), (2, "grasp"), (3, "lift")])
        self.assertEqual(c.index, 2)
        self.assertEqual(plan_candidate(c, 0, np.eye(4), plan, Mock()),
                         ["pre", "grasp", "lift"])

    def test_no_partial_success(self):
        def blocked(*args):
            raise ValueError("blocked")

        c = all_clear([("base_link", .9, DOWN)])
        self.assertIsNone(plan_candidate(c, 0, np.eye(4), blocked, lambda _: None))
        with self.assertRaises(InterruptedError):
            plan_candidate(c, 0, np.eye(4), Mock(side_effect=InterruptedError), Mock())


@unittest.skipUnless(importlib.util.find_spec("rclpy"), "requires ROS 2")
class MessageTest(unittest.TestCase):
    def test_plan_messages(self):
        from moveit_msgs.msg import RobotTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        from tewatashi_task.motion import UR_JOINTS
        from tewatashi_task.pick_preview import endpoint, request
        start = [-.4, -1.5, -1.8, -1.2, 2., -3.4]
        req = request("LIN", start, np.eye(4)).motion_plan_request
        self.assertEqual(req.planner_id, "LIN")
        self.assertEqual(req.goal_constraints[0].position_constraints[0].link_name, "tool0")
        self.assertFalse(req.start_state.joint_state.velocity)
        path = RobotTrajectory()
        jt = path.joint_trajectory
        jt.joint_names = UR_JOINTS[::-1]
        jt.points = [JointTrajectoryPoint(positions=start[::-1]) for _ in range(3)]
        self.assertEqual(endpoint(path, start), start)
        jt.points[1].positions[0] = 7.
        with self.assertRaises(ValueError):
            endpoint(path, start)
        jt.points[1].positions[0] = start[-1]
        jt.points[0].positions[0] += .2
        with self.assertRaises(ValueError):
            endpoint(path, start)
