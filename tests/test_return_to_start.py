"""Run with ROS sourced. All service and action calls are mocked."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
from tempfile import TemporaryDirectory
import sys
import unittest
from unittest.mock import MagicMock, patch

from franka_msgs.msg import FrankaRobotState
from moveit_msgs.msg import RobotTrajectory
import numpy as np
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT / 'real_robot'))

import return_to_start as rt
from return_states import ARM, FINGERS, NAMES, RIGHT, merge, positions


class ReturnTest(unittest.TestCase):
    def setUp(self):
        self.state = FrankaRobotState()
        self.state.measured_joint_state.velocity = [0.] * 7
        self.state.measured_joint_state.name = RIGHT.copy()
        self.state.measured_joint_state.position = [0.] * 7
        self.state.f_t_ee.pose.position.z = .12
        self.state.f_t_ee.pose.orientation.w = 1.
        self.start = rt.read_start(PACKAGE_ROOT / 'pose/start_pose.yaml')
        self.plan = rt.make_request(self.start, self.state, 'right_fr3').motion_plan_request
        self.samples = {}
        for side in ARM:
            for key, names in [(side, ARM[side]), (side + '_gripper', FINGERS[side])]:
                msg = JointState(name=names, position=[0.] * len(names))
                msg.header.stamp.sec = 1
                self.samples[key] = msg
        self.joints = merge(self.samples, 10**9)
        self.plan.start_state.joint_state = self.joints
        self.traj = RobotTrajectory()
        self.path = self.traj.joint_trajectory
        self.path.joint_names = RIGHT.copy()
        for i in range(2):
            point = JointTrajectoryPoint(positions=[.01 * i] * 7)
            point.time_from_start.sec = i
            self.path.points.append(point)

    def test_reference_roundtrip(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'target.yaml'
            self.assertIsNone(rt.read_reference(path, self.start, self.state))
            self.state.measured_joint_state.name = RIGHT[::-1]
            self.state.measured_joint_state.position = [i / 10 for i in range(7)]
            rt.save_reference(path, self.start, self.state)
            with self.assertRaises(FileExistsError):
                rt.save_reference(path, self.start, self.state)
            target = rt.read_reference(path, self.start, self.state)
            goal = rt.joint_goal(target)
            self.assertEqual([c.joint_name for c in goal.joint_constraints], RIGHT)
            self.assertAlmostEqual(goal.joint_constraints[0].position, .6)
            with self.assertRaises(ValueError):
                rt.read_reference(path, np.eye(4), self.state)
            self.state.f_t_ee.pose.position.z += .01
            with self.assertRaises(ValueError):
                rt.read_reference(path, self.start, self.state)

    def test_repeatability(self):
        state = self.state
        state.o_t_ee.pose.orientation.w = 1.
        target = rt.verify_repeated_start(np.eye(4), state, None)
        state.measured_joint_state.position[0] = .002
        with self.assertRaises(ValueError):
            rt.verify_repeated_start(np.eye(4), state, target)
        state.measured_joint_state.position[0] = 0.
        state.o_t_ee.pose.position.x = .003
        with self.assertRaises(ValueError):
            rt.verify_repeated_start(np.eye(4), state, target)
        state.o_t_ee.pose.position.x = 0.
        state.measured_joint_state.velocity[2] = .1
        with self.assertRaises(ValueError):
            rt.verify_repeated_start(np.eye(4), state, None)

    def test_offset(self):
        pc = self.plan.goal_constraints[0].position_constraints[0]
        self.assertEqual(pc.link_name, 'right_fr3_link8')
        self.assertEqual(pc.header.frame_id, 'right_fr3_link0')
        p = pc.constraint_region.primitive_poses[0].position
        np.testing.assert_allclose([p.x, p.y, p.z], self.start[:3, 3] - .12 * self.start[:3, 2])

    def test_missing_or_stale(self):
        self.assertEqual(set(positions(self.joints, NAMES)), set(NAMES))
        with self.assertRaises(ValueError):
            merge(self.samples, 2 * 10**9)
        del self.samples['left_fr3_gripper']
        with self.assertRaises(ValueError):
            merge(self.samples, 10**9)

    def test_motion_of_left_arm(self):
        changed = deepcopy(self.joints)
        changed.position[0] = .1
        with self.assertRaises(ValueError):
            rt.check_drift(self.joints, changed, stationary_only=True)

    def test_reject_bad_paths(self):
        initial = positions(self.joints, RIGHT)
        self.assertEqual(rt.check_path(self.traj, initial), 1.)
        for name, value in [('positions', [float('nan')] * 7), ('positions', [.1] * 7)]:
            setattr(self.path.points[0], name, value)
            with self.assertRaises(ValueError):
                rt.check_path(self.traj, initial)
        self.path.points[0].positions = [0.] * 7
        self.path.joint_names[0] = 'left_fr3_joint1'
        with self.assertRaises(ValueError):
            rt.check_path(self.traj, initial)

    @patch.object(rt, 'call')
    def test_collision(self, call):
        call.return_value = SimpleNamespace(valid=False, contacts=[])
        with self.assertRaises(ValueError):
            rt.validate_scene(MagicMock(), self.plan, self.path)

    @patch.object(rt, 'ActionClient')
    @patch.object(rt.sys.stdin, 'isatty', return_value=True)
    @patch('builtins.input', return_value='no')
    def test_operator_cancel(self, prompt, tty, client):
        rt.execute_plan(MagicMock(), None, self.plan, self.traj, 1., self.state)
        client.return_value.send_goal_async.assert_not_called()

    @patch.object(rt, 'ActionClient')
    @patch.object(rt.sys.stdin, 'isatty', return_value=True)
    @patch('builtins.input', return_value='RETURN RIGHT')
    @patch.object(rt, 'validate_scene')
    @patch.object(rt.rclpy, 'spin_until_future_complete')
    @patch.object(rt.rclpy, 'ok', return_value=True)
    @patch.object(rt, 'check_model')
    @patch.object(rt, 'snapshot')
    def test_cancel_on_loss(self, snapshot, model, ok, spin, validate, prompt, tty, client):
        node = MagicMock()
        node.count_publishers.side_effect = [1, 0]
        snapshot.side_effect = [(self.state, self.joints), RuntimeError('sensor loss')]
        action = client.return_value
        handle = action.send_goal_async.return_value.result.return_value
        handle.get_result_async.return_value.done.return_value = False
        with self.assertRaisesRegex(RuntimeError, 'sensor loss'):
            rt.execute_plan(node, None, self.plan, self.traj, 1., self.state)
        handle.cancel_goal_async.assert_called_once()
        self.assertIs(action.send_goal_async.call_args.args[0].trajectory, self.traj)


if __name__ == '__main__':
    unittest.main()
