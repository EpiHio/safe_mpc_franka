"""Offline integration tests with actual MPC, Cutter and MVE. No ROS graph."""
import unittest
from pathlib import Path
import yaml
from calibrate_task import POSE_DIR, PAPER_START, read_pose, task_parameters
from real_mpc import RealModel
from types import SimpleNamespace
import numpy as np
from real_mpc import LearningModel, UPRIGHT, rotation_from_wxyz, unpack_correction


class OfflineTest(unittest.TestCase):
    def test_task_frame(self):
        config = yaml.safe_load(Path(__file__).with_name('real_robot.yaml').read_text())
        params = config['/**']['ros__parameters']
        start = read_pose(POSE_DIR / 'start_pose.yaml')
        end = read_pose(POSE_DIR / 'end_pose.yaml')
        for key, value in task_parameters(start, end).items():
            np.testing.assert_allclose(params[key], value, atol=1e-10)
        node = SimpleNamespace(declare_parameter=lambda k, d: SimpleNamespace(value=params.get(k, d)))
        model = RealModel(node)
        state = model.ref.state(start)
        np.testing.assert_allclose(state[:3], PAPER_START, atol=1e-10)
        np.testing.assert_allclose(abs(state[3:] @ UPRIGHT), 1., atol=1e-10)
        np.testing.assert_allclose(model.ref.state(end)[:3], model.target[:3], atol=1e-10)
        np.testing.assert_allclose(model.target[3:], UPRIGHT)
        np.testing.assert_allclose(model.ref.base_rotation.as_matrix(),
                                   [[0, 0, 1], [0, -1, 0], [1, 0, 0]], atol=1e-10)
        twist = model.velocity_base(start, np.array([0., 0., .01, .1, 0., 0.]))
        np.testing.assert_allclose(twist, [.01, 0., 0., 0., 0., .1], atol=1e-10)
        np.testing.assert_allclose(model.direction(start, twist)[2:4, 0], [.1, .1])

    def test_correction(self):
        node = SimpleNamespace(declare_parameter=lambda name, default: SimpleNamespace(value=default))
        model = LearningModel(node)
        matrix = np.eye(4)
        matrix[:3, :3] = rotation_from_wxyz(UPRIGHT).as_matrix()
        matrix[:3, 3] = [0.22, -0.5, 0.48]
        data = np.r_[matrix.T.ravel(), 0., 0., 0.01, 0., 0., 0.]
        pose, twist = unpack_correction(data)
        np.testing.assert_allclose(pose[:3], matrix[:3, 3])
        direction = model.direction(pose, twist)
        np.testing.assert_allclose(direction.ravel(), np.r_[0., 0., .1, np.zeros(117)])
        model.update(data)
        self.assertFalse(np.allclose(model.weights, 1))
        self.assertEqual(len(model.mve.constraint_a), 42)
        self.assertTrue(np.isfinite(model.solve(pose)[1]).all())
        for invalid in (data[:-1], data * np.nan, np.r_[data[:16], np.zeros(6)],
                        np.r_[matrix.ravel(), twist]):
            with self.assertRaises(ValueError):
                model.update(invalid)
        self.assertEqual(len(model.mve.constraint_a), 42)

    def test_tool_offset(self):
        def parameter(name, default):
            if name == 'ee_from_tool':
                default = [0., 0.1, 0., 1., 0., 0., 0.]
            return SimpleNamespace(value=default)
        model = LearningModel(SimpleNamespace(declare_parameter=parameter))
        pose = np.array([0., 0., 0., 1., 0., 0., 0.])
        command = np.array([0., 0., 0., 1., 0., 0.])
        base = model.velocity_base(pose, command)
        np.testing.assert_allclose(base, [0., 0., -.1, 1., 0., 0.])
        np.testing.assert_allclose(model.direction(pose, base)[2:4, 0], [0., 1.])


if __name__ == '__main__':
    unittest.main()
