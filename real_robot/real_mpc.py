"""Shared real-arm model and frame conventions. No ROS imports."""
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

# Source checkout and ament --symlink-install both need the sibling scripts.
scripts = Path(__file__).resolve().parents[1] / 'scripts'
if scripts.is_dir():
    sys.path.insert(0, str(scripts))

from mobile_pouring_mpc import (
    HORIZON, IDENTITY_POSE, UPRIGHT, WEIGHT_COUNT, PouringReference,
    build_pouring_mpc, rotation_from_wxyz, solve_velocity,
)


def vector(data, size):
    values = np.asarray(data, dtype=float)
    if values.shape != (size,) or not np.isfinite(values).all():
        raise ValueError(f'Expected {size} finite values')
    return values


def pose_param(node, name, default):
    pose = vector(node.declare_parameter(name, list(default)).value, 7).copy()
    norm = np.linalg.norm(pose[3:])
    if not np.isfinite(norm) or norm < 1e-8:
        raise ValueError(f'Invalid quaternion in {name}')
    pose[3:] /= norm
    return pose


def unpack_correction(data):
    values = vector(data, 22)
    transform = values[:16].reshape(4, 4, order='F')
    rotation = transform[:3, :3]
    if not (np.allclose(transform[3], [0, 0, 0, 1], atol=1e-6)
            and np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4)
            and np.linalg.det(rotation) > 0):
        raise ValueError('Invalid column-major T_base_ee')
    q = np.roll(Rotation.from_matrix(rotation).as_quat(), 1)
    return np.r_[transform[:3, 3], q], values[16:]


def task_reference(node):
    base = pose_param(node, 'mpc_from_base', IDENTITY_POSE)
    tool = pose_param(node, 'ee_from_tool', IDENTITY_POSE)
    return PouringReference(np.array(IDENTITY_POSE), np.zeros(3), True, base, tool)


def ee_twist_in_base(ref, pose, velocity):
    # v_tool = v_ee + omega x (p_tool - p_ee)
    twist = ref.velocity_in_base(velocity)
    offset = rotation_from_wxyz(pose[3:]).apply(ref.tool_translation)
    twist[:3] -= np.cross(twist[3:], offset)
    return vector(twist, 6)


class RealModel:
    def __init__(self, node):
        default_repo = Path.home() / 'Safe-MPC-Alignment'
        repo = Path(node.declare_parameter('solver_repo', str(default_repo)).value).expanduser()
        if not (repo / 'Solvers/OCsolver.py').is_file():
            raise ValueError(f'Check solver_repo: {repo}')
        sys.path.insert(0, str(repo.resolve()))
        self.ref = task_reference(node)
        self.target = pose_param(node, 'target_mpc', np.r_[[-0.65, -0.5, 0.5], UPRIGHT].tolist())
        self.weights = np.ones(WEIGHT_COUNT)
        center = node.declare_parameter('rbf_x_center', 0.007770610303).value
        half = node.declare_parameter('rbf_x_half', 0.10).value
        if not np.isfinite([center, half]).all() or half <= 0:
            raise ValueError('Expected finite RBF center and positive finite half-width')
        self.mpc = build_pouring_mpc(positive_barrier_slack=True,
                                     rbf_x_center=center, rbf_x_half=half)

    def solve(self, pose):
        state = self.ref.state(pose)
        velocity = solve_velocity(self.mpc, state, self.weights, self.target)
        return state, velocity

    def velocity_base(self, pose, velocity):
        return ee_twist_in_base(self.ref, pose, velocity)

    def direction(self, pose, correction):
        offset = rotation_from_wxyz(pose[3:]).apply(self.ref.tool_translation)
        linear = correction[:3] + np.cross(correction[3:], offset)
        v, w = self.ref.base_rotation.apply([linear, correction[3:]])
        direction = np.zeros((6 * HORIZON, 1))
        direction[2:4, 0] = [10 * v[2], w[0]]
        if not np.isfinite(direction).all() or np.linalg.norm(direction) < 1e-10:
            raise ValueError('No usable z or roll correction')
        return direction


class LearningModel(RealModel):
    def __init__(self, node):
        super().__init__(node)
        from Solvers.Cutter import cutter_v4
        from Solvers.MVEsolver import mvesolver
        self.cutter = cutter_v4('arm cut')
        self.cutter.from_controller(self.mpc)
        self.cutter.construct_graph(horizon=HORIZON)
        self.mve = mvesolver('arm_mve', WEIGHT_COUNT)
        self.mve.set_init_constraint(-3 * self.weights, 5 * self.weights)

    def update(self, data):
        from copy import deepcopy
        pose, correction = unpack_correction(data)
        direction = self.direction(pose, correction)
        state, _ = self.solve(pose)
        h, b, h_phi, b_phi = self.cutter.calc_planes(
            self.weights, state[:, None], self.mpc.opt_traj, direction, self.target)
        # Commit both cuts together only after a successful solve.
        candidate = deepcopy(self.mve)
        for normal, bound in ((h, b), (h_phi, b_phi)):
            candidate.add_constraint(vector(np.asarray(normal).ravel(), WEIGHT_COUNT),
                                     vector(np.asarray(bound).ravel(), 1)[0])
        weights, _ = candidate.solve()
        weights = vector(weights, WEIGHT_COUNT)
        if (weights < -3.00001).any() or (weights > 5.00001).any():
            raise ValueError('MVE center outside initial bounds')
        self.mve, self.weights = candidate, weights
