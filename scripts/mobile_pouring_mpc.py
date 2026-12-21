"""Shared MPC construction for the mobile pouring experiment."""

from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation


IDENTITY_POSE = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]

DT = 0.1
HORIZON = 20
PAPER_START = np.array([0.22, -0.5, 0.48])
UPRIGHT = np.array([0.0, -1.0, 0.0, 1.0]) / np.sqrt(2)
WEIGHT_COUNT = 20


def build_pouring_mpc(*, positive_barrier_slack=False, rbf_x_center=-0.15, rbf_x_half=0.15):
    from Envs.robot_arm import End_Effector_model
    from Solvers.OCsolver import ocsolver_v4
    from utils.RBF import generate_rbf_quat_z

    arm = End_Effector_model(DT)
    mpc = ocsolver_v4("mobile_pouring")
    mpc.set_state_param(7, None, None)
    mpc.set_ctrl_param(6, [-1e10] * 6, [1e10] * 6)
    mpc.set_dyn(arm.get_dyn_f())
    mpc.set_step_cost(arm.get_step_cost_param_sep([0.8, 0, 30, 30, 1, 0.85]))
    mpc.set_term_cost(arm.get_terminal_cost_param([80, 80]))
    features = generate_rbf_quat_z(
        HORIZON, rbf_x_center, rbf_x_half, np.array([1, 0, 0]), 10, 0.1, 1.2, 10,
        bias=-0.8, epsilon_z=9, epsilon_q=1.8, z_factor=0.05, mode="cumulative",
    )
    mpc.set_g(features, gamma=1.5)
    # The public solver uses a logarithmic barrier. The simulation's patched
    # solver also accepts a positive slack variable.
    options = {"positive_barrier_slack": True} if positive_barrier_slack else {}
    mpc.construct_prob(horizon=HORIZON, **options)
    return mpc


def load_pouring_mpc(solver_repo):
    source_path = Path(solver_repo).expanduser()
    if not (source_path / 'Solvers' / 'OCsolver.py').is_file():
        raise ValueError(f'No Solvers/OCsolver.py under {source_path}')
    sys.path.insert(0, str(source_path.resolve()))
    return build_pouring_mpc()


def rotation_from_wxyz(quaternion):
    return Rotation.from_quat(np.roll(quaternion, -1))


class PouringReference:
    """一次试验共用的坐标变换、固定目标和四元数符号约定。"""

    def __init__(self, first_pose, goal_offset, use_calibration, base_pose, tool_pose):
        self.base_translation = base_pose[:3]
        self.base_rotation = rotation_from_wxyz(base_pose[3:])
        self.tool_translation = tool_pose[:3]
        self.tool_rotation = rotation_from_wxyz(tool_pose[3:])
        if not use_calibration:
            self.base_rotation = Rotation.identity()
            self.base_translation = PAPER_START - first_pose[:3]
            self.tool_translation = np.zeros(3)
            first_rotation = rotation_from_wxyz(first_pose[3:])
            self.tool_rotation = first_rotation.inv() * rotation_from_wxyz(UPRIGHT)

        self.previous_quaternion = None
        self.target = self.state(first_pose)
        self.target[:3] += self.base_rotation.apply(goal_offset)

    def state(self, pose):
        ee_rotation = rotation_from_wxyz(pose[3:])
        tool_in_base = pose[:3] + ee_rotation.apply(self.tool_translation)
        position = self.base_rotation.apply(tool_in_base) + self.base_translation
        orientation = self.base_rotation * ee_rotation * self.tool_rotation
        quaternion = np.roll(orientation.as_quat(), 1)
        if self.previous_quaternion is not None and quaternion @ self.previous_quaternion < 0:
            quaternion = -quaternion
        self.previous_quaternion = quaternion
        return np.r_[position, quaternion]

    def velocity_in_base(self, velocity):
        return self.base_rotation.apply(velocity.reshape(2, 3), inverse=True).ravel()


def solve_velocity(mpc, state, weights, target):
    velocity = np.asarray(mpc.control(state[:, None], weights=weights, target_x=target)).reshape(6)
    stats = mpc.solver_func.stats()
    if not stats.get('success', False):
        raise RuntimeError(stats.get('return_status', 'IPOPT failed'))
    if not np.isfinite(velocity).all():
        raise RuntimeError('MPC returned a nonfinite velocity')
    return velocity
