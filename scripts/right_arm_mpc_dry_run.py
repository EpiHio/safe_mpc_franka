#!/usr/bin/python3
"""用右臂位姿求解倒水MPC并记录结果。"""

from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from mobile_pouring_mpc import (
    IDENTITY_POSE, WEIGHT_COUNT, PouringReference, load_pouring_mpc, solve_velocity,
)
from right_arm_state_reader import RightArmStateReader


def read_vector(node, name, default):
    value = np.asarray(node.declare_parameter(name, default).value, dtype=float)
    if value.shape != (len(default),) or not np.isfinite(value).all():
        raise ValueError(f'{name} must contain {len(default)} finite numbers')
    return value


class RightArmMpcDryRun(RightArmStateReader):
    def __init__(self):
        super().__init__('right_arm_mpc_dry_run', enable_reporting=False)
        period = self.declare_parameter('solve_period', 0.5).value
        if not np.isfinite(period) or period <= 0:
            raise ValueError('solve_period must be finite and positive')
        self.solve_period = period

        self.goal_offset = read_vector(self, 'goal_offset_base', [0.01, 0.0, 0.0])
        distance = np.linalg.norm(self.goal_offset)
        if not np.isfinite(distance) or distance == 0:
            raise ValueError('goal_offset_base must have finite, nonzero length')
        self.goal_direction = self.goal_offset / distance #归一化目标方向

        self.use_calibration = self.declare_parameter('use_calibration', False).value
        # Poses are [metres, wxyz]. T_mpc_tool = T_mpc_base T_base_ee T_ee_tool.
        self.base_pose = read_vector(self, 'mpc_from_base', IDENTITY_POSE)
        self.tool_pose = read_vector(self, 'ee_from_tool', IDENTITY_POSE)
        if not np.linalg.norm(self.base_pose[3:]) or not np.linalg.norm(self.tool_pose[3:]):
            raise ValueError('Calibration quaternions must be nonzero')

        default_path = str(Path.home() / 'Safe-MPC-Alignment')
        self.mpc = load_pouring_mpc(self.declare_parameter('solver_repo', default_path).value)
        self.weights = np.ones(WEIGHT_COUNT)
        self.reference = None
        self.input_frame = None
        self.last_receive_time = None
        self.solve_timer = self.create_timer(period, self.solve_latest_pose)

    def solve_latest_pose(self):
        pose = self.get_state()
        if pose is None or not self.pose_frame:
            self.get_logger().warn('Waiting for a fresh, framed pose', throttle_duration_sec=5.0)
            return
        if self.pose_receive_time == self.last_receive_time:
            return
        self.last_receive_time = self.pose_receive_time

        if self.reference is None:
            self.input_frame = self.pose_frame
            self.reference = PouringReference(
                pose, self.goal_offset, self.use_calibration, self.base_pose, self.tool_pose)
            mode = 'calibrated' if self.use_calibration else 'relative first pose'
            self.get_logger().info(f'Reference mode={mode}, input frame={self.input_frame!r}')
        if self.pose_frame != self.input_frame:
            self.get_logger().warn('Pose reference frame changed; skipping solve',
                                   throttle_duration_sec=5.0)
            return

        state = self.reference.state(pose)
        target = self.reference.target
        start = time.perf_counter()
        try:
            velocity = solve_velocity(self.mpc, state, self.weights, target)
        except Exception as exc:
            # Upstream can raise a plain Exception for a rejected trajectory.
            self.mpc.reset_warmstart()
            elapsed_ms = (time.perf_counter() - start) * 1000
            self.get_logger().error(f'MPC solve failed ({elapsed_ms:.1f} ms) | {exc}')
            return
        elapsed_ms = (time.perf_counter() - start) * 1000

        velocity_base = self.reference.velocity_in_base(velocity)
        along_goal = float(velocity_base[:3] @ self.goal_direction)
        stamp = self.pose_stamp
        self.get_logger().info(
            f'stamp={stamp.sec}.{stamp.nanosec:09d} solve_ms={elapsed_ms:.1f} '
            f'x_mpc={state.round(6).tolist()} target_mpc={target.round(6).tolist()} '
            f'u_base={velocity_base.ravel().round(6).tolist()} along_goal_m_s={along_goal:.6f}'
        )
        if elapsed_ms > self.solve_period * 1000:
            self.get_logger().warn('MPC solve exceeded solve_period')


def main():
    rclpy.init()
    node = None
    try:
        node = RightArmMpcDryRun()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ImportError, ValueError) as exc:
        print(f'Cannot start right_arm_mpc_dry_run: {exc}', file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
