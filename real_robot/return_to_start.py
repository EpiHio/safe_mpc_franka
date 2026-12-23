#!/usr/bin/env python3
"""Preview a right-arm return to the taught Franka EE pose. Planning only."""
import argparse
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_share_directory
from franka_msgs.msg import FrankaRobotState
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (Constraints, DisplayTrajectory, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint)
from moveit_msgs.srv import GetMotionPlan
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from scipy.spatial.transform import Rotation
from shape_msgs.msg import SolidPrimitive
import yaml


def transform(xyz, xyzw):
    if not np.isfinite([*xyz, *xyzw]).all() or abs(np.linalg.norm(xyzw) - 1) > 1e-3:
        raise ValueError('Invalid position or non-unit quaternion')
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(xyzw).as_matrix()
    matrix[:3, 3] = xyz
    return matrix


def read_start(path):
    with path.open() as stream:
        docs = [doc for doc in yaml.safe_load_all(stream) if doc is not None]
    if len(docs) != 1 or docs[0]['header']['frame_id'] != 'base':
        raise ValueError('Expected one right-arm PoseStamped in frame base')
    pose = docs[0]['pose']
    return transform([float(pose['position'][k]) for k in 'xyz'],
                     [float(pose['orientation'][k]) for k in 'xyzw'])


def flange_goal(start, offset):
    # O_T_EE = O_T_F @ F_T_EE. Express the flange goal in arm link0.
    p, q = offset.position, offset.orientation
    target = start @ np.linalg.inv(transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w]))
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = target[:3, 3].tolist()
    q = pose.orientation
    q.x, q.y, q.z, q.w = Rotation.from_matrix(target[:3, :3]).as_quat().tolist()
    return pose


def make_request(start, state, arm):
    measured = state.measured_joint_state
    names = [f'{arm}_joint{i}' for i in range(1, 8)]
    # The standalone right-arm broadcaster uses fr3_joint*, the dual URDF uses right_fr3_joint*.
    positions = dict(zip(measured.name, measured.position))
    source = names if set(positions) == set(names) else [f'fr3_joint{i}' for i in range(1, 8)]
    if (len(measured.name) != 7 or len(measured.position) != 7 or
            set(positions) != set(source) or not np.isfinite(measured.position).all()):
        raise ValueError(f'Expected seven right-arm joints, got {measured.name}')
    pose = flange_goal(start, state.f_t_ee.pose)
    pc = PositionConstraint()
    oc = OrientationConstraint()
    for constraint in (pc, oc):
        constraint.header.frame_id = f'{arm}_link0'
        constraint.link_name = f'{arm}_link8'
        constraint.weight = 1.0
    sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.002])
    pc.constraint_region.primitives = [sphere]
    pc.constraint_region.primitive_poses = [pose]
    oc.orientation = pose.orientation
    oc.absolute_x_axis_tolerance = 0.01
    oc.absolute_y_axis_tolerance = 0.01
    oc.absolute_z_axis_tolerance = 0.01

    request = GetMotionPlan.Request()
    plan = request.motion_plan_request
    plan.group_name = f'{arm}_arm'
    plan.start_state.is_diff = True
    plan.start_state.joint_state.name = names
    plan.start_state.joint_state.position = [positions[n] for n in source]
    plan.goal_constraints = [Constraints(position_constraints=[pc], orientation_constraints=[oc])]
    plan.num_planning_attempts = 3
    plan.allowed_planning_time = 5.0
    plan.max_velocity_scaling_factor = 0.1
    plan.max_acceleration_scaling_factor = 0.1
    return request


def preview(node, args, start):
    client = node.create_client(GetMotionPlan, args.service)
    pub = node.create_publisher(DisplayTrajectory, '/display_planned_path',
                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError(f'MoveIt service unavailable: {args.service}. Check move_group.')
    states = []
    sub = node.create_subscription(FrankaRobotState, args.state_topic, states.append,
                                   qos_profile_sensor_data)
    deadline = time.monotonic() + 5
    while not states and time.monotonic() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    if not states:
        raise RuntimeError(f'No FrankaRobotState on {args.state_topic}')
    state = states[-1]
    stamp = state.header.stamp
    age = (node.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) / 1e9
    if not 0 <= age <= 0.5 or not (stamp.sec or stamp.nanosec):
        raise RuntimeError(f'Invalid robot state age: {age:.3f} s. Check clocks.')
    request = make_request(start, state, args.arm)
    plan = request.motion_plan_request
    node.get_logger().info(f'Planning only: {plan.group_name}, {args.state_topic}')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=12.0)
    if not future.done():
        raise RuntimeError('MoveIt planning timed out')
    result = future.result().motion_plan_response
    if result.error_code.val != MoveItErrorCodes.SUCCESS:
        raise RuntimeError(f'MoveIt planning failed: {result.error_code.val}')
    path = result.trajectory.joint_trajectory
    if not path.points or set(path.joint_names) != set(plan.start_state.joint_state.name):
        raise RuntimeError('Empty trajectory or unexpected joints')
    display = DisplayTrajectory(trajectory_start=result.trajectory_start, trajectory=[result.trajectory])
    pub.publish(display)
    node.get_logger().info(f'{len(path.points)} points on /display_planned_path. No execution.')
    # Retain the transient-local publisher briefly for RViz discovery.
    deadline = time.monotonic() + 3
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pose', type=Path, help='Taught PoseStamped YAML (default: pose/start_pose.yaml)')
    parser.add_argument('--arm', choices=['right_fr3', 'fr3'], default='right_fr3')
    parser.add_argument('--state-topic', default='/franka_robot_state_broadcaster/robot_state')
    parser.add_argument('--service', default='/plan_kinematic_path')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    path = args.pose or Path(get_package_share_directory('safe_mpc_franka')) / 'pose/start_pose.yaml'
    try:
        start = read_start(path)
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
        parser.error(f'{path}: {exc}')
    rclpy.init()
    node = Node('return_to_start')
    try:
        preview(node, args, start)
    except (RuntimeError, ValueError) as exc:
        node.get_logger().error(str(exc))
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
