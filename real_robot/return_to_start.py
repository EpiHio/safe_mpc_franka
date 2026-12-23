#!/usr/bin/env python3
"""Plan a return to the taught right-arm EE pose. Preview by default."""
import argparse
from copy import deepcopy
import os
from tempfile import NamedTemporaryFile
import xml.etree.ElementTree as ET
from pathlib import Path
import sys
import time

from action_msgs.msg import GoalStatus
from moveit_msgs.action import ExecuteTrajectory
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from return_states import NAMES, RIGHT, positions, stamp_ns
from ament_index_python.packages import get_package_share_directory
from franka_msgs.msg import FrankaRobotState
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (Constraints, DisplayTrajectory, JointConstraint, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint)
from moveit_msgs.srv import GetMotionPlan, GetStateValidity
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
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



def pose_matrix(pose):
    p, q = pose.position, pose.orientation
    return transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


def read_reference(path, start, state):
    """Never silently replace an existing reference or use it for another tool."""
    if not path.exists():
        return None
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict) or data.get('arm') != 'right_fr3':
        raise ValueError(f'Invalid right-arm reference: {path}')
    for key, expected in [('start', start), ('flange_to_ee', pose_matrix(state.f_t_ee.pose))]:
        value = np.asarray(data.get(key), dtype=float)
        if value.shape != (4, 4) or not np.allclose(value, expected, atol=1e-7, rtol=0):
            raise ValueError(f'{key} changed. Check calibration before using {path}')
    target = data.get('joints')
    if not isinstance(target, dict) or set(target) != set(RIGHT) or not all(
            type(v) in (int, float) and np.isfinite(v) for v in target.values()):
        raise ValueError(f'Invalid joint data: {path}')
    return target


def save_reference(path, start, state):
    data = dict(arm='right_fr3', start=start.tolist(),
                flange_to_ee=pose_matrix(state.f_t_ee.pose).tolist(),
                joints=positions(state.measured_joint_state, RIGHT))
    path.parent.mkdir(parents=True, exist_ok=True)
    # Atomically publish a complete file without overwriting a prior capture.
    with NamedTemporaryFile('w', dir=path.parent) as tmp:
        yaml.safe_dump(data, tmp)
        tmp.flush()
        os.fsync(tmp.fileno())
        os.link(tmp.name, path)


def joint_goal(target):
    return Constraints(joint_constraints=[
        JointConstraint(joint_name=n, position=float(target[n]), weight=1.,
                        tolerance_above=.0005, tolerance_below=.0005)
        for n in RIGHT])


def verify_repeated_start(start, state, target):
    if len(state.measured_joint_state.velocity) != 7 or not all(
            np.isfinite(v) and abs(v) <= .005 for v in state.measured_joint_state.velocity):
        raise ValueError('Right arm has not settled')
    actual = pose_matrix(state.o_t_ee.pose)
    if (np.linalg.norm(start[:3, 3] - actual[:3, 3]) > .002 or
            Rotation.from_matrix(start[:3, :3].T @ actual[:3, :3]).magnitude() > .01):
        raise ValueError('Outside repeatability tolerance (2 mm / 0.01 rad)')
    measured = positions(state.measured_joint_state, RIGHT)
    if target is not None and max(abs(measured[n] - target[n]) for n in RIGHT) > .001:
        raise ValueError('Right joint error exceeds 0.001 rad')
    return measured


def call(node, client, request, timeout=5.):
    if not client.wait_for_service(timeout_sec=3.):
        raise RuntimeError(f'Missing service: {client.srv_name}')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise RuntimeError(f'Timeout: {client.srv_name}')
    return future.result()


def check_model(node, execute):
    params = node.create_client(GetParameters, '/move_group/get_parameters')
    resp = call(node, params, GetParameters.Request(names=[
        'robot_description', 'robot_description_semantic', 'allow_trajectory_execution']))
    robot, semantic, allowed = resp.values
    urdf = ET.fromstring(robot.string_value)
    srdf = ET.fromstring(semantic.string_value)
    required = ['turnk_link', 'trunk_1_link']
    for side in ('left_fr3', 'right_fr3'):
        required.extend(f'{side}_link{i}' for i in range(8))
        required.extend(f'{side}_{part}' for part in ('hand', 'leftfinger', 'rightfinger'))
    missing = [name for name in required if urdf.find(f"./link[@name='{name}']/collision") is None]
    if missing or srdf.find("./group[@name='right_fr3_arm']") is None:
        raise ValueError(f'Need MR1000 dual model. Missing collision links: {missing}. '
                         'Single-arm preview only: --arm fr3')
    if execute and node.get_node_names_and_namespaces().count(('move_group', '/')) != 1:
        raise ValueError('Expected one /move_group node. Check for duplicate launches.')
    if execute and not allowed.bool_value:
        raise ValueError('MoveIt execution is disabled. Preview only.')


def snapshot(node, args, moving=False):
    """Take new samples after every wait, including operator confirmation."""
    dual = args.arm == 'right_fr3'
    state_topic = args.state_topic or (
        ('/right_fr3' if dual else '') + '/franka_robot_state_broadcaster/robot_state')
    topics = {state_topic: FrankaRobotState}
    if dual:
        topics['/return_joint_states'] = JointState
    latest = {}
    subs = [node.create_subscription(cls, name, lambda m, n=name: latest.update({n: m}),
                                     qos_profile_sensor_data) for name, cls in topics.items()]
    try:
        deadline = time.monotonic() + (0.5 if moving else 5.)
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            now = node.get_clock().now().nanoseconds
            if all(n in latest and stamp_ns(latest[n]) > 0 and
                   0 <= now - stamp_ns(latest[n]) <= 300_000_000 for n in topics):
                state = latest[state_topic]
                if not dual:
                    return state, None
                joints = latest['/return_joint_states']
                values = positions(joints, NAMES)
                measured = positions(state.measured_joint_state, RIGHT)
                if moving or all(abs(values[n] - measured[n]) <= .005 for n in RIGHT):
                    return state, joints
        raise RuntimeError(f'Need fresh, matching data on {list(topics)}. Check drivers and timestamps.')
    finally:
        for sub in subs:
            node.destroy_subscription(sub)


def check_path(trajectory, initial):
    path = trajectory.joint_trajectory
    names = list(path.joint_names)
    if (not path.points or len(names) != 7 or set(names) != set(initial)
            or trajectory.multi_dof_joint_trajectory.points):
        raise ValueError('Expected a nonempty trajectory for only the right seven joints')
    previous = -1.
    for point in path.points:
        t = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
        if t < 0 or t <= previous or len(point.positions) != 7:
            raise ValueError('Invalid trajectory positions or timing')
        for field in (point.positions, point.velocities, point.accelerations, point.effort):
            if len(field) not in (0, 7) or not np.isfinite(field).all():
                raise ValueError('Malformed trajectory point')
        previous = t
    for n, q in zip(names, path.points[0].positions):
        if abs(q - initial[n]) > .005:
            raise ValueError(f'Plan starts away from measured {n}')
    return previous


def validate_scene(node, plan, path):
    # Check all groups including the stationary arm, preserving scene attachments.
    client = node.create_client(GetStateValidity, '/check_state_validity')
    req = GetStateValidity.Request()
    req.robot_state = deepcopy(plan.start_state)
    joints = req.robot_state.joint_state
    indices = [joints.name.index(n) for n in path.joint_names]
    for i, point in enumerate(path.points):
        for index, value in zip(indices, point.positions):
            joints.position[index] = value
        if i == len(path.points) - 1:
            req.constraints = plan.goal_constraints[0]
        response = call(node, client, req, timeout=2.)
        if not response.valid:
            pairs = [(c.contact_body_1, c.contact_body_2) for c in response.contacts[:3]]
            raise ValueError(f'Invalid waypoint {i}, collision pairs {pairs}. Check scene and goal.')


def check_drift(old, new, stationary_only=False):
    before, after = positions(old, NAMES), positions(new, NAMES)
    for name in NAMES:
        if stationary_only and name in RIGHT:
            continue
        tolerance = .001 if 'finger' in name else .005
        if abs(before[name] - after[name]) > tolerance:
            raise ValueError(f'{name} moved since planning. Replan.')


def execute_plan(node, args, plan, trajectory, duration, state):
    if duration <= 0 or node.count_subscribers('/display_planned_path') == 0:
        raise ValueError('Need a timed plan and an RViz subscriber before execution')
    if not sys.stdin.isatty():
        raise ValueError('Execution requires an interactive terminal')
    action = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
    if not action.wait_for_server(timeout_sec=3.):
        raise RuntimeError('MoveIt execution server unavailable')
    print('仅限已验证侧装和负载、空夹爪、底盘及左臂静止、现场无障碍、急停可用。')
    if input('确认已检查本次 RViz 轨迹，输入 RETURN RIGHT 执行，其他输入取消：') != 'RETURN RIGHT':
        node.get_logger().info('Cancelled before execution')
        return
    check_model(node, True)
    validate_scene(node, plan, trajectory.joint_trajectory)
    current, joints = snapshot(node, args)
    check_drift(plan.start_state.joint_state, joints)
    check_path(trajectory, positions(joints, RIGHT))
    if any(abs(v) > .01 or not np.isfinite(v) for v in current.measured_joint_state.velocity) or len(current.measured_joint_state.velocity) != 7:
        raise ValueError('Need seven measured velocities and a stationary right arm')
    if state.f_t_ee.pose != current.f_t_ee.pose:
        raise ValueError('EE configuration changed')
    if node.count_publishers('/return_joint_states') != 1:
        raise RuntimeError('Expected exactly one measured state relay')
    if node.count_publishers('/velocity_command'):
        raise RuntimeError('A velocity command publisher is active')
    if node.count_subscribers('/display_planned_path') == 0:
        raise RuntimeError('Preview subscriber disconnected')
    accepted = action.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory))
    rclpy.spin_until_future_complete(node, accepted, timeout_sec=5.)
    if not accepted.done():
        raise RuntimeError('No acknowledgement. Motion status unknown. Check robot immediately.')
    handle = accepted.result()
    if not handle.accepted:
        raise RuntimeError('Execution rejected by MoveIt')
    result = handle.get_result_async()
    try:
        deadline = time.monotonic() + 2 * duration + 5
        while not result.done():
            if time.monotonic() > deadline:
                raise RuntimeError('Execution timeout')
            _, live = snapshot(node, args, moving=True)
            check_drift(joints, live, stationary_only=True)
            if node.count_publishers('/velocity_command'):
                raise RuntimeError('Velocity command publisher appeared during execution')
        status = result.result()
        if status.status != GoalStatus.STATUS_SUCCEEDED or status.result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'Execution failed: {status.result.error_code.val}')
        return True
    finally:
        if not result.done() and rclpy.ok():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=2.)
            node.get_logger().error('Cancellation requested. Verify physical stop immediately.')


def report_error(node, start, state):
    p = state.o_t_ee.pose.position
    q = state.o_t_ee.pose.orientation
    actual = transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
    error = np.linalg.norm(start[:3, 3] - actual[:3, 3])
    angle = Rotation.from_matrix(start[:3, :3].T @ actual[:3, :3]).magnitude()
    node.get_logger().info(f'EE error: {error * 1000:.2f} mm, {np.degrees(angle):.2f} deg')
    if error > .005 or angle > .02:
        raise RuntimeError('Controller finished outside verification tolerance. No automatic retry.')


def run(node, args, start):
    dual = args.arm == 'right_fr3'
    if dual:
        check_model(node, args.execute)
    elif args.execute:
        raise ValueError('Single-arm mode is preview only')
    pub = node.create_publisher(DisplayTrajectory, '/display_planned_path',
                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client = node.create_client(GetMotionPlan, args.service)
    state, joints = snapshot(node, args)
    request = make_request(start, state, args.arm)
    plan = request.motion_plan_request
    initial = positions(plan.start_state.joint_state, list(plan.start_state.joint_state.name))
    if dual:
        plan.start_state.joint_state = joints
        initial = positions(joints, RIGHT)
    target = None
    if args.repeatable:
        target = read_reference(args.reference, start, state)
        pose_goal = plan.goal_constraints[0]
        pose_goal.position_constraints[0].constraint_region.primitives[0].dimensions = [.001]
        oc = pose_goal.orientation_constraints[0]
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = .004
        if target is None:
            node.get_logger().info('First return: using taught EE pose. Capture only after verified arrival.')
        else:
            node.get_logger().info(f'Using saved right-arm joints: {args.reference}')
            plan.goal_constraints = [joint_goal(target)]
    result = call(node, client, request, timeout=12.).motion_plan_response
    if target is not None:
        # Check both conditions on the final waypoint. Separate goals would mean OR.
        pose_goal.joint_constraints = joint_goal(target).joint_constraints
        plan.goal_constraints = [pose_goal]
    if result.error_code.val != MoveItErrorCodes.SUCCESS:
        raise RuntimeError(f'MoveIt planning failed for {plan.group_name}: {result.error_code.val}')
    trajectory = result.trajectory
    duration = check_path(trajectory, initial)
    path = trajectory.joint_trajectory
    if dual:
        validate_scene(node, plan, path)
    pub.publish(DisplayTrajectory(trajectory_start=result.trajectory_start, trajectory=[trajectory]))
    node.get_logger().info(f'{plan.group_name}: {len(path.points)} waypoints, {duration:.2f} s. RViz preview.')
    if args.execute:
        if execute_plan(node, args, plan, trajectory, duration, state):
            final, _ = snapshot(node, args)
            report_error(node, start, final)
            if args.repeatable:
                measured = verify_repeated_start(start, final, target)
                for _ in range(4):
                    time.sleep(.05)
                    sample, _ = snapshot(node, args)
                    verify_repeated_start(start, sample, measured)
                    verify_repeated_start(start, sample, target)
                    if sample.f_t_ee.pose != state.f_t_ee.pose:
                        raise ValueError('Tool changed during return')
                if target is None:
                    save_reference(args.reference, start, final)
                    node.get_logger().info(f'Saved measured joints to {args.reference}')
                else:
                    error = max(abs(measured[n] - target[n]) for n in RIGHT)
                    node.get_logger().info(f'Maximum joint error: {error:.6f} rad')
    else:
        node.get_logger().info('Preview only. No execution.')
        deadline = time.monotonic() + 3
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pose', type=Path, help='Taught PoseStamped YAML')
    parser.add_argument('--arm', choices=['right_fr3', 'fr3'], default='right_fr3')
    parser.add_argument('--state-topic')
    parser.add_argument('--service', default='/plan_kinematic_path')
    parser.add_argument('--execute', action='store_true', help='Dual model only, confirm after preview')
    parser.add_argument('--repeatable', action='store_true',
                        help='Capture measured joints after first successful return and reuse them')
    parser.add_argument('--reference', type=Path,
                        help='Joint reference file (default: package pose/right_start.yaml)')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if args.repeatable and args.arm != 'right_fr3':
        parser.error('--repeatable requires the dual-arm model')
    if args.execute and (args.arm != 'right_fr3' or args.service != '/plan_kinematic_path'):
        parser.error('Execution requires the dual model and standard planning service')
    pose_dir = Path(get_package_share_directory('safe_mpc_franka')) / 'pose'
    path = args.pose or pose_dir / 'start_pose.yaml'
    if args.repeatable and args.reference is None:
        args.reference = (pose_dir / 'right_start.yaml').resolve()
        if not args.reference.is_file():
            parser.error(f'Missing installed joint reference: {args.reference}. Rebuild safe_mpc_franka.')
    try:
        start = read_start(path)
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
        parser.error(f'{path}: {exc}')
    # Keep the ROS context alive on Ctrl+C so the action can be cancelled.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('return_to_start')
    try:
        run(node, args, start)
    except (RuntimeError, ValueError, ET.ParseError, EOFError, OSError, yaml.YAMLError, TypeError) as exc:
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
