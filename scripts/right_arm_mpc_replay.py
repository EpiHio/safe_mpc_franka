#!/usr/bin/env python3
"""从 ROS 2 bag 离线读取 PoseStamped，逐帧求解倒水 MPC 并保存轨迹。"""

import argparse
from datetime import datetime
from pathlib import Path
import sys
import time

import numpy as np

from mobile_pouring_mpc import (
    DT, HORIZON, IDENTITY_POSE, WEIGHT_COUNT, PouringReference,
    load_pouring_mpc, solve_velocity,
)

POSE_TYPE = 'geometry_msgs/msg/PoseStamped'
DEFAULT_TOPIC = '/franka_robot_state_broadcaster/current_pose'


def read_messages(path, topic):
    """优先用 ROS 2 自带的读包接口，独立 Python 环境可用 rosbags。"""
    try:
        import rosbag2_py
        from geometry_msgs.msg import PoseStamped
        from rclpy.serialization import deserialize_message
    except ImportError:
        from rosbags.highlevel import AnyReader
        from rosbags.typesys import Stores, get_typestore

        with AnyReader([path], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as bag:
            connections = [c for c in bag.connections if c.topic == topic and c.msgtype == POSE_TYPE]
            if not connections:
                raise ValueError(f'找不到 {topic} ({POSE_TYPE})，请检查 --topic')
            for connection, _, raw in bag.messages(connections=connections):
                yield bag.deserialize(raw, connection.msgtype)
        return

    import yaml

    metadata = yaml.safe_load((path / 'metadata.yaml').read_text())
    storage = metadata['rosbag2_bagfile_information']['storage_identifier']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    if not any(t.name == topic and t.type == POSE_TYPE for t in reader.get_all_topics_and_types()):
        raise ValueError(f'找不到 {topic} ({POSE_TYPE})，请检查 --topic')
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    while reader.has_next():
        _, raw, _ = reader.read_next()
        yield deserialize_message(raw, PoseStamped)


def sample_poses(messages, period_ns):
    # 以首帧时间为基准，在每个时间窗口取第一帧，避免采样间隔累计漂移。
    samples = []
    frame = None
    invalid = 0
    for msg in messages:
        stamp = msg.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        p, q = msg.pose.position, msg.pose.orientation
        pose = np.array([p.x, p.y, p.z, q.w, q.x, q.y, q.z], dtype=float)
        norm = np.linalg.norm(pose[3:])
        if not msg.header.frame_id or not np.isfinite(pose).all() or norm < 1e-8:
            invalid += 1
            continue
        if frame is None:
            frame = msg.header.frame_id
        if frame != msg.header.frame_id:
            raise ValueError(f'位姿参考系发生变化：{frame} -> {msg.header.frame_id}')
        pose[3:] /= norm
        samples.append((ns, pose))
    if not samples:
        raise ValueError('录包中没有带参考系的有效位姿')
    samples.sort(key=lambda item: item[0])
    origin = samples[0][0]
    if len(samples) > 1 and samples[-1][0] == origin:
        raise ValueError('所有位姿的 header.stamp 相同，无法按时间采样')
    selected = []
    previous_window = -1
    for ns, pose in samples:
        window = (ns - origin) // period_ns
        if window != previous_window:
            selected.append((ns, pose))
            previous_window = window
    print(f'参考系 {frame}，有效 {len(samples)} 帧，跳过无效 {invalid} 帧，试算 {len(selected)} 帧')
    return frame, selected


def replay(mpc, samples, reference, weights):
    count = len(samples)
    states = np.empty((count, 7))
    predicted = np.full((count, HORIZON + 1, 7), np.nan)
    controls = np.full((count, HORIZON, 6), np.nan)
    velocity_base = np.full((count, 6), np.nan)
    elapsed = np.empty(count)
    success = np.zeros(count, dtype=bool)
    errors = []
    for i, (stamp, pose) in enumerate(samples):
        state = reference.state(pose)
        states[i] = state
        start = time.perf_counter()
        try:
            velocity = solve_velocity(mpc, state, weights, reference.target)
        except Exception as exc:
            # 上游求解器也会用普通 Exception 拒绝违反约束的轨迹。
            elapsed[i] = (time.perf_counter() - start) * 1000
            mpc.reset_warmstart()
            errors.append(f'{type(exc).__name__}: {exc}')
            print(f'{stamp} ns 求解失败：{errors[-1]}', file=sys.stderr)
            continue
        elapsed[i] = (time.perf_counter() - start) * 1000

        # ocsolver_v4 的 opt_traj 按 x0, u0, x1, ..., u19, x20 排列。
        plan = np.asarray(mpc.opt_traj, dtype=float).ravel()
        if plan.size != 7 + HORIZON * 13 or not np.allclose(plan[:7], state):
            raise ValueError('opt_traj 与预期的 ocsolver_v4 轨迹格式不一致')
        if not np.isfinite(plan).all():
            errors.append('预测轨迹包含非有限数值')
            mpc.reset_warmstart()
            continue
        steps = plan[7:].reshape(HORIZON, 13)
        predicted[i, 0] = state
        predicted[i, 1:] = steps[:, 6:]
        controls[i] = steps[:, :6]
        velocity_base[i] = reference.velocity_in_base(velocity)
        success[i] = True
        errors.append('')

    return dict(stamp_ns=np.array([ns for ns, _ in samples], dtype=np.int64),
                pose_base=np.stack([pose for _, pose in samples]), x_mpc=states,
                target_mpc=reference.target, weights=weights, u_base=velocity_base,
                predicted_states_mpc=predicted, predicted_controls_mpc=controls,
                prediction_time_s=np.arange(HORIZON + 1) * DT,
                success=success, solve_ms=elapsed, error=np.array(errors))


def plot_predictions(result, path):
    from matplotlib.figure import Figure

    fig = Figure(figsize=(9, 7), layout='constrained')
    ax = fig.add_subplot(projection='3d')
    measured = result['x_mpc'][:, :3]
    paths = result['predicted_states_mpc'][result['success'], :, :3]
    # 图中最多显示 30 条，完整轨迹保存在 npz 中。
    for i in np.linspace(0, len(paths) - 1, min(len(paths), 30), dtype=int):
        ax.plot(*paths[i].T, color='tab:blue', alpha=0.55,
                label='MPC predictions' if i == 0 else None)
    ax.plot(*measured.T, '.-', color='black', label='Measured tool')
    ax.scatter(*result['target_mpc'][:3], marker='*', s=150, color='tab:red', label='Goal')
    points = np.vstack((measured, paths.reshape(-1, 3), result['target_mpc'][:3]))
    center = (points.min(axis=0) + points.max(axis=0)) / 2
    radius = max(np.ptp(points, axis=0).max() * 0.6, 1e-5)
    ax.set_box_aspect((1, 1, 1))
    for axis, value in zip('xyz', center):
        getattr(ax, f'set_{axis}lim')(value - radius, value + radius)
    ax.set(xlabel='X (m)', ylabel='Y (m)', zlabel='Z (m)',
           title=f'MPC frame | {HORIZON * DT:g} s predictions | {len(paths)} successful solves')
    ax.legend()
    fig.savefig(path, dpi=160)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path, help='包含 metadata.yaml 的 ROS 2 录包目录')
    parser.add_argument('--topic', default=DEFAULT_TOPIC)
    parser.add_argument('--period', type=float, default=0.5, help='采样周期，单位秒')
    parser.add_argument('--goal-offset-base', type=float, nargs=3, default=[0.01, 0., 0.],
                        help='基座坐标系下的目标偏移，单位米')
    parser.add_argument('--solver-repo', type=Path, default=Path.home() / 'Safe-MPC-Alignment')
    parser.add_argument('--weights', type=Path, help='包含 weights 的实验 npz，默认全 1')
    parser.add_argument('--output-dir', type=Path, default=Path('experiment_results/mpc_replay'))
    args = parser.parse_args()
    if not np.isfinite(args.period) or args.period < 1e-9:
        parser.error('--period 必须是至少 1 ns 的有限时间')
    offset = np.asarray(args.goal_offset_base)
    distance = np.linalg.norm(offset)
    if not np.isfinite(distance) or distance == 0:
        parser.error('目标偏移必须有限且非零')

    frame, samples = sample_poses(read_messages(args.bag, args.topic), round(args.period * 1e9))
    weights = np.ones(WEIGHT_COUNT)
    if args.weights:
        with np.load(args.weights, allow_pickle=False) as saved:
            weights = np.asarray(saved['weights'], dtype=float).reshape(WEIGHT_COUNT)
        if not np.isfinite(weights).all():
            raise ValueError('权重包含非有限数值')
    reference = PouringReference(samples[0][1], offset, False, IDENTITY_POSE, IDENTITY_POSE)
    result = replay(load_pouring_mpc(args.solver_repo), samples, reference, weights)
    folder = args.output_dir / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    np.savez_compressed(folder / 'replay.npz', **result, frame_id=frame, topic=args.topic,
                        bag=str(args.bag), period_s=args.period, goal_offset_base=offset)
    elapsed = result['solve_ms']
    success = result['success']
    print(f'成功 {success.sum()}/{len(samples)} ({success.mean():.1%})，'
          f'平均耗时 {elapsed.mean():.2f} ms，最大耗时 {elapsed.max():.2f} ms')
    print(f'结果目录：{folder}')
    if not success.any():
        print('全部求解失败，详情见 replay.npz 中的 error', file=sys.stderr)
        return 1
    plot_predictions(result, folder / 'predictions.png')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ImportError, ValueError, RuntimeError, KeyError) as exc:
        sys.exit(f'回放失败：{exc}')
