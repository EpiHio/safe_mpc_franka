#!/usr/bin/env python3
"""固定示教起点，离线比较每次模拟纠正前后的 Safe MPC 预测。

工作空间根目录下运行：
python3 src/safe_mpc_franka/real_robot/test_feedback_learning.py
python3 src/safe_mpc_franka/real_robot/test_feedback_learning.py --distance 0.60 --feedback up pour pour
"""

import argparse
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

from calibrate_task import POSE_DIR, read_pose, task_parameters
from real_mpc import HORIZON, LearningModel, rotation_from_wxyz
from mobile_pouring_mpc import DT


# MPC 工具点的纠正方向。LearningModel.direction 会将高度分量放大 10 倍。
FEEDBACK = {'up': (2, 0.1), 'down': (2, -0.1), 'pour': (3, 1.), 'upright': (3, -1.)}


def correction_message(model, pose, event):
    """模拟 human_correction 的 16 个列优先矩阵元素和 6 个基座系 EE 分量。"""
    transform = np.eye(4)
    transform[:3, :3] = rotation_from_wxyz(pose[3:]).as_matrix()
    transform[:3, 3] = pose[:3]
    axis, value = FEEDBACK[event]
    correction = np.zeros(6)
    correction[axis] = value
    return np.r_[transform.ravel(order='F'), model.velocity_base(pose, correction)]


def evaluate(model, start):
    # 每组权重使用相同的冷启动，避免上一次预测对比较的影响。
    model.mpc.reset_warmstart()
    state, velocity = model.solve(start)
    plan = np.asarray(model.mpc.opt_traj).reshape(-1).copy()
    if plan.size != 7 + 13 * HORIZON or not np.isfinite(plan).all():
        raise ValueError('无效的 MPC 预测轨迹')
    states = np.vstack((state, plan[7:].reshape(HORIZON, 13)[:, 6:]))
    stationary = np.tile(np.r_[np.zeros(6), state], HORIZON)
    g_static = float(model.mpc.g_func(state, stationary, model.weights))
    g_plan = float(model.mpc.g_func(state, plan[7:], model.weights))
    delta = model.target[:3] - state[:3]
    distance = np.linalg.norm(delta)
    if distance < 1e-9:
        raise ValueError('起点与目标位置重合，无法计算目标方向')
    along = float(velocity[:3] @ (delta / distance))
    speed = np.linalg.norm(velocity[:3])
    angle = np.degrees(np.arccos(np.clip(along / speed, -1, 1))) if speed > 1e-10 else np.nan
    return dict(theta=model.weights.copy(), velocity_mpc=velocity.copy(),
                velocity_base=model.velocity_base(start, velocity), along_goal=along,
                angle_deg=angle, g_static=g_static, g_plan=g_plan,
                predicted_states=states, predicted_controls=plan[7:].reshape(HORIZON, 13)[:, :6],
                end_error=np.linalg.norm(states[-1, :3] - model.target[:3]))


def plot_results(data, path):
    from matplotlib.figure import Figure

    fig = Figure(figsize=(11, 7), layout='constrained')
    speed, constraint, trajectory, weights = fig.subplots(2, 2).flat
    steps = np.arange(len(data['theta']))
    speed.plot(steps, data['along_goal'], 'o-', color='tab:blue')
    speed.set_ylabel('Velocity toward goal (m/s)')
    constraint.plot(steps, data['g_static'], 'o-', label='Stationary')
    constraint.plot(steps, data['g_plan'], 's-', label='Optimized')
    constraint.set_ylabel('Constraint g')
    constraint.legend()
    for ax in (speed, constraint):
        ax.set_xticks(steps)
        ax.set_xlabel('Number of corrections')
        ax.axhline(0, color='gray', linestyle='--')
    for i, states in enumerate(data['predicted_states']):
        trajectory.plot(states[:, 0], states[:, 2], label=str(i))
    trajectory.scatter(*data['target_mpc'][[0, 2]], marker='*', s=110, color='red', label='Goal')
    trajectory.set(xlabel='MPC X (m)', ylabel='MPC Z (m)', title='Predicted paths from fixed start')
    trajectory.legend(fontsize=8, ncol=3)
    heat = weights.imshow(data['theta'], aspect='auto', cmap='coolwarm', vmin=-3, vmax=5)
    weights.set(xlabel='Weight index', ylabel='Number of corrections', yticks=steps)
    fig.colorbar(heat, ax=weights)
    fig.savefig(path, dpi=150)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--feedback', nargs='+', choices=FEEDBACK, default=['pour'] * 5,
                        help='按顺序施加纠正，默认连续 5 次 pour')
    parser.add_argument('--distance', type=float, help='沿示教方向调整距离（米），重新计算目标和 RBF 中心')
    parser.add_argument('--solver-repo', type=Path, help='Safe-MPC-Alignment 源码目录')
    parser.add_argument('--output-dir', type=Path, default=Path('experiment_results/feedback_learning'))
    args = parser.parse_args()
    config = yaml.safe_load(Path(__file__).with_name('real_robot.yaml').read_text())
    params = config['/**']['ros__parameters'].copy()
    learner = config['learner_realworld']['ros__parameters']
    params.update(learner)
    if len(args.feedback) > learner['max_corrections']:
        parser.error('纠正次数超过 real_robot.yaml 中的 max_corrections')
    if args.solver_repo:
        params['solver_repo'] = str(args.solver_repo.expanduser().resolve())
    elif 'solver_repo' not in params and not (Path.home() / 'Safe-MPC-Alignment').is_dir():
        params['solver_repo'] = str(Path.home() / 'safe-mpc' / 'Safe-MPC-Alignment')

    start = read_pose(POSE_DIR / 'start_pose.yaml')
    end = read_pose(POSE_DIR / 'end_pose.yaml')
    delta = end[:3] - start[:3]
    if args.distance is not None:
        if not np.isfinite(args.distance) or args.distance <= 0 or np.linalg.norm(delta) < 1e-9:
            parser.error('需要正的有限距离和两个不同的示教位置')
        end[:3] = start[:3] + args.distance * delta / np.linalg.norm(delta)
        params.update(task_parameters(start, end))

    # 与真机节点共用学习器，只提供其读取配置所需的参数接口。
    node = SimpleNamespace(declare_parameter=lambda key, default:
                           SimpleNamespace(value=params.get(key, default)))
    model = LearningModel(node)
    if not np.allclose(model.ref.state(end)[:3], model.target[:3], atol=1e-6, rtol=0):
        parser.error('示教终点与 YAML 目标位置不一致，请核对标定参数')
    folder = args.output_dir / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    print(f'结果目录：{folder}')
    print(f'示教距离 {np.linalg.norm(end[:3] - start[:3]):.4f} m，目标 {model.target[:3]}')
    print('轮次  纠正       目标方向速度(m/s)   夹角(°)   静止g   预测g   预测末端误差(m)')
    rows = []
    for i, event in enumerate(['initial', *args.feedback]):
        try:
            if i:
                model.mpc.reset_warmstart()
                model.update(correction_message(model, start, event))
            row = evaluate(model, start)
        except Exception as exc:
            raise RuntimeError(f'第 {i} 轮 {event} 失败，已完成 {len(rows)} 组预测：{exc}') from exc
        rows.append(row)
        print(f"{i:3d}   {event:8s} {row['along_goal']:12.5f} {row['angle_deg']:12.2f}"
              f" {row['g_static']:8.3f} {row['g_plan']:8.3f} {row['end_error']:10.4f}", flush=True)
        # 保留每轮结果，后续纠正不可行时仍能读取先前的预测。
        data = {key: np.stack([r[key] for r in rows]) for key in row}
        data.update(weights=model.weights.copy(), feedback=np.array(args.feedback[:i]),
                    start_base=start, end_base=end, target_mpc=model.target,
                    prediction_time_s=np.arange(HORIZON + 1) * DT,
                    rbf_x_center=params['rbf_x_center'], rbf_x_half=params['rbf_x_half'])
        temp = folder / 'partial.npz'
        np.savez_compressed(temp, **data)
        temp.replace(folder / 'learning.npz')
    plot_results(data, folder / 'learning.png')


if __name__ == '__main__':
    main()
