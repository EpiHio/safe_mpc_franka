"""Print task parameters from taught EE poses. No ROS or robot connection."""
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from real_mpc import UPRIGHT, rotation_from_wxyz, vector
from mobile_pouring_mpc import PAPER_START

POSE_DIR = Path(__file__).resolve().parents[1] / 'pose'


def read_pose(path):
    with path.open() as stream:
        msg = next(yaml.safe_load_all(stream))
    if msg['header']['frame_id'] != 'base':
        raise ValueError(f'{path}: expected right arm base frame')
    p = msg['pose']
    return vector([p['position'][k] for k in 'xyz'] +
                  [p['orientation'][k] for k in 'wxyz'], 7)


def task_parameters(start, end):
    # MR1000 side mount, followed by +90 degrees about vertical.
    mount = Rotation.from_euler('xyz', [90, -90, 0], degrees=True)
    task = Rotation.from_euler('z', 90, degrees=True) * mount
    origin = PAPER_START - task.apply(start[:3])
    goal = PAPER_START + task.apply(end[:3] - start[:3])
    if goal[0] >= PAPER_START[0]:
        raise ValueError('Expected transport toward negative task X')
    # Virtual tool at the EE origin. Preserve the taught start orientation.
    tool = (task * rotation_from_wxyz(start[3:])).inv() * rotation_from_wxyz(UPRIGHT)
    return dict(mpc_from_base=np.r_[origin, np.roll(task.as_quat(), 1)],
                ee_from_tool=np.r_[np.zeros(3), np.roll(tool.as_quat(), 1)],
                target_mpc=np.r_[goal, UPRIGHT],
                rbf_x_center=float((PAPER_START[0] + goal[0]) / 2))


if __name__ == '__main__':
    params = task_parameters(read_pose(POSE_DIR / 'start_pose.yaml'),
                             read_pose(POSE_DIR / 'end_pose.yaml'))
    for name, value in params.items():
        print(f'{name}: {np.round(value, 12).tolist()}')
