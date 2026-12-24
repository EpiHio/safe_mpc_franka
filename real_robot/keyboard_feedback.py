#!/usr/bin/env python3
"""Send discrete MPC-frame human corrections from a ROS 2 terminal."""
import os
import select
import sys
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float64MultiArray

from real_mpc import ee_twist_in_base, rotation_from_wxyz, task_reference
from right_arm_state_reader import RightArmStateReader


# Unit directions after the learner's 10x scaling of vertical feedback.
KEYS = {'w': (2, 0.1), 's': (2, -0.1), 'a': (3, 1.), 'd': (3, -1.)}


def correction_data(ref, pose, key):
    axis, value = KEYS[key]
    direction = np.zeros(6)
    direction[axis] = value
    correction = ee_twist_in_base(ref, pose, direction)
    transform = np.eye(4)
    transform[:3, :3] = rotation_from_wxyz(pose[3:]).as_matrix()
    transform[:3, 3] = pose[:3]
    return np.r_[transform.ravel(order='F'), correction].tolist()


class KeyboardFeedback(RightArmStateReader):
    def __init__(self):
        super().__init__('keyboard_feedback', enable_reporting=False)
        self.ref = task_reference(self)
        self.frame = self.declare_parameter('base_frame', '').value
        self.output = self.create_publisher(Float64MultiArray, 'human_correction', 10)
        self.get_logger().info('MPC feedback: W/S = +/-Z, A/D = +/-roll, Q = quit')

    def send(self, key):
        pose = self.get_state()
        if pose is None or not self.pose_frame:
            self.get_logger().warning('Skipped: no fresh pose with a frame ID')
            return
        stamp = self.pose_stamp.sec * 10**9 + self.pose_stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        if stamp <= 0 or not 0 <= age <= self.state_timeout:
            self.get_logger().warning('Skipped: invalid or stale pose timestamp')
            return
        if not self.frame:
            self.frame = self.pose_frame
        if self.pose_frame != self.frame:
            self.get_logger().warning(f'Skipped: expected {self.frame}, got {self.pose_frame}')
            return
        if not self.output.get_subscription_count():
            self.get_logger().warning('Skipped: no human_correction subscriber')
            return
        data = correction_data(self.ref, pose, key)
        self.output.publish(Float64MultiArray(data=data))
        self.get_logger().info(f'Sent {key.upper()} correction in {self.frame}')


def run_keyboard(node):
    import termios
    import tty

    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    last_key, last_time = '', 0.
    escape = False
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if not select.select([fd], [], [], 0)[0]:
                continue
            raw = os.read(fd, 1)
            if not raw:
                break
            # Consume arrow sequences (ESC [ A or ESC O A), even across reads.
            if raw == b'\x1b':
                escape = True
                continue
            if escape:
                escape = raw in (b'[', b'O') or b' ' <= raw <= b'?'
                continue
            key = raw.decode('ascii', errors='ignore').lower()
            if key == 'q':
                break
            now = time.monotonic()
            # Suppress terminal auto-repeat bursts to avoid spending the trial budget.
            repeat = key == last_key and now - last_time < 0.35
            last_key, last_time = key, now
            if key in KEYS and not repeat:
                node.send(key)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, settings)


def main():
    if not sys.stdin.isatty():
        raise SystemExit('Run keyboard_feedback in an interactive terminal.')
    rclpy.init()
    node = None
    try:
        node = KeyboardFeedback()
        run_keyboard(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
