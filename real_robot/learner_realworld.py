#!/usr/bin/env python3
"""ROS 2 correction events -> Cutter/MVE -> theta."""
import json
from pathlib import Path
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray as Array

from real_mpc import LearningModel


class Learner(Node):
    def __init__(self):
        super().__init__('learner_realworld')
        self.model = LearningModel(self)
        user = self.declare_parameter('user_id', 0).value
        trial = self.declare_parameter('trial_id', 0).value
        self.limit = self.declare_parameter('max_corrections', 15).value
        folder = Path(self.declare_parameter('log_dir', '~/.ros/user_study_arm_realworld').value)
        folder = folder.expanduser() / f'user_{user}' / f'trial_{trial}'
        folder.mkdir(parents=True, exist_ok=True)
        self.log_path = folder / f'corrections_{time.time_ns()}.jsonl'
        self.count = 0
        self.output = self.create_publisher(Array, 'theta', 1)
        self.create_subscription(Array, 'human_correction', self.correct, 100)
        self.create_timer(0.1, self.publish_weights)
        self.get_logger().info(f'target_mpc={self.model.target.tolist()}, log={self.log_path}')

    def publish_weights(self):
        self.output.publish(Array(data=self.model.weights.tolist()))

    def correct(self, msg):
        if self.count >= self.limit:
            self.get_logger().warn('Correction limit reached', throttle_duration_sec=5.)
            return
        received = self.get_clock().now().nanoseconds
        try:
            self.model.update(msg.data)
        except Exception as exc:
            self.model.mpc.reset_warmstart()
            self.get_logger().error(f'Correction rejected, retaining previous theta: {exc}')
            return
        self.count += 1
        self.publish_weights()
        record = dict(received_ns=received, correction=list(msg.data),
                      theta=self.model.weights.tolist(), target=self.model.target.tolist())
        try:
            with self.log_path.open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(record) + '\n')
        except OSError as exc:
            self.get_logger().error(f'Cannot log correction: {exc}')
        self.get_logger().info(f'Updated theta ({self.count}/{self.limit})')


def main():
    rclpy.init()
    node = None
    try:
        node = Learner()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
