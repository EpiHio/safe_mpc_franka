#!/usr/bin/env python3
"""ROS 2 Franka pose -> Safe MPC -> Cartesian velocity."""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float64MultiArray as Array

from real_mpc import RealModel, WEIGHT_COUNT, vector
from scripts.right_arm_state_reader import RightArmStateReader


class ArmController(RightArmStateReader):
    def __init__(self):
        super().__init__('arm_ctrl_realworld', enable_reporting=False)
        self.model = RealModel(self)
        self.frame = self.declare_parameter('base_frame', '').value
        enabled = self.declare_parameter('publish_commands', False).value
        if enabled and not self.frame:
            raise ValueError('Set base_frame explicitly for command output')
        self.limits = np.array([self.declare_parameter('max_linear', 0.05).value,
                                self.declare_parameter('max_angular', 0.2).value])
        if not np.isfinite(self.limits).all() or np.any(self.limits <= 0):
            raise ValueError('Expected positive finite velocity limits')
        topic = 'velocity_command' if enabled else 'velocity_preview'
        self.output = self.create_publisher(Array, topic, 1)
        self.goal = self.create_publisher(Array, 'target_x', 1)
        self.create_subscription(Array, 'theta', self.on_theta, 1)
        self.last_pose = None
        self.create_timer(0.02, self.control_step)
        self.get_logger().info(f'Output={topic}, target_mpc={self.model.target.tolist()}')

    def on_theta(self, msg):
        try:
            theta = vector(msg.data, WEIGHT_COUNT)
            if np.any(theta < -3.00001) or np.any(theta > 5.00001):
                raise ValueError('theta outside initial bounds')
            self.model.weights = theta.copy()
        except ValueError as exc:
            self.get_logger().error(f'Ignoring invalid theta: {exc}')

    def fresh(self):
        if not self.pose_is_valid() or not self.pose_frame:
            return False
        stamp = self.pose_stamp.sec * 10**9 + self.pose_stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        return stamp > 0 and 0 <= age <= self.state_timeout and self.pose_frame == self.frame

    def stop(self):
        self.output.publish(Array(data=[0.0] * 6))

    def control_step(self):
        self.goal.publish(Array(data=self.model.target.tolist()))
        pose = self.get_state()
        if not self.frame and self.pose_frame:
            self.frame = self.pose_frame
        if pose is None or not self.fresh():
            self.stop()
            self.get_logger().warn('Waiting for fresh pose in base frame', throttle_duration_sec=3.)
            return
        if self.last_pose == self.pose_receive_time:
            return
        self.last_pose = self.pose_receive_time
        try:
            _, velocity = self.model.solve(pose)
            twist = self.model.velocity_base(pose, velocity)
            speeds = np.linalg.norm(twist.reshape(2, 3), axis=1)
            twist /= max(1., np.max(speeds / self.limits))
            if not self.fresh():
                self.stop()
                return
            self.output.publish(Array(data=twist.tolist()))
        except Exception as exc:
            self.stop()
            self.model.mpc.reset_warmstart()
            self.get_logger().error(f'MPC failed: {exc}', throttle_duration_sec=2.)


def main():
    rclpy.init()
    node = None
    try:
        node = ArmController()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
