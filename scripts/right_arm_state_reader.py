#!/usr/bin/python3
"""
Franka Research 3 右臂状态读取节点。

功能：
1. 读取七个关节的位置、速度和力矩。
2. 读取末端位置和四元数姿态。
3. 构建 Safe MPC 所需的七维状态向量。
4. 检查状态数据有效性和时效性。
"""

import numpy as np
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped


class RightArmStateReader(Node):

    def __init__(self, node_name='right_arm_state_reader', *, enable_reporting=True):
        super().__init__(node_name)

        # ==============================
        # 1. ROS 2 参数
        # ==============================

        self.names = self.declare_parameter(
            'joint_names',
            [f'fr3_joint{i}' for i in range(1, 8)]
        ).value

        self.joint_topic = self.declare_parameter(
            'joint_state_topic',
            '/franka_robot_state_broadcaster/measured_joint_states'
        ).value

        self.pose_topic = self.declare_parameter(
            'pose_topic',
            '/franka_robot_state_broadcaster/current_pose'
        ).value

        self.state_timeout = self.declare_parameter(
            'state_timeout', 0.2
        ).value

        self.report_period = self.declare_parameter(
            'report_period', 1.0
        ).value

        if len(self.names) != 7 or len(set(self.names)) != 7:
            raise ValueError(
                'joint_names must contain seven distinct names'
            )

        if self.state_timeout <= 0 or self.report_period <= 0:
            raise ValueError('Time parameters must be positive')

        # ==============================
        # 2. 初始化机器人状态
        # ==============================

        # 七维关节位置，单位 rad
        self.q = None

        # 七维关节速度，单位 rad/s
        self.dq = None

        # 七维关节力矩，单位 Nm
        self.tau = None

        # 三维末端位置，单位 m
        self.position = None

        # 四元数姿态，顺序 wxyz
        self.quaternion = None

        # 七维 MPC 状态
        self.state = None

        # ROS 消息时间戳
        self.joint_stamp = None
        self.pose_stamp = None

        # 本地接收时间，用于判断数据是否超时
        self.joint_receive_time = None
        self.pose_receive_time = None

        # 末端位姿参考坐标系
        self.pose_frame = None

        # ==============================
        # 3. 创建 ROS 2 订阅器
        # ==============================

        self.joint_subscription = self.create_subscription(
            JointState,
            self.joint_topic,
            self.receive_joints,
            qos_profile_sensor_data
        )

        self.pose_subscription = self.create_subscription(
            PoseStamped,
            self.pose_topic,
            self.receive_pose,
            qos_profile_sensor_data
        )

        # 每秒打印一次状态
        if enable_reporting:
            self.timer = self.create_timer(self.report_period, self.report)

        self.get_logger().info(
            'Right arm state reader started'
        )

        self.get_logger().info(
            f'Joint topic: {self.joint_topic}'
        )

        self.get_logger().info(
            f'Pose topic: {self.pose_topic}'
        )

    # ==============================
    # 4. 关节状态回调函数
    # ==============================

    def receive_joints(self, msg):

        # 检查消息格式
        if (
            len(msg.name) != len(msg.position)
            or len(set(msg.name)) != len(msg.name)
        ):
            self.get_logger().warning(
                'Invalid JointState message',
                throttle_duration_sec=5.0
            )
            return

        # 建立关节名称和索引的映射
        indices = {
            name: i for i, name in enumerate(msg.name)
        }

        # 检查七个关节是否全部存在
        if not all(name in indices for name in self.names):
            self.get_logger().warning(
                f'Joint names mismatch: {list(msg.name)}',
                throttle_duration_sec=5.0
            )
            return

        # 按照 joint1 ~ joint7 排序
        order = [indices[name] for name in self.names]

        # 获取关节位置
        q = np.array(
            [msg.position[i] for i in order],
            dtype=float
        )

        if not np.all(np.isfinite(q)):
            return

        self.q = q

        # 获取关节速度
        self.dq = None

        if len(msg.velocity) == len(msg.name):
            dq = np.array(
                [msg.velocity[i] for i in order],
                dtype=float
            )

            if np.all(np.isfinite(dq)):
                self.dq = dq

        # 获取关节力矩
        self.tau = None

        if len(msg.effort) == len(msg.name):
            tau = np.array(
                [msg.effort[i] for i in order],
                dtype=float
            )

            if np.all(np.isfinite(tau)):
                self.tau = tau

        self.joint_stamp = msg.header.stamp
        self.joint_receive_time = time.monotonic()

    # ==============================
    # 5. 末端位姿回调函数
    # ==============================

    def receive_pose(self, msg):

        p = msg.pose.position
        r = msg.pose.orientation

        # 末端位置
        position = np.array([
            p.x,
            p.y,
            p.z
        ], dtype=float)

        # ROS 2 四元数转换为 MPC 的 wxyz 顺序
        quaternion = np.array([
            r.w,
            r.x,
            r.y,
            r.z
        ], dtype=float)

        # 检查数据有效性
        if not np.all(np.isfinite(position)):
            return

        if not np.all(np.isfinite(quaternion)):
            return

        # 四元数归一化
        norm = np.linalg.norm(quaternion)

        if norm < 1e-8:
            return

        quaternion = quaternion / norm

        # 避免四元数发生符号跳变
        # q 和 -q 表示相同的旋转
        if self.quaternion is not None:
            if np.dot(self.quaternion, quaternion) < 0:
                quaternion = -quaternion

        self.position = position
        self.quaternion = quaternion

        # 构建 Safe MPC 七维状态向量
        # [px, py, pz, qw, qx, qy, qz]
        self.state = np.concatenate([
            self.position,
            self.quaternion
        ])

        self.pose_stamp = msg.header.stamp
        self.pose_receive_time = time.monotonic()
        self.pose_frame = msg.header.frame_id

    # ==============================
    # 6. 检查状态是否超时
    # ==============================

    def pose_is_valid(self):

        if self.state is None:
            return False

        if self.pose_receive_time is None:
            return False

        age = time.monotonic() - self.pose_receive_time

        return age <= self.state_timeout

    def joints_are_valid(self):

        if self.q is None:
            return False

        if self.joint_receive_time is None:
            return False

        age = time.monotonic() - self.joint_receive_time

        return age <= self.state_timeout

    # ==============================
    # 7. 提供给 MPC 的状态接口
    # ==============================

    def get_state(self):
        """
        返回七维末端状态：
        [px, py, pz, qw, qx, qy, qz]
        """

        if not self.pose_is_valid():
            return None

        return self.state.copy()

    def get_joint_positions(self):

        if not self.joints_are_valid():
            return None

        return self.q.copy()

    def get_joint_velocities(self):

        if not self.joints_are_valid() or self.dq is None:
            return None

        return self.dq.copy()

    def get_joint_torques(self):

        if not self.joints_are_valid() or self.tau is None:
            return None

        return self.tau.copy()

    # ==============================
    # 8. 打印机器人状态
    # ==============================

    def report(self):

        if not self.joints_are_valid():
            self.get_logger().warning(
                'Waiting for valid right-arm joint states...',
                throttle_duration_sec=5.0
            )
            return

        if not self.pose_is_valid():
            self.get_logger().warning(
                'Waiting for valid end-effector pose...',
                throttle_duration_sec=5.0
            )
            return

        print('\n' + '=' * 65)
        print('FRANKA RESEARCH 3 RIGHT ARM STATE')
        print('=' * 65)

        print('\nJoint positions q (rad):')
        print(np.round(self.q, 5))

        if self.dq is not None:
            print('\nJoint velocities dq (rad/s):')
            print(np.round(self.dq, 5))

        if self.tau is not None:
            print('\nJoint torques tau (Nm):')
            print(np.round(self.tau, 5))

        print('\nPose reference frame:')
        print(self.pose_frame)

        print('\nEnd-effector position (m):')
        print(np.round(self.position, 5))

        print('\nEnd-effector quaternion (wxyz):')
        print(np.round(self.quaternion, 5))

        print('\nMPC state vector:')
        print(np.round(self.state, 5))

        print('=' * 65)


# ==============================
# 9. 主函数
# ==============================

def main():

    rclpy.init()

    node = RightArmStateReader()

    try:
        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
