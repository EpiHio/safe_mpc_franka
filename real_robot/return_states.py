#!/usr/bin/env python3
"""Merge measured arm and gripper samples, never filling in missing joints."""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

SIDES = ('left_fr3', 'right_fr3')
ARM = {s: [f'{s}_joint{i}' for i in range(1, 8)] for s in SIDES}
FINGERS = {s: [f'{s}_finger_joint{i}' for i in (1, 2)] for s in SIDES}
RIGHT = ARM['right_fr3']
NAMES = ARM['left_fr3'] + RIGHT + FINGERS['left_fr3'] + FINGERS['right_fr3']
TOPICS = {s: f'/{s}/franka/joint_states' for s in SIDES}
TOPICS.update({s + '_gripper': f'/{s}_gripper/joint_states' for s in SIDES})


def stamp_ns(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def positions(msg, names):
    if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
        raise ValueError('Malformed joint sample')
    values = dict(zip(msg.name, msg.position))
    if not all(n in values and math.isfinite(values[n]) for n in names):
        raise ValueError(f'Missing or invalid joints: {names}')
    return {n: values[n] for n in names}


def merge(samples, now):
    stamps = []
    out = JointState()
    for key in TOPICS:
        msg = samples.get(key)
        if msg is None or not stamp_ns(msg) or not 0 <= now - stamp_ns(msg) <= 300_000_000:
            raise ValueError(f'Missing or stale measured state: {key}')
        stamps.append(stamp_ns(msg))
        names = FINGERS[key[:-8]] if key.endswith('_gripper') else ARM[key]
        values = positions(msg, names)
        out.name.extend(names)
        out.position.extend(values.values())
    if max(stamps) - min(stamps) > 150_000_000:
        raise ValueError('Arm/gripper timestamps differ by more than 150 ms')
    out.header.stamp.sec, out.header.stamp.nanosec = divmod(min(stamps), 10**9)
    return out


class ReturnStates(Node):
    def __init__(self):
        super().__init__('return_states')
        self.samples = {}
        self.received = {}
        self.output = self.create_publisher(JointState, '/return_joint_states', 1)
        for key, default in TOPICS.items():
            topic = self.declare_parameter(key, default).value
            self.create_subscription(JointState, topic, lambda msg, k=key: self.receive(k, msg),
                                     qos_profile_sensor_data)
        self.create_timer(1 / 30, self.publish)

    def receive(self, key, msg):
        self.samples[key] = msg
        self.received[key] = time.monotonic()

    def publish(self):
        try:
            msg = merge(self.samples, self.get_clock().now().nanoseconds)
            if time.monotonic() - min(self.received.values()) > 0.3:
                raise ValueError('Stale input')
            self.output.publish(msg)
        except ValueError as exc:
            self.get_logger().warn(str(exc), throttle_duration_sec=3.)


def main():
    rclpy.init()
    node = ReturnStates()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
