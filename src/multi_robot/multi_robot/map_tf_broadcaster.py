#!/usr/bin/env python3
"""Broadcast global map transforms for each configured robot."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from tf2_ros import (
    StaticTransformBroadcaster,
    TransformBroadcaster,
)


ROBOT_DEFAULTS = {
    'tb1': (0.0, 0.0, 0.0, 0.0),
    'tb2': (0.0, 0.0, 0.0, 0.0),
    'tb3': (0.0, 0.0, 0.0, 0.0),
    'tb4': (0.0, 0.0, 0.0, 0.0),
    'tb5': (0.0, 0.0, 0.0, 0.0),
    'tb6': (0.0, 0.0, 0.0, 0.0),
}


def _yaw_to_quat(yaw_deg: float):
    """Convert a yaw angle (degrees) to a quaternion (x, y, z, w)."""
    import math
    yaw = math.radians(yaw_deg)
    cz = math.cos(yaw / 2.0)
    sz = math.sin(yaw / 2.0)
    return (0.0, 0.0, sz, cz)


class MapTfBroadcaster(Node):
    def __init__(self):
        super().__init__('map_tf_broadcaster')

        # Declare the list of robot names (comma-separated string param)
        self.declare_parameter('robots', ','.join(ROBOT_DEFAULTS.keys()))
        self.declare_parameter('global_map_frame', 'map')
        self.declare_parameter('robot_map_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_footprint')
        self.declare_parameter('bridge_robot_base_tf', True)

        robot_names_str = self.get_parameter('robots').get_parameter_value().string_value
        self.robot_names = [r.strip() for r in robot_names_str.split(',') if r.strip()]
        self.global_map_frame = (
            self.get_parameter('global_map_frame').get_parameter_value().string_value
        )
        self.robot_map_frame = (
            self.get_parameter('robot_map_frame').get_parameter_value().string_value
        )
        self.robot_base_frame = (
            self.get_parameter('robot_base_frame').get_parameter_value().string_value
        )

        # Declare per-robot x/y/z/yaw parameters with sensible defaults
        for name in self.robot_names:
            defaults = ROBOT_DEFAULTS.get(name, (0.0, 0.0, 0.0, 0.0))
            self.declare_parameter(f'{name}.x', defaults[0])
            self.declare_parameter(f'{name}.y', defaults[1])
            self.declare_parameter(f'{name}.z', defaults[2])
            self.declare_parameter(f'{name}.yaw', defaults[3])

        self._static_broadcaster = StaticTransformBroadcaster(self)
        self._dynamic_broadcaster = TransformBroadcaster(self)
        self._tf_subscriptions = []
        self._tf_static_subscriptions = []
        self._static_transforms = {}

        transforms = []
        for name in self.robot_names:
            x = self.get_parameter(f'{name}.x').get_parameter_value().double_value
            y = self.get_parameter(f'{name}.y').get_parameter_value().double_value
            z = self.get_parameter(f'{name}.z').get_parameter_value().double_value
            yaw = self.get_parameter(f'{name}.yaw').get_parameter_value().double_value

            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self.global_map_frame
            t.child_frame_id = self._robot_frame(name, self.robot_map_frame)

            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.translation.z = z

            qx, qy, qz, qw = _yaw_to_quat(yaw)
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw

            transforms.append(t)
            self._static_transforms[(t.header.frame_id, t.child_frame_id)] = t
            self.get_logger().info(
                f'Broadcasting {self.global_map_frame} -> '
                f'{self._robot_frame(name, self.robot_map_frame)} '
                f'(x={x:.3f}, y={y:.3f}, z={z:.3f}, yaw={yaw:.1f} deg)'
            )

        self._static_broadcaster.sendTransform(transforms)

        if self.get_parameter('bridge_robot_base_tf').get_parameter_value().bool_value:
            self._create_robot_tf_subscriptions()

    def _create_robot_tf_subscriptions(self):
        static_qos = QoSProfile(depth=100)
        static_qos.reliability = ReliabilityPolicy.RELIABLE
        static_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        for name in self.robot_names:
            self._tf_subscriptions.append(
                self.create_subscription(
                    TFMessage,
                    f'/{name}/tf',
                    lambda msg, robot=name: self._tf_callback(msg, robot),
                    100,
                )
            )
            self._tf_static_subscriptions.append(
                self.create_subscription(
                    TFMessage,
                    f'/{name}/tf_static',
                    lambda msg, robot=name: self._tf_static_callback(msg, robot),
                    static_qos,
                )
            )
            self.get_logger().info(
                f'Relaying /{name}/tf and /{name}/tf_static onto global TF topics'
            )

    def _tf_callback(self, msg: TFMessage, robot_name: str):
        del robot_name
        if msg.transforms:
            self._dynamic_broadcaster.sendTransform(msg.transforms)

    def _tf_static_callback(self, msg: TFMessage, robot_name: str):
        del robot_name
        for transform in msg.transforms:
            key = (transform.header.frame_id, transform.child_frame_id)
            self._static_transforms[key] = transform
        if self._static_transforms:
            self._static_broadcaster.sendTransform(
                list(self._static_transforms.values())
            )

    @staticmethod
    def _robot_frame(robot_name: str, frame_name: str) -> str:
        if frame_name.startswith(f'{robot_name}/'):
            return frame_name
        return f'{robot_name}/{frame_name}'


def main(args=None):
    rclpy.init(args=args)
    node = MapTfBroadcaster()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
