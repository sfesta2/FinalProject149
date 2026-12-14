#!/usr/bin/env python3
"""Calibrated axle/body geometry for SLAM navigation.

The vendor TF tree is preserved. A separate body/laser branch and scan topic
let SLAM use the inferred axle-to-body offset without changing robot control.
Ranges, angles, intensities and capture timestamps are copied unchanged.
"""
import argparse
from copy import deepcopy
import json

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster, TransformException


class ScanGeometry(Node):
    def __init__(self, body_x):
        super().__init__('slam_scan_geometry')
        self.body_x = body_x
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.static = StaticTransformBroadcaster(self)
        self.publisher = self.create_publisher(
            LaserScan, '/slam/scan', qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            LaserScan, '/scan', self.receive, qos_profile_sensor_data)
        self.input_frame = None

    def receive(self, msg):
        if self.input_frame is None:
            try:
                body = deepcopy(self.buffer.lookup_transform(
                    'base_footprint', 'base_link', Time()))
                laser = deepcopy(self.buffer.lookup_transform(
                    'base_link', msg.header.frame_id, Time()))
            except TransformException:
                return
            body.header.frame_id = 'base_footprint'
            body.child_frame_id = 'slam_body'
            body.transform.translation.x += self.body_x
            laser.header.frame_id = body.child_frame_id
            laser.child_frame_id = 'slam_laser'
            self.static.sendTransform([body, laser])
            self.input_frame = msg.header.frame_id
            self.get_logger().info(json.dumps({
                'input': '/scan', 'output': '/slam/scan',
                'original_laser_frame': self.input_frame,
                'body_offset_x_m': self.body_x,
                'laser_x_relative_to_odometry_m': (
                    body.transform.translation.x + laser.transform.translation.x),
                'mode': 'original vendor TF preserved'}))
        if msg.header.frame_id != self.input_frame:
            self.get_logger().error('Input laser frame changed; refusing to relabel it')
            return
        corrected = deepcopy(msg)
        corrected.header.frame_id = 'slam_laser'
        self.publisher.publish(corrected)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--body-x', type=float, default=-0.056)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = ScanGeometry(args.body_x)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
