"""Read-only live feedback check. Never creates a cmd_vel publisher."""
import argparse
import json
import math
import time
from collections import Counter

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener, TransformException


def check(scan_topic='/slam/scan', body_frame='slam_body', duration=4.0):
    node = Node('slam_navigation_preflight')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    counts, messages = Counter(), {}
    def receive(topic):
        def callback(message):
            counts[topic] += 1
            messages[topic] = message
        return callback
    subscriptions = [node.create_subscription(kind, topic, receive(topic), qos_profile_sensor_data)
                     for topic, kind in [(scan_topic, LaserScan), ('/imu', Imu), ('/odom_raw', Odometry)]]
    deadline = time.monotonic()+duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.02)
    now = node.get_clock().now().nanoseconds/1e9
    issues, ages, frames = [], {}, {}
    for topic in [scan_topic, '/imu', '/odom_raw']:
        if not counts[topic]:
            issues.append('No fresh messages on '+topic)
        else:
            s = messages[topic].header.stamp
            ages[topic] = now-s.sec-s.nanosec/1e9
            if not -.5 <= ages[topic] <= 1.25:
                issues.append('Stale capture timestamp on '+topic)
    try:
        for label, source in [('body', body_frame), ('laser', messages[scan_topic].header.frame_id), ('map', 'map')]:
            tf = buffer.lookup_transform('base_footprint' if label != 'map' else 'map',
                                         source if label != 'map' else 'base_footprint', Time())
            t = tf.transform.translation
            frames[label] = [t.x, t.y, t.z]
            if label == 'map':
                s = tf.header.stamp
                if not -.5 <= now-s.sec-s.nanosec/1e9 <= 2:
                    issues.append('SLAM transform heartbeat is stale')
        if abs(frames['body'][0]+.056) > .001 or abs(frames['body'][1]) > .001:
            issues.append('Body/axle geometry differs from calibrated -0.056 m')
        if abs(frames['laser'][0]+.084) > .001:
            issues.append('Laser/axle geometry differs from calibrated -0.084 m')
    except (TransformException, KeyError) as exc:
        issues.append('Transform unavailable: '+str(exc))
    controllers = [info.node_name for info in node.get_publishers_info_by_topic('/cmd_vel')
                   if info.node_name in ('maze_robot', 'manual_slam_teleop')]
    if controllers:
        issues.append('Another motion controller is present: '+', '.join(controllers))
    report = {'ok': not issues, 'counts': dict(counts), 'capture_age_s': ages,
              'frame_translations_m': frames, 'issues': issues, 'cmd_vel_publisher_created': False}
    node.destroy_node()
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scan-topic', default='/slam/scan')
    parser.add_argument('--body-frame', default='slam_body')
    args = parser.parse_args()
    rclpy.init()
    try:
        report = check(args.scan_topic, args.body_frame)
        print(json.dumps(report, indent=2))
    finally:
        rclpy.shutdown()
    raise SystemExit(0 if report['ok'] else 1)
