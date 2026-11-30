#!/usr/bin/env python3
"""
Republishes the GNSS fix for RViz's AerialMap display in a ground-level frame.

rviz_satellite draws the aerial map at the height of the NavSatFix's
header.frame_id and anchors it horizontally at that frame's origin; it has no
height setting of its own. The real fix is in imu_link, 3.9 m up on the
machine, which put the map above the robot and the point clouds, and 0.85 m
behind base_footprint, where gps_map_odom_tf_node applies the fix.

This node copies every fix to /aerial_map/fix with the frame changed to
aerial_map_link (URDF: under base_footprint, just below the ground). Only the
AerialMap display uses it; /imu/nav_sat_fix itself is left untouched.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix


class AerialMapFixRelay(Node):

    def __init__(self):
        super().__init__('aerial_map_fix_relay')
        self.declare_parameter('input_topic', '/imu/nav_sat_fix')
        self.declare_parameter('output_topic', '/aerial_map/fix')
        self.declare_parameter('frame_id', 'aerial_map_link')

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.frame_id = self.get_parameter('frame_id').value

        self.publisher = self.create_publisher(NavSatFix, output_topic, 10)
        # Best effort subscribes to both reliable and best-effort GNSS publishers.
        self.create_subscription(NavSatFix, input_topic, self.on_fix, qos_profile_sensor_data)
        self.get_logger().info(
            f'relaying {input_topic} -> {output_topic} in frame {self.frame_id}')

    def on_fix(self, msg: NavSatFix):
        msg.header.frame_id = self.frame_id
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = AerialMapFixRelay()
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
