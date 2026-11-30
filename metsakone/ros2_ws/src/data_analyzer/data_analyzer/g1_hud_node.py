"""
Shows the nearest corridor on the machine's left and right, and the stand
density around the machine, on the Even Realities G1 glasses.

Inputs
  /nearby_corridors  geometry_msgs/PoseArray from path-assistant: the closest
                     point on each of the (up to 3) nearest finished corridors,
                     map frame, nearest first. Empty when none is in range.
  TF map -> base_footprint
                     the machine's live position and heading, the same pose
                     RViz draws the machine model at.
  /forest_density/stems_per_ha, /forest_density/basal_area
                     std_msgs/Float32 from tree_counter_node: stems per hectare
                     and basal area (m²/ha) in the 11 m plot around the machine,
                     3 s rolling means, published after every processed scan.

path-assistant only recalculates after 1 m of travel, but a harvester turns on
the spot all the time, so left/right is decided here from the live heading
rather than there.

Run
  ros2 run data_analyzer g1_hud_node
  ros2 run data_analyzer g1_hud_node --ros-args -p dry_run:=true   # log values, no glasses
"""

import asyncio
import math
import threading
import time

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener

from data_analyzer import g1_display
from data_analyzer.corridor_sides import nearest_per_side, yaw_from_quaternion


class G1HudNode(Node):

    def __init__(self):
        super().__init__('g1_hud_node')
        self.declare_parameter('corridor_topic', '/nearby_corridors')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('stems_topic', '/forest_density/stems_per_ha')
        self.declare_parameter('basal_topic', '/forest_density/basal_area')
        # Corridor data older than this much travel is no longer trusted (see hud_data).
        self.declare_parameter('stale_meters', 5.0)
        # Density not updated for this long is no longer shown (see _fresh).
        self.declare_parameter('density_timeout_s', 5.0)
        self.declare_parameter('dry_run', False)

        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.stale_meters = float(self.get_parameter('stale_meters').value)
        self.density_timeout_s = float(self.get_parameter('density_timeout_s').value)
        self.dry_run = bool(self.get_parameter('dry_run').value)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # Written by the subscription (ROS thread), read by the display loop
        # (asyncio thread).
        self._lock = threading.Lock()
        self._points = None        # [(x, y), ...] closest points; None until the first message
        self._received_at = None   # machine (x, y) when those points arrived
        self._stems = None         # (stems/ha, monotonic time received); None until the first message
        self._basal = None         # (m²/ha, monotonic time received)

        self._status = None
        self._density_status = None

        topic = self.get_parameter('corridor_topic').value
        stems_topic = self.get_parameter('stems_topic').value
        basal_topic = self.get_parameter('basal_topic').value
        self.create_subscription(PoseArray, topic, self._on_corridors, 10)
        self.create_subscription(Float32, stems_topic, self._on_stems, 10)
        self.create_subscription(Float32, basal_topic, self._on_basal, 10)
        self.get_logger().info(
            f'listening on {topic}, heading from TF {self.map_frame} -> {self.base_frame}, '
            f'density from {stems_topic} and {basal_topic}')

    def _machine_pose(self):
        """(x, y, yaw) of the machine in the map frame, or None while TF can't tell."""
        try:
            t = self._tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        p, q = t.transform.translation, t.transform.rotation
        return p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def _on_corridors(self, msg: PoseArray):
        points = [(pose.position.x, pose.position.y) for pose in msg.poses]
        pose = self._machine_pose()
        with self._lock:
            self._points = points
            self._received_at = None if pose is None else (pose[0], pose[1])

    def _on_stems(self, msg: Float32):
        with self._lock:
            self._stems = (float(msg.data), time.monotonic())

    def _on_basal(self, msg: Float32):
        with self._lock:
            self._basal = (float(msg.data), time.monotonic())

    def _fresh(self, sample):
        """
        The value if it arrived within density_timeout_s, else None ("--").

        tree_counter_node publishes after every scan it processes, several
        times a second, so a gap this long means it has stopped (no LiDAR, no
        TF, or the node is down) and the last number would be a stale guess.
        Wall-clock time, so it behaves the same in simulation.
        """
        if sample is None:
            return None
        value, received = sample
        return value if time.monotonic() - received <= self.density_timeout_s else None

    def _report(self, status: str):
        """Log the reason the HUD shows what it shows, once per change."""
        if status != self._status:
            self._status = status
            self.get_logger().info(status)

    def _report_density(self, status: str):
        """Same as _report, for the density half of the display."""
        if status != self._density_status:
            self._density_status = status
            self.get_logger().info(status)

    def hud_data(self) -> dict:
        """
        Values for the glasses. Never invents a number: a side shows "--"
        (None) when there is no corridor there, both do while the corridor
        data can't be trusted, and the density shows "--" while
        tree_counter_node isn't publishing.
        """
        with self._lock:
            stems, basal = self._fresh(self._stems), self._fresh(self._basal)
        if stems is None or basal is None:
            self._report_density('no fresh density from tree_counter_node: showing "--"')
        else:
            self._report_density('density live')
        data = {'stems_ha': stems, 'basal_area': basal, 'left_m': None, 'right_m': None}

        pose = self._machine_pose()
        if pose is None:
            self._report(f'no TF {self.map_frame} -> {self.base_frame} yet: showing "--"')
            return data
        x, y, yaw = pose

        with self._lock:
            if self._points is None:
                points = None
            else:
                if self._received_at is None:
                    # The points arrived before TF did; date them from now.
                    self._received_at = (x, y)
                points, received_at = self._points, self._received_at
        if points is None:
            self._report('waiting for /nearby_corridors from path-assistant: showing "--"')
            return data

        # path-assistant publishes after every metre driven and stays quiet
        # while the machine stands still, so silence alone means nothing. But
        # having driven further than stale_meters without a new message means
        # it has stopped updating, and its points are no longer the nearest.
        moved = math.hypot(x - received_at[0], y - received_at[1])
        if moved > self.stale_meters:
            self._report(f'no corridor update for {moved:.0f} m of travel '
                         f'(is path-assistant running?): showing "--"')
            return data

        data['left_m'], data['right_m'] = nearest_per_side((x, y), yaw, points)
        self._report(f'live: {len(points)} corridor(s) in range')
        return data


def _spin(node: Node):
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass


def main(args=None):
    rclpy.init(args=args)
    node = G1HudNode()
    try:
        if node.dry_run:
            node.create_timer(g1_display.POLL_SECONDS,
                              lambda: node.get_logger().info(f'HUD: {node.hud_data()}'))
            _spin(node)
        else:
            # ROS callbacks in the background, Bluetooth (asyncio) in the foreground.
            threading.Thread(target=_spin, args=(node,), daemon=True).start()
            asyncio.run(g1_display.run(node.hud_data))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
