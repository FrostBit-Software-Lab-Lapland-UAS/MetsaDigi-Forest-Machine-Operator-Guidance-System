"""
Tree counter node: forest density from LiDAR, drawn in RViz.

- An 11 m circle around the vehicle (the sample plot).
- A trunk cylinder for every confirmed tree: diameter = DBH, colour by what the LiDAR sees now
  (green = seen, grey = occluded or out of view, yellow = missing).
  A felled tree becomes a red disc.
- Stems/ha, basal area (m²/ha) and trees in the plot as std_msgs/Float32 (3 s rolling mean),
  and as text next to the circle.

Trees are detected and mapped in the odom frame, and all markers go to
/forest_density/markers in odom too; RViz shows them in map (the "ForestDensity" display in
metsakone.rviz). odom is continuous, while map -> odom moves whenever the GNSS correction
changes; a tree map kept in map would then no longer line up with new scans, and standing
trees would look felled. The stem detection itself is in forest_density_core.py.
"""

import math
from collections import deque

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from data_analyzer import forest_density_core as fdc

ODOM_FRAME = 'odom'       # tree map and markers
VEHICLE_FRAME = 'base_footprint'
MARKER_TOPIC = '/forest_density/markers'
RADIUS = fdc.SAMPLE_RADIUS
SEGMENTS = 72

TRUNK_HEIGHT = 4.0       # drawn trunk length from the ground (m)
TEXT_HEIGHT = 1.8        # line height of the plot numbers next to the circle (m)
# A scan waits in a queue until TF has the sensor pose at the scan's stamp (the EKF's
# odom -> base_footprint can lag the scans by seconds). It's dropped if its pose still
# isn't there when the newest scan is MAX_WAIT_S newer.
MAX_WAIT_S = 5.0
MAX_PENDING = 100

TRUNK_COLORS = {
    'seen': (0.1, 0.8, 0.2),
    'occluded': (0.6, 0.6, 0.6),
    'out_of_view': (0.6, 0.6, 0.6),
    'missing': (1.0, 0.85, 0.0),
}
FELLED_COLOR = (0.9, 0.1, 0.1)


class TreeCounterNode(Node):

    def __init__(self):
        super().__init__('tree_counter_node')
        self.declare_parameter('lidar_topic', '/ouster/points')
        # Ouster beam width correction for the stem diameters: true on the real sensor,
        # false in CARLA (its rays have no width).
        self.declare_parameter('apply_beam_correction', False)
        lidar_topic = self.get_parameter('lidar_topic').value
        fdc.APPLY_BEAM_CORRECTION = bool(self.get_parameter('apply_beam_correction').value)

        self.estimator = fdc.ForestDensityEstimator(seed=0)
        self.drawn_tree_ids = set()
        self.pending = deque()   # scans waiting for their TF, oldest first
        # Plot numbers around base_footprint, the same centre as the circle in RViz
        # (the core's own metrics are centred on the LiDAR, about 1 m further forward).
        self.plot_metrics = fdc.RollingMetrics(fdc.METRIC_WINDOW_S)

        # Own spin thread, so the TF buffer keeps filling while the node is busy with a scan
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)

        self.marker_pub = self.create_publisher(MarkerArray, MARKER_TOPIC, 10)
        self.stems_pub = self.create_publisher(Float32, '/forest_density/stems_per_ha', 10)
        self.basal_pub = self.create_publisher(Float32, '/forest_density/basal_area', 10)
        self.trees_pub = self.create_publisher(Float32, '/forest_density/trees_in_plot', 10)

        self.create_subscription(PointCloud2, lidar_topic, self.lidar_callback,
                                 qos_profile_sensor_data)
        self.create_timer(0.05, self.process_pending)
        self.create_timer(0.5, self.circle_callback)
        self.get_logger().info(
            f'forest density: {lidar_topic} -> {MARKER_TOPIC} in {ODOM_FRAME}, '
            f'beam correction {fdc.APPLY_BEAM_CORRECTION}')

    # ------------------------------------------------------------------ LiDAR

    def lookup_in_odom(self, frame, stamp):
        """Pose of frame in odom at the given stamp, as a 4 x 4 matrix."""
        return self.to_matrix(self.tf_buffer.lookup_transform(ODOM_FRAME, frame, stamp))

    @staticmethod
    def to_matrix(tf):
        tr, q = tf.transform.translation, tf.transform.rotation
        return fdc.transform_to_matrix(tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w)

    @staticmethod
    def stamp_s(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def lidar_callback(self, msg):
        self.pending.append(msg)
        if len(self.pending) > MAX_PENDING:
            self.pending.popleft()
            self.get_logger().warning(
                f'more than {MAX_PENDING} scans waiting for TF, dropping the oldest',
                throttle_duration_sec=5.0)
        self.process_pending()

    def process_pending(self):
        """Process the waiting scans in order, as far as TF has their poses."""
        while self.pending:
            msg = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            try:
                sensor_to_odom = self.lookup_in_odom(msg.header.frame_id, stamp)
                vehicle_to_odom = self.lookup_in_odom(VEHICLE_FRAME, stamp)
            except TransformException as e:
                waited = self.stamp_s(self.pending[-1]) - self.stamp_s(msg)
                if waited <= MAX_WAIT_S:
                    return   # TF may still arrive; try again later
                self.pending.popleft()
                self.get_logger().warning(
                    f'no TF {ODOM_FRAME} -> {msg.header.frame_id} for a scan after waiting '
                    f'{waited:.1f} s, dropped it: {e}', throttle_duration_sec=5.0)
                continue

            self.pending.popleft()
            self.process_scan(msg, sensor_to_odom, vehicle_to_odom)

    def process_scan(self, msg, sensor_to_odom, vehicle_to_odom):
        stamp_s = self.stamp_s(msg)
        result = self.estimator.process(fdc.pointcloud2_to_xyz(msg), sensor_to_odom, stamp_s)

        centre = (float(vehicle_to_odom[0, 3]), float(vehicle_to_odom[1, 3]))
        in_plot, stems_ha, ba_ha = self.estimator.tree_map.get_metrics(centre, RADIUS)
        self.plot_metrics.add(stamp_s, stems_ha, ba_ha, len(in_plot))

        for tid, _frame, x, y, reason in result['felled']:
            self.get_logger().info(f'tree {tid} felled at ({x:.1f}, {y:.1f}): {reason}')
        if result['detected'] or result['felled']:
            self.publish_trees()
        self.publish_density()

    def publish_density(self):
        stats = self.plot_metrics.window_stats()
        if stats is None:
            return
        (stems_ha, basal_area, trees_in_plot), _std = stats
        self.stems_pub.publish(Float32(data=float(stems_ha)))
        self.basal_pub.publish(Float32(data=float(basal_area)))
        self.trees_pub.publish(Float32(data=float(trees_in_plot)))
        self.get_logger().info(
            f'{trees_in_plot:.1f} trees in plot, {stems_ha:.0f} stems/ha, '
            f'{basal_area:.1f} m2/ha, {len(self.drawn_tree_ids)} trees on the map',
            throttle_duration_sec=10.0)

    # ------------------------------------------------------------------ markers

    def publish_trees(self):
        markers = []
        drawn = set()
        for tid, tree in self.estimator.tree_map.trees.items():
            if tree['hits'] < fdc.CONFIRM_HITS:
                continue
            markers.append(self.trunk_marker(tid, tree))
            drawn.add(tid)

        # Trees the core dropped since the last update
        for tid in self.drawn_tree_ids - drawn:
            gone = Marker()
            gone.header.frame_id = ODOM_FRAME
            gone.ns = 'trees'
            gone.id = int(tid)
            gone.action = Marker.DELETE
            markers.append(gone)
        self.drawn_tree_ids = drawn

        if markers:
            self.marker_pub.publish(MarkerArray(markers=markers))

    def trunk_marker(self, tid, tree):
        dbh = 2.0 * fdc.GlobalTreeMap.tree_radius(tree)
        m = Marker()
        m.header.frame_id = ODOM_FRAME
        m.ns = 'trees'
        m.id = int(tid)
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        m.pose.position.x = float(tree['x'])
        m.pose.position.y = float(tree['y'])
        m.pose.orientation.w = 1.0
        if tree['status'] == 'felled':
            # Red disc on the ground where the tree stood
            m.scale.x = m.scale.y = dbh + 0.3
            m.scale.z = 0.1
            m.pose.position.z = float(tree['ground_z']) + 0.05
            color = FELLED_COLOR
        else:
            m.scale.x = m.scale.y = dbh
            m.scale.z = TRUNK_HEIGHT
            m.pose.position.z = float(tree['ground_z']) + TRUNK_HEIGHT / 2.0
            color = TRUNK_COLORS.get(tree.get('vis_state', 'seen'), TRUNK_COLORS['seen'])
        m.color.r, m.color.g, m.color.b = color
        m.color.a = 0.9
        return m

    def circle_callback(self):
        try:
            vehicle_to_odom = self.lookup_in_odom(VEHICLE_FRAME, Time())
        except TransformException as e:
            self.get_logger().warning(f'no TF {ODOM_FRAME} -> {VEHICLE_FRAME}: {e}',
                                      throttle_duration_sec=5.0)
            return

        cx, cy, cz = (float(v) for v in vehicle_to_odom[:3, 3])

        circle = Marker()
        circle.header.frame_id = ODOM_FRAME
        circle.ns = 'plot'
        circle.id = 0
        circle.type = Marker.LINE_STRIP
        circle.action = Marker.ADD
        circle.pose.orientation.w = 1.0
        circle.scale.x = 0.08
        circle.color.r, circle.color.g, circle.color.b, circle.color.a = 0.2, 0.6, 1.0, 1.0
        for i in range(SEGMENTS + 1):
            a = 2.0 * math.pi * i / SEGMENTS
            circle.points.append(Point(x=cx + RADIUS * math.cos(a),
                                       y=cy + RADIUS * math.sin(a), z=cz + 0.05))

        self.marker_pub.publish(MarkerArray(markers=[circle, self.info_text(cx, cy, cz)]))

    def info_text(self, cx, cy, cz):
        """Plot numbers as text just outside the circle (north edge), facing the camera."""
        stats = self.plot_metrics.window_stats()
        # In Finnish; no ä/ö, because RViz draws marker text byte by byte and UTF-8
        # umlauts may come out as garbage. Decimal comma as in Finnish.
        if stats is None:
            text = 'Odotetaan LiDAR-dataa'
        else:
            (stems_ha, basal_area, trees_in_plot), _std = stats
            felled = sum(1 for t in self.estimator.tree_map.trees.values()
                         if t['status'] == 'felled')
            lines = [f'Puita koealalla: {trees_in_plot:.0f}',
                     f'Runkoluku: {stems_ha:.0f} kpl/ha',
                     f'Pohjapinta-ala: {basal_area:.1f} m2/ha'.replace('.', ',')]
            if felled:
                lines.append(f'Kaadettuja puita: {felled}')
            text = '\n'.join(lines)

        m = Marker()
        m.header.frame_id = ODOM_FRAME
        m.ns = 'plot_text'
        m.id = 0
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.x = cx
        m.pose.position.y = cy + RADIUS + TEXT_HEIGHT * 2.5
        m.pose.position.z = cz + 2.0 * TEXT_HEIGHT   # keeps the text block above the ground
        m.pose.orientation.w = 1.0
        m.scale.z = TEXT_HEIGHT   # height of one line of text (m)
        m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 0.0, 0.0, 1.0   # black
        m.text = text
        return m


def main(args=None):
    rclpy.init(args=args)
    node = TreeCounterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
