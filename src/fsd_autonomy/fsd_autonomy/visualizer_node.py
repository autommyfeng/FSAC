"""RViz2 visualization node: SLAM map cones, live LiDAR neural-net detections, vehicle, paths, and HUD."""

from collections import deque
import math
from typing import Deque, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from fsd_common_msgs.msg import ConeDetections
from geometry_msgs.msg import Point, PointStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, Float64MultiArray
from visualization_msgs.msg import Marker, MarkerArray

from fsd_autonomy.geo_utils import quaternion_to_yaw


class VisualizerNode(Node):
    """Publishes rich RViz2 MarkerArray on /viz/markers including live LiDAR 3D cone detections."""

    def __init__(self):
        super().__init__('visualizer_node')
        self.declare_parameter('map_frame', 'map')
        self.map_frame = str(self.get_parameter('map_frame').value)

        self.cones: Optional[ConeDetections] = None
        self.live_lidar_cones: Optional[ConeDetections] = None
        self.odom: Optional[Odometry] = None
        self.local_path: Optional[Path] = None
        self.global_path: Optional[Path] = None
        self.is_closed: bool = False
        self.lookahead: Optional[PointStamped] = None
        self.metrics = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.trail: Deque[Tuple[float, float]] = deque(maxlen=600)
        self.prev_live_count: int = 0

        cones_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(ConeDetections, '/slam/global_cones', self.on_cones, cones_qos)
        self.create_subscription(ConeDetections, '/perception/lidar_cones', self.on_live_lidar, 10)
        self.create_subscription(Odometry, '/vehicle/odom', self.on_odom, 20)
        self.create_subscription(Path, '/planning/path', self.on_global_path, 10)
        self.create_subscription(Path, '/planning/local_path', self.on_local_path, 10)
        self.create_subscription(Bool, '/planning/is_closed', self.on_is_closed, 10)
        self.create_subscription(PointStamped, '/control/lookahead_point', self.on_lookahead, 20)
        self.create_subscription(Float64MultiArray, '/control/metrics', self.on_metrics, 10)

        self.markers_pub = self.create_publisher(MarkerArray, '/viz/markers', 10)
        self.timer = self.create_timer(0.05, self.on_timer)
        self.get_logger().info('visualizer_node initialized (SLAM Cones + Live LiDAR 3D Detections + HUD)')

    def on_cones(self, msg: ConeDetections):
        self.cones = msg

    def on_live_lidar(self, msg: ConeDetections):
        self.live_lidar_cones = msg

    def on_is_closed(self, msg: Bool):
        self.is_closed = bool(msg.data)

    def on_odom(self, msg: Odometry):
        self.odom = msg
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        if not self.trail or (x - self.trail[-1][0]) ** 2 + (y - self.trail[-1][1]) ** 2 > 0.09:
            self.trail.append((x, y))

    def on_global_path(self, msg: Path):
        self.global_path = msg

    def on_local_path(self, msg: Path):
        self.local_path = msg

    def on_lookahead(self, msg: PointStamped):
        self.lookahead = msg

    def on_metrics(self, msg: Float64MultiArray):
        if len(msg.data) >= 5:
            self.metrics = list(msg.data)

    def on_timer(self):
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()

        # 1. Persistent SLAM cone map markers (solid blue & yellow cylinders)
        n_map = len(self.cones.cone_detections) if self.cones is not None else 0
        if self.cones is not None:
            for idx, c in enumerate(self.cones.cone_detections):
                m = Marker()
                m.header.stamp = now
                m.header.frame_id = self.map_frame
                m.ns = 'cones'
                m.id = idx
                m.type = Marker.CYLINDER
                m.action = Marker.ADD
                m.pose.position.x = c.position.x
                m.pose.position.y = c.position.y
                m.pose.position.z = 0.22
                m.pose.orientation.w = 1.0
                m.scale.x = 0.34
                m.scale.y = 0.34
                m.scale.z = 0.44
                if c.color == 'blue':
                    m.color.r, m.color.g, m.color.b = 0.08, 0.38, 1.00
                elif c.color == 'yellow':
                    m.color.r, m.color.g, m.color.b = 1.00, 0.85, 0.05
                else:
                    m.color.r, m.color.g, m.color.b = 1.00, 0.45, 0.05
                m.color.a = 0.92
                arr.markers.append(m)

        # 2. Live Pillar-CenterPoint LiDAR 3D detection markers (glowing translucent 3D bboxes + top beacons)
        n_live = 0
        if self.live_lidar_cones is not None and self.odom is not None:
            px = float(self.odom.pose.pose.position.x)
            py = float(self.odom.pose.pose.position.y)
            q = self.odom.pose.pose.orientation
            yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
            cy, sy = math.cos(yaw), math.sin(yaw)

            n_live = len(self.live_lidar_cones.cone_detections)
            for idx, det in enumerate(self.live_lidar_cones.cone_detections):
                wx = px + cy * det.position.x - sy * det.position.y
                wy = py + sy * det.position.x + cy * det.position.y

                # Translucent 3D detection bounding box
                box = Marker()
                box.header.stamp = now
                box.header.frame_id = self.map_frame
                box.ns = 'lidar_detections'
                box.id = idx * 2
                box.type = Marker.CUBE
                box.action = Marker.ADD
                box.pose.position.x = wx
                box.pose.position.y = wy
                box.pose.position.z = 0.25
                box.pose.orientation.w = 1.0
                box.scale.x = 0.56
                box.scale.y = 0.56
                box.scale.z = 0.52
                if det.color == 'blue':
                    box.color.r, box.color.g, box.color.b = 0.0, 0.85, 1.0
                else:
                    box.color.r, box.color.g, box.color.b = 1.0, 1.0, 0.2
                box.color.a = 0.45
                arr.markers.append(box)

                # Bright neon top beacon indicating active neural-net lock
                beacon = Marker()
                beacon.header.stamp = now
                beacon.header.frame_id = self.map_frame
                beacon.ns = 'lidar_detections'
                beacon.id = idx * 2 + 1
                beacon.type = Marker.SPHERE
                beacon.action = Marker.ADD
                beacon.pose.position.x = wx
                beacon.pose.position.y = wy
                beacon.pose.position.z = 0.64
                beacon.pose.orientation.w = 1.0
                beacon.scale.x = 0.22
                beacon.scale.y = 0.22
                beacon.scale.z = 0.22
                beacon.color.r = 0.15 if det.color == 'blue' else 1.0
                beacon.color.g = 1.0
                beacon.color.b = 1.0 if det.color == 'blue' else 0.15
                beacon.color.a = 0.98
                arr.markers.append(beacon)

            # Clear stale live detection markers if count decreased
            for stale_idx in range(n_live, self.prev_live_count):
                for sub in (0, 1):
                    dm = Marker()
                    dm.header.stamp = now
                    dm.header.frame_id = self.map_frame
                    dm.ns = 'lidar_detections'
                    dm.id = stale_idx * 2 + sub
                    dm.action = Marker.DELETE
                    arr.markers.append(dm)
            self.prev_live_count = n_live

        # 3. Vehicle body + heading arrow + live telemetry HUD
        if self.odom is not None:
            car_box = Marker()
            car_box.header.stamp = now
            car_box.header.frame_id = self.map_frame
            car_box.ns = 'vehicle'
            car_box.id = 0
            car_box.type = Marker.CUBE
            car_box.action = Marker.ADD
            car_box.pose = self.odom.pose.pose
            car_box.pose.position.z = 0.30
            car_box.scale.x = 1.65
            car_box.scale.y = 0.90
            car_box.scale.z = 0.35
            car_box.color.r, car_box.color.g, car_box.color.b, car_box.color.a = 0.95, 0.15, 0.15, 0.95
            arr.markers.append(car_box)

            arrow = Marker()
            arrow.header.stamp = now
            arrow.header.frame_id = self.map_frame
            arrow.ns = 'vehicle'
            arrow.id = 1
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose = self.odom.pose.pose
            arrow.pose.position.z = 0.55
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 1.6, 0.18, 0.18
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 0.1, 1.0, 0.4, 0.95
            arr.markers.append(arrow)

            hud = Marker()
            hud.header.stamp = now
            hud.header.frame_id = self.map_frame
            hud.ns = 'vehicle'
            hud.id = 2
            hud.type = Marker.TEXT_VIEW_FACING
            hud.action = Marker.ADD
            hud.pose.position.x = self.odom.pose.pose.position.x
            hud.pose.position.y = self.odom.pose.pose.position.y
            hud.pose.position.z = 1.85
            hud.pose.orientation.w = 1.0
            hud.scale.z = 0.65
            hud.color.r, hud.color.g, hud.color.b, hud.color.a = 1.0, 1.0, 1.0, 0.96
            mode_tag = 'RACE' if self.is_closed else 'MAP'
            hud.text = (
                f'[{mode_tag}] v={self.metrics[0]:.1f}m/s | CTE={self.metrics[1]:+.2f}m | '
                f'Lap={int(self.metrics[2])} | LiDAR:{n_live} Map:{n_map}'
            )
            arr.markers.append(hud)

        # 4. Global planned centerline (cyan)
        if self.global_path is not None and len(self.global_path.poses) > 1:
            gline = Marker()
            gline.header.stamp = now
            gline.header.frame_id = self.map_frame
            gline.ns = 'paths'
            gline.id = 0
            gline.type = Marker.LINE_STRIP
            gline.action = Marker.ADD
            gline.scale.x = 0.10
            gline.color.r, gline.color.g, gline.color.b, gline.color.a = 0.0, 0.85, 0.95, 0.55
            for p in self.global_path.poses:
                gline.points.append(Point(x=p.pose.position.x, y=p.pose.position.y, z=0.06))
            if self.is_closed:
                first = self.global_path.poses[0].pose.position
                gline.points.append(Point(x=first.x, y=first.y, z=0.06))
            arr.markers.append(gline)

        # 5. Active forward local planned path (vivid red)
        if self.local_path is not None and len(self.local_path.poses) > 1:
            lline = Marker()
            lline.header.stamp = now
            lline.header.frame_id = self.map_frame
            lline.ns = 'paths'
            lline.id = 1
            lline.type = Marker.LINE_STRIP
            lline.action = Marker.ADD
            lline.scale.x = 0.22
            lline.color.r, lline.color.g, lline.color.b, lline.color.a = 1.0, 0.12, 0.12, 1.0
            for p in self.local_path.poses:
                lline.points.append(Point(x=p.pose.position.x, y=p.pose.position.y, z=0.14))
            arr.markers.append(lline)

        # 6. Driven history trail
        if len(self.trail) > 1:
            tline = Marker()
            tline.header.stamp = now
            tline.header.frame_id = self.map_frame
            tline.ns = 'paths'
            tline.id = 2
            tline.type = Marker.LINE_STRIP
            tline.action = Marker.ADD
            tline.scale.x = 0.08
            tline.color.r, tline.color.g, tline.color.b, tline.color.a = 0.85, 1.0, 0.85, 0.45
            for x, y in self.trail:
                tline.points.append(Point(x=x, y=y, z=0.03))
            arr.markers.append(tline)

        # 7. Lookahead tracking sphere + tether
        if self.lookahead is not None:
            sphere = Marker()
            sphere.header.stamp = now
            sphere.header.frame_id = self.map_frame
            sphere.ns = 'lookahead'
            sphere.id = 0
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = self.lookahead.point.x
            sphere.pose.position.y = self.lookahead.point.y
            sphere.pose.position.z = 0.28
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.55
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = 0.15, 1.0, 0.25, 1.0
            arr.markers.append(sphere)

            if self.odom is not None:
                tether = Marker()
                tether.header.stamp = now
                tether.header.frame_id = self.map_frame
                tether.ns = 'lookahead'
                tether.id = 1
                tether.type = Marker.LINE_STRIP
                tether.action = Marker.ADD
                tether.scale.x = 0.07
                tether.color.r, tether.color.g, tether.color.b, tether.color.a = 0.2, 1.0, 0.3, 0.8
                tether.points.append(
                    Point(x=self.odom.pose.pose.position.x, y=self.odom.pose.pose.position.y, z=0.30)
                )
                tether.points.append(
                    Point(x=self.lookahead.point.x, y=self.lookahead.point.y, z=0.28)
                )
                arr.markers.append(tether)

        if arr.markers:
            self.markers_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = VisualizerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
