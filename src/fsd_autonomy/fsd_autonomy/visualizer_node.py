"""RViz2 visualization node for cones, vehicle pose, planned curves, lookahead, and HUD."""

from collections import deque
from typing import Deque, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from fsd_common_msgs.msg import ConeDetections
from geometry_msgs.msg import Point, PointStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float64MultiArray
from visualization_msgs.msg import Marker, MarkerArray


class VisualizerNode(Node):
    """Publishes rich RViz2 MarkerArray on /viz/markers."""

    def __init__(self):
        super().__init__('visualizer_node')
        self.declare_parameter('map_frame', 'map')
        self.map_frame = str(self.get_parameter('map_frame').value)

        self.cones: Optional[ConeDetections] = None
        self.odom: Optional[Odometry] = None
        self.local_path: Optional[Path] = None
        self.global_path: Optional[Path] = None
        self.lookahead: Optional[PointStamped] = None
        self.metrics = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.trail: Deque[Tuple[float, float]] = deque(maxlen=600)

        cones_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(ConeDetections, '/slam/global_cones', self.on_cones, cones_qos)
        self.create_subscription(Odometry, '/vehicle/odom', self.on_odom, 20)
        self.create_subscription(Path, '/planning/path', self.on_global_path, 10)
        self.create_subscription(Path, '/planning/local_path', self.on_local_path, 10)
        self.create_subscription(PointStamped, '/control/lookahead_point', self.on_lookahead, 20)
        self.create_subscription(Float64MultiArray, '/control/metrics', self.on_metrics, 10)

        self.markers_pub = self.create_publisher(MarkerArray, '/viz/markers', 10)
        self.timer = self.create_timer(0.05, self.on_timer)
        self.get_logger().info('visualizer_node initialized')

    def on_cones(self, msg: ConeDetections):
        self.cones = msg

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

        # 1. Cone markers (blue & yellow cylinders with bright visibility)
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
                m.pose.position.z = 0.25
                m.pose.orientation.w = 1.0
                m.scale.x = 0.36
                m.scale.y = 0.36
                m.scale.z = 0.50
                if c.color == 'blue':
                    m.color.r = 0.08
                    m.color.g = 0.35
                    m.color.b = 1.00
                elif c.color == 'yellow':
                    m.color.r = 1.00
                    m.color.g = 0.85
                    m.color.b = 0.05
                else:
                    m.color.r = 1.00
                    m.color.g = 0.45
                    m.color.b = 0.05
                m.color.a = 0.95
                arr.markers.append(m)

        # 2. Vehicle body + heading arrow + HUD text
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
            car_box.color.r = 0.95
            car_box.color.g = 0.15
            car_box.color.b = 0.15
            car_box.color.a = 0.95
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
            arrow.scale.x = 1.6
            arrow.scale.y = 0.18
            arrow.scale.z = 0.18
            arrow.color.r = 0.1
            arrow.color.g = 1.0
            arrow.color.b = 0.4
            arrow.color.a = 0.95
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
            hud.pose.position.z = 1.8
            hud.pose.orientation.w = 1.0
            hud.scale.z = 0.65
            hud.color.r = 1.0
            hud.color.g = 1.0
            hud.color.b = 1.0
            hud.color.a = 0.95
            hud.text = (
                f'v={self.metrics[0]:.1f}m/s | CTE={self.metrics[1]:+.2f}m | '
                f'Lap={int(self.metrics[2])}'
            )
            arr.markers.append(hud)

        # 3. Global planned centerline (subtle cyan loop)
        if self.global_path is not None and len(self.global_path.poses) > 1:
            gline = Marker()
            gline.header.stamp = now
            gline.header.frame_id = self.map_frame
            gline.ns = 'paths'
            gline.id = 0
            gline.type = Marker.LINE_STRIP
            gline.action = Marker.ADD
            gline.scale.x = 0.10
            gline.color.r = 0.0
            gline.color.g = 0.85
            gline.color.b = 0.95
            gline.color.a = 0.55
            for p in self.global_path.poses:
                gline.points.append(
                    Point(x=p.pose.position.x, y=p.pose.position.y, z=0.06)
                )
            # Close the loop visually
            first = self.global_path.poses[0].pose.position
            gline.points.append(Point(x=first.x, y=first.y, z=0.06))
            arr.markers.append(gline)

        # 4. Active forward local planned path (vivid red curve like demo-rviz.mp4)
        if self.local_path is not None and len(self.local_path.poses) > 1:
            lline = Marker()
            lline.header.stamp = now
            lline.header.frame_id = self.map_frame
            lline.ns = 'paths'
            lline.id = 1
            lline.type = Marker.LINE_STRIP
            lline.action = Marker.ADD
            lline.scale.x = 0.22
            lline.color.r = 1.0
            lline.color.g = 0.12
            lline.color.b = 0.12
            lline.color.a = 1.0
            for p in self.local_path.poses:
                lline.points.append(
                    Point(x=p.pose.position.x, y=p.pose.position.y, z=0.14)
                )
            arr.markers.append(lline)

        # 5. Driven history trail
        if len(self.trail) > 1:
            tline = Marker()
            tline.header.stamp = now
            tline.header.frame_id = self.map_frame
            tline.ns = 'paths'
            tline.id = 2
            tline.type = Marker.LINE_STRIP
            tline.action = Marker.ADD
            tline.scale.x = 0.08
            tline.color.r = 0.85
            tline.color.g = 1.0
            tline.color.b = 0.85
            tline.color.a = 0.45
            for x, y in self.trail:
                tline.points.append(Point(x=x, y=y, z=0.03))
            arr.markers.append(tline)

        # 6. Lookahead tracking point + tether line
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
            sphere.scale.x = 0.55
            sphere.scale.y = 0.55
            sphere.scale.z = 0.55
            sphere.color.r = 0.15
            sphere.color.g = 1.0
            sphere.color.b = 0.25
            sphere.color.a = 1.0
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
                tether.color.r = 0.2
                tether.color.g = 1.0
                tether.color.b = 0.3
                tether.color.a = 0.8
                tether.points.append(
                    Point(
                        x=self.odom.pose.pose.position.x,
                        y=self.odom.pose.pose.position.y,
                        z=0.30,
                    )
                )
                tether.points.append(
                    Point(
                        x=self.lookahead.point.x,
                        y=self.lookahead.point.y,
                        z=0.28,
                    )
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
