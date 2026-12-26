"""Localization & cone mapping node: fuses /navsat, /magnetometer, and /map/cones."""

import math
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from fsd_common_msgs.msg import Cone, ConeDetections
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import MagneticField, NavSatFix
from tf2_ros import TransformBroadcaster

from fsd_autonomy.geo_utils import LocalENUConverter, wrap_angle, yaw_to_quaternion


class TrackedCone:
    """Global cone landmark updated via exponential moving average."""

    def __init__(self, x: float, y: float, z: float, color: str):
        self.x = x
        self.y = y
        self.z = z
        self.color = color
        self.count = 1

    def update(self, x: float, y: float, z: float, alpha: float = 0.2):
        self.count += 1
        w = max(alpha, 1.0 / self.count)
        self.x = (1.0 - w) * self.x + w * x
        self.y = (1.0 - w) * self.y + w * y
        self.z = (1.0 - w) * self.z + w * z


class LocalizationNode(Node):
    """Estimates vehicle pose in ENU map frame and maintains global cone map."""

    def __init__(self):
        super().__init__('localization_node')

        self.declare_parameter('origin_lat', 23.1291)
        self.declare_parameter('origin_lon', 113.2644)
        self.declare_parameter('origin_alt', 0.0)
        self.declare_parameter('initial_yaw_rad', 0.0)
        self.declare_parameter('mag_calib_samples', 5)
        self.declare_parameter('cone_assoc_radius', 1.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')

        self.enu = LocalENUConverter(
            self.get_parameter('origin_lat').value,
            self.get_parameter('origin_lon').value,
            self.get_parameter('origin_alt').value,
        )
        self.initial_yaw_rad = float(self.get_parameter('initial_yaw_rad').value)
        self.mag_calib_samples = int(self.get_parameter('mag_calib_samples').value)
        self.cone_assoc_radius = float(self.get_parameter('cone_assoc_radius').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)

        # Vehicle state in map (ENU) frame
        self.pos_x: Optional[float] = None
        self.pos_y: Optional[float] = None
        self.pos_z: float = 0.0
        self.yaw: Optional[float] = None
        self.vx: float = 0.0
        self.wz: float = 0.0

        self.prev_gps_time: Optional[float] = None
        self.prev_x: Optional[float] = None
        self.prev_y: Optional[float] = None
        self.prev_mag_time: Optional[float] = None
        self.prev_yaw: Optional[float] = None

        # Magnetometer heading calibration: measure field vector at spawn heading
        self.mag_ref_samples: List[Tuple[float, float]] = []
        self.mag_zero_angle: Optional[float] = None

        # Global cone landmarks
        self.global_cones: List[TrackedCone] = []

        self.tf_broadcaster = TransformBroadcaster(self)

        cones_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.navsat_sub = self.create_subscription(
            NavSatFix, '/navsat', self.on_navsat, 20
        )
        self.mag_sub = self.create_subscription(
            MagneticField, '/magnetometer', self.on_magnetometer, 20
        )
        self.cones_sub = self.create_subscription(
            ConeDetections, '/map/cones', self.on_cones, cones_qos
        )

        self.odom_pub = self.create_publisher(Odometry, '/vehicle/odom', 20)
        self.pose_pub = self.create_publisher(PoseStamped, '/vehicle/pose', 20)
        self.global_cones_pub = self.create_publisher(
            ConeDetections, '/slam/global_cones', cones_qos
        )

        self.get_logger().info('localization_node initialized (WGS84 ENU + Mag + Cone SLAM)')

    @staticmethod
    def _stamp_to_sec(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def on_magnetometer(self, msg: MagneticField):
        mx = float(msg.magnetic_field.x)
        my = float(msg.magnetic_field.y)
        if math.hypot(mx, my) < 1e-12:
            return

        if self.mag_zero_angle is None:
            self.mag_ref_samples.append((mx, my))
            if len(self.mag_ref_samples) >= self.mag_calib_samples:
                avg_mx = sum(p[0] for p in self.mag_ref_samples) / len(self.mag_ref_samples)
                avg_my = sum(p[1] for p in self.mag_ref_samples) / len(self.mag_ref_samples)
                # At initial_yaw_rad, body-frame magnetic angle is theta_0 = atan2(avg_my, avg_mx)
                # When vehicle rotates CCW by d_yaw, body magnetic vector rotates by -d_yaw.
                self.mag_zero_angle = math.atan2(avg_my, avg_mx) + self.initial_yaw_rad
                self.get_logger().info(
                    f'Magnetometer calibrated: B0=({avg_mx:.3e}, {avg_my:.3e}), '
                    f'ref_angle={math.degrees(self.mag_zero_angle):.2f} deg'
                )
            else:
                # Temporary estimate during first few samples
                self.yaw = self.initial_yaw_rad
                return

        measured_angle = math.atan2(my, mx)
        new_yaw = wrap_angle(self.mag_zero_angle - measured_angle)

        t_now = self._stamp_to_sec(msg.header.stamp)
        if self.prev_mag_time is not None and self.prev_yaw is not None:
            dt = t_now - self.prev_mag_time
            if 0.005 < dt < 0.5:
                raw_wz = wrap_angle(new_yaw - self.prev_yaw) / dt
                self.wz = 0.7 * self.wz + 0.3 * raw_wz

        self.prev_mag_time = t_now
        self.prev_yaw = new_yaw
        self.yaw = new_yaw

    def on_navsat(self, msg: NavSatFix):
        if math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return

        east, north, up = self.enu.to_enu(msg.latitude, msg.longitude, msg.altitude)
        t_now = self._stamp_to_sec(msg.header.stamp)

        if self.prev_gps_time is not None and self.prev_x is not None and self.prev_y is not None:
            dt = t_now - self.prev_gps_time
            if 0.005 < dt < 0.5:
                vx_world = (east - self.prev_x) / dt
                vy_world = (north - self.prev_y) / dt
                if self.yaw is not None:
                    # Project world velocity onto vehicle forward axis
                    v_forward = vx_world * math.cos(self.yaw) + vy_world * math.sin(self.yaw)
                else:
                    v_forward = math.hypot(vx_world, vy_world)
                self.vx = 0.65 * self.vx + 0.35 * v_forward

        self.prev_gps_time = t_now
        self.prev_x = east
        self.prev_y = north

        self.pos_x = east
        self.pos_y = north
        self.pos_z = up

        if self.yaw is not None:
            self._publish_state(msg.header.stamp)

    def _publish_state(self, stamp):
        qx, qy, qz, qw = yaw_to_quaternion(self.yaw)

        # Broadcast TF: map -> base_link
        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.map_frame
        tf_msg.child_frame_id = self.base_frame
        tf_msg.transform.translation.x = self.pos_x
        tf_msg.transform.translation.y = self.pos_y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x = qx
        tf_msg.transform.rotation.y = qy
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_msg)

        # Publish PoseStamped
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = self.map_frame
        pose_msg.pose.position.x = self.pos_x
        pose_msg.pose.position.y = self.pos_y
        pose_msg.pose.position.z = 0.0
        pose_msg.pose.orientation.x = qx
        pose_msg.pose.orientation.y = qy
        pose_msg.pose.orientation.z = qz
        pose_msg.pose.orientation.w = qw
        self.pose_pub.publish(pose_msg)

        # Publish Odometry
        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = self.map_frame
        odom_msg.child_frame_id = self.base_frame
        odom_msg.pose.pose = pose_msg.pose
        odom_msg.twist.twist.linear.x = self.vx
        odom_msg.twist.twist.angular.z = self.wz
        self.odom_pub.publish(odom_msg)

    def on_cones(self, msg: ConeDetections):
        if self.pos_x is None or self.pos_y is None or self.yaw is None:
            return
        if self.mag_zero_angle is None:
            return

        c = math.cos(self.yaw)
        s = math.sin(self.yaw)
        r2_thresh = self.cone_assoc_radius * self.cone_assoc_radius

        for det in msg.cone_detections:
            lx = float(det.position.x)
            ly = float(det.position.y)
            lz = float(det.position.z)
            color = det.color

            # Transform base_link -> map
            wx = self.pos_x + c * lx - s * ly
            wy = self.pos_y + s * lx + c * ly
            wz = 0.0

            # Associate with existing landmark of same color
            best_cone = None
            best_d2 = r2_thresh
            for landmark in self.global_cones:
                if landmark.color != color:
                    continue
                d2 = (landmark.x - wx) ** 2 + (landmark.y - wy) ** 2
                if d2 < best_d2:
                    best_d2 = d2
                    best_cone = landmark

            if best_cone is not None:
                best_cone.update(wx, wy, wz)
            else:
                self.global_cones.append(TrackedCone(wx, wy, wz, color))

        # Publish global cone map
        out = ConeDetections()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.map_frame
        for landmark in self.global_cones:
            cone = Cone()
            cone.position.x = landmark.x
            cone.position.y = landmark.y
            cone.position.z = 0.0
            cone.color = landmark.color
            cone.pose_confidence = min(1.0, landmark.count / 10.0)
            cone.color_confidence = 1.0
            out.cone_detections.append(cone)

        self.global_cones_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationNode()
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
