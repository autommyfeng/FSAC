"""Adaptive Pure Pursuit + Stanley lateral & longitudinal controller (open-loop & closed-loop)."""

import math
from typing import Optional

import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, Float64MultiArray

from fsd_autonomy.geo_utils import quaternion_to_yaw, wrap_angle


class ControllerNode(Node):
    """Tracks /planning/path & /planning/velocity_profile and commands /controller/cmd."""

    def __init__(self):
        super().__init__('controller_node')

        self.declare_parameter('wheel_base', 1.60)
        self.declare_parameter('max_steer_rad', 0.50)
        self.declare_parameter('ld_base', 2.0)
        self.declare_parameter('ld_gain', 0.35)
        self.declare_parameter('ld_min', 2.0)
        self.declare_parameter('ld_max', 5.2)
        self.declare_parameter('stanley_gain', 0.25)
        self.declare_parameter('speed_preview_m', 5.5)
        self.declare_parameter('max_accel', 2.2)
        self.declare_parameter('max_decel', 4.0)
        self.declare_parameter('control_hz', 50.0)
        self.declare_parameter('map_frame', 'map')

        self.wheel_base = float(self.get_parameter('wheel_base').value)
        self.max_steer_rad = float(self.get_parameter('max_steer_rad').value)
        self.ld_base = float(self.get_parameter('ld_base').value)
        self.ld_gain = float(self.get_parameter('ld_gain').value)
        self.ld_min = float(self.get_parameter('ld_min').value)
        self.ld_max = float(self.get_parameter('ld_max').value)
        self.stanley_gain = float(self.get_parameter('stanley_gain').value)
        self.speed_preview_m = float(self.get_parameter('speed_preview_m').value)
        self.max_accel = float(self.get_parameter('max_accel').value)
        self.max_decel = float(self.get_parameter('max_decel').value)
        self.control_hz = float(self.get_parameter('control_hz').value)
        self.map_frame = str(self.get_parameter('map_frame').value)

        self.car_x: Optional[float] = None
        self.car_y: Optional[float] = None
        self.car_yaw: Optional[float] = None
        self.car_v: float = 0.0

        self.path_xy: Optional[np.ndarray] = None
        self.path_yaw: Optional[np.ndarray] = None
        self.path_v: Optional[np.ndarray] = None
        self.path_ds: float = 0.4
        self.is_closed: bool = False

        self.cmd_v: float = 0.0
        self.prev_idx: Optional[int] = None
        self.lap_count: int = 0
        self.lap_start_time: Optional[float] = None
        self.last_lap_time: float = 0.0
        self.total_steps: int = 0
        self.cte_sq_sum: float = 0.0
        self.cte_max: float = 0.0
        self.passed_halfway: bool = False

        self.odom_sub = self.create_subscription(Odometry, '/vehicle/odom', self.on_odom, 20)
        self.path_sub = self.create_subscription(Path, '/planning/path', self.on_path, 10)
        self.vel_sub = self.create_subscription(
            Float64MultiArray, '/planning/velocity_profile', self.on_vel_profile, 10
        )
        self.closed_sub = self.create_subscription(Bool, '/planning/is_closed', self.on_is_closed, 10)

        self.cmd_pub = self.create_publisher(Twist, '/controller/cmd', 20)
        self.target_pub = self.create_publisher(PointStamped, '/control/lookahead_point', 20)
        self.metrics_pub = self.create_publisher(Float64MultiArray, '/control/metrics', 10)

        self.timer = self.create_timer(1.0 / self.control_hz, self.on_control)
        self.get_logger().info('controller_node initialized (Adaptive Pure Pursuit + Stanley blend)')

    def on_is_closed(self, msg: Bool):
        was_closed = self.is_closed
        self.is_closed = bool(msg.data)
        if self.is_closed and not was_closed:
            # Reset index tracker cleanly on transition from Lap-1 exploration to closed-loop racing
            self.prev_idx = None
            self.passed_halfway = False
            self.lap_count = max(self.lap_count, 1)
            now_sec = self.get_clock().now().nanoseconds * 1e-9
            if self.lap_start_time is not None:
                self.last_lap_time = now_sec - self.lap_start_time
                self.lap_start_time = now_sec
                rmse = math.sqrt(self.cte_sq_sum / max(1, self.total_steps))
                self.get_logger().info(
                    f'Completed Exploration Lap 1 in {self.last_lap_time:.2f}s -> Switched to Closed-Loop Racing '
                    f'(CTE RMSE={rmse:.3f}m, max={self.cte_max:.3f}m)'
                )

    def on_odom(self, msg: Odometry):
        self.car_x = float(msg.pose.pose.position.x)
        self.car_y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.car_yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.car_v = float(msg.twist.twist.linear.x)

    def on_path(self, msg: Path):
        if len(msg.poses) < 4:
            return
        xy = np.array(
            [[p.pose.position.x, p.pose.position.y] for p in msg.poses],
            dtype=np.float64,
        )
        yaws = np.array(
            [
                quaternion_to_yaw(
                    p.pose.orientation.x,
                    p.pose.orientation.y,
                    p.pose.orientation.z,
                    p.pose.orientation.w,
                )
                for p in msg.poses
            ],
            dtype=np.float64,
        )
        diffs = np.linalg.norm(np.diff(xy, axis=0), axis=1)
        if len(diffs) > 0:
            self.path_ds = max(0.05, float(np.median(diffs)))
        if not self.is_closed:
            # Open-loop paths re-anchor as map grows, so always find fresh nearest index
            self.prev_idx = None
        self.path_xy = xy
        self.path_yaw = yaws

    def on_vel_profile(self, msg: Float64MultiArray):
        if len(msg.data) >= 4:
            self.path_v = np.array(msg.data, dtype=np.float64)

    def _find_nearest_index(self) -> int:
        n = len(self.path_xy)
        car = np.array([self.car_x, self.car_y], dtype=np.float64)

        if self.is_closed and self.prev_idx is not None and self.prev_idx < n:
            win = 25
            idxs = np.array([(self.prev_idx + k) % n for k in range(-win, win + 1)])
            d2 = np.sum((self.path_xy[idxs] - car) ** 2, axis=1)
            local_best = int(idxs[int(np.argmin(d2))])
            if float(np.min(d2)) < 16.0:
                return local_best

        d2_all = np.sum((self.path_xy - car) ** 2, axis=1)
        return int(np.argmin(d2_all))

    def on_control(self):
        if self.car_x is None or self.path_xy is None:
            return

        n = len(self.path_xy)
        nearest_idx = self._find_nearest_index()
        now_sec = self.get_clock().now().nanoseconds * 1e-9

        if self.lap_start_time is None:
            self.lap_start_time = now_sec

        # Lap counting only on closed-loop racing track
        if self.is_closed:
            if nearest_idx > n // 3 and nearest_idx < (2 * n) // 3:
                self.passed_halfway = True
            if self.passed_halfway and self.prev_idx is not None:
                if self.prev_idx > int(0.8 * n) and nearest_idx < int(0.2 * n):
                    self.lap_count += 1
                    self.last_lap_time = now_sec - self.lap_start_time
                    self.lap_start_time = now_sec
                    self.passed_halfway = False
                    rmse = math.sqrt(self.cte_sq_sum / max(1, self.total_steps))
                    self.get_logger().info(
                        f'Completed Lap {self.lap_count} in {self.last_lap_time:.2f}s '
                        f'(CTE RMSE={rmse:.3f}m, max={self.cte_max:.3f}m)'
                    )

        self.prev_idx = nearest_idx

        px, py = self.path_xy[nearest_idx]
        pyaw = float(self.path_yaw[nearest_idx])
        dx_err = self.car_x - px
        dy_err = self.car_y - py
        cte = -math.sin(pyaw) * dx_err + math.cos(pyaw) * dy_err

        self.total_steps += 1
        self.cte_sq_sum += cte * cte
        self.cte_max = max(self.cte_max, abs(cte))

        v_eff = max(0.0, self.car_v)
        ld = float(np.clip(self.ld_base + self.ld_gain * v_eff, self.ld_min, self.ld_max))

        steps_ahead = max(1, int(round(ld / self.path_ds)))
        if self.is_closed:
            target_idx = (nearest_idx + steps_ahead) % n
        else:
            target_idx = min(n - 1, nearest_idx + steps_ahead)
        tx, ty = float(self.path_xy[target_idx, 0]), float(self.path_xy[target_idx, 1])

        dx = tx - self.car_x
        dy = ty - self.car_y
        c = math.cos(self.car_yaw)
        s = math.sin(self.car_yaw)
        local_x = c * dx + s * dy
        local_y = -s * dx + c * dy
        dist_sq = max(0.25, local_x * local_x + local_y * local_y)

        kappa_pp = 2.0 * local_y / dist_sq
        heading_err = wrap_angle(pyaw - self.car_yaw)
        stanley_steer = math.atan2(-self.stanley_gain * cte, v_eff + 1.5)
        kappa_stanley = math.tan(stanley_steer) / self.wheel_base
        kappa_cmd = 0.85 * kappa_pp + 0.15 * (kappa_stanley + 0.2 * heading_err / self.wheel_base)

        if self.path_v is not None and len(self.path_v) == n:
            preview_steps = max(2, int(round(self.speed_preview_m / self.path_ds)))
            if self.is_closed:
                preview_idxs = [(nearest_idx + k) % n for k in range(preview_steps)]
            else:
                preview_idxs = [min(n - 1, nearest_idx + k) for k in range(preview_steps)]
            v_target = float(np.min(self.path_v[preview_idxs]))
        else:
            v_target = 3.5

        if abs(cte) > 0.8:
            v_target *= max(0.55, 1.0 - 0.25 * (abs(cte) - 0.8))

        dt = 1.0 / self.control_hz
        if v_target > self.cmd_v:
            self.cmd_v = min(v_target, self.cmd_v + self.max_accel * dt)
        else:
            self.cmd_v = max(v_target, self.cmd_v - self.max_decel * dt)

        max_kappa = math.tan(self.max_steer_rad) / self.wheel_base
        kappa_clamped = float(np.clip(kappa_cmd, -max_kappa, max_kappa))
        omega = self.cmd_v * kappa_clamped

        cmd = Twist()
        cmd.linear.x = float(self.cmd_v)
        cmd.angular.z = float(omega)
        self.cmd_pub.publish(cmd)

        now_msg = self.get_clock().now().to_msg()
        pt_msg = PointStamped()
        pt_msg.header.stamp = now_msg
        pt_msg.header.frame_id = self.map_frame
        pt_msg.point.x = tx
        pt_msg.point.y = ty
        pt_msg.point.z = 0.2
        self.target_pub.publish(pt_msg)

        metrics = Float64MultiArray()
        metrics.data = [
            float(self.car_v),
            float(cte),
            float(self.lap_count),
            float(self.last_lap_time),
            float(self.cmd_v),
        ]
        self.metrics_pub.publish(metrics)


def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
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
