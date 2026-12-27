"""Delaunay centerline planner supporting both Lap-1 online LiDAR exploration and Lap-2+ closed-loop racing."""

import math
from typing import List, Optional, Tuple

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial import Delaunay

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from fsd_common_msgs.msg import ConeDetections
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, Float64MultiArray
from visualization_msgs.msg import Marker

from fsd_autonomy.geo_utils import quaternion_to_yaw, yaw_to_quaternion


class PlannerNode(Node):
    """Generates smooth racing centerline: open-loop corridor on Lap 1 -> locked periodic loop on Lap 2+."""

    def __init__(self):
        super().__init__('planner_node')

        self.declare_parameter('min_track_width', 2.2)
        self.declare_parameter('max_track_width', 8.5)
        self.declare_parameter('merge_radius', 0.8)
        self.declare_parameter('max_step_dist', 9.0)
        self.declare_parameter('resample_ds', 0.4)
        self.declare_parameter('local_horizon_m', 18.0)
        self.declare_parameter('v_max', 7.0)
        self.declare_parameter('v_explore', 4.3)
        self.declare_parameter('v_min', 2.2)
        self.declare_parameter('a_lat_max', 4.2)
        self.declare_parameter('a_acc_max', 2.2)
        self.declare_parameter('a_dec_max', 3.5)
        self.declare_parameter('map_frame', 'map')

        self.min_track_width = float(self.get_parameter('min_track_width').value)
        self.max_track_width = float(self.get_parameter('max_track_width').value)
        self.merge_radius = float(self.get_parameter('merge_radius').value)
        self.max_step_dist = float(self.get_parameter('max_step_dist').value)
        self.resample_ds = float(self.get_parameter('resample_ds').value)
        self.local_horizon_m = float(self.get_parameter('local_horizon_m').value)
        self.v_max = float(self.get_parameter('v_max').value)
        self.v_explore = float(self.get_parameter('v_explore').value)
        self.v_min = float(self.get_parameter('v_min').value)
        self.a_lat_max = float(self.get_parameter('a_lat_max').value)
        self.a_acc_max = float(self.get_parameter('a_acc_max').value)
        self.a_dec_max = float(self.get_parameter('a_dec_max').value)
        self.map_frame = str(self.get_parameter('map_frame').value)

        self.car_x: Optional[float] = None
        self.car_y: Optional[float] = None
        self.car_yaw: Optional[float] = None

        self.blue_cones: np.ndarray = np.empty((0, 2))
        self.yellow_cones: np.ndarray = np.empty((0, 2))
        self.last_cone_count: int = 0
        self.last_plan_car_pos: Optional[Tuple[float, float]] = None

        self.path_xy: Optional[np.ndarray] = None
        self.path_yaw: Optional[np.ndarray] = None
        self.path_v: Optional[np.ndarray] = None
        self.is_closed: bool = False
        self.loop_locked: bool = False
        self.delaunay_segments: List[Tuple[np.ndarray, np.ndarray]] = []

        cones_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.odom_sub = self.create_subscription(Odometry, '/vehicle/odom', self.on_odom, 20)
        self.cones_sub = self.create_subscription(
            ConeDetections, '/slam/global_cones', self.on_cones, cones_qos
        )

        self.path_pub = self.create_publisher(Path, '/planning/path', 10)
        self.local_path_pub = self.create_publisher(Path, '/planning/local_path', 10)
        self.vel_pub = self.create_publisher(Float64MultiArray, '/planning/velocity_profile', 10)
        self.closed_pub = self.create_publisher(Bool, '/planning/is_closed', 10)
        self.delaunay_pub = self.create_publisher(Marker, '/planning/delaunay_edges', 10)

        self.timer = self.create_timer(0.1, self.on_timer)
        self.get_logger().info(
            'planner_node initialized (Online Local Exploration -> Closed-Loop Periodic Spline)'
        )

    def on_odom(self, msg: Odometry):
        self.car_x = float(msg.pose.pose.position.x)
        self.car_y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.car_yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)

    def on_cones(self, msg: ConeDetections):
        blues = []
        yellows = []
        for c in msg.cone_detections:
            if c.color == 'blue':
                blues.append([c.position.x, c.position.y])
            elif c.color == 'yellow':
                yellows.append([c.position.x, c.position.y])

        self.blue_cones = np.array(blues, dtype=np.float64) if blues else np.empty((0, 2))
        self.yellow_cones = np.array(yellows, dtype=np.float64) if yellows else np.empty((0, 2))

        if self.loop_locked or self.car_x is None:
            return
        if len(blues) < 2 or len(yellows) < 2:
            return

        total = len(blues) + len(yellows)
        moved = (
            self.last_plan_car_pos is None
            or math.hypot(self.car_x - self.last_plan_car_pos[0], self.car_y - self.last_plan_car_pos[1]) >= 1.5
        )
        if self.path_xy is None or total >= self.last_cone_count + 2 or (not self.is_closed and moved):
            self._plan_centerline(total)

    def _plan_centerline(self, total_cones: int):
        all_pts = np.vstack([self.blue_cones, self.yellow_cones])
        n_blue = len(self.blue_cones)
        is_blue = np.zeros(len(all_pts), dtype=bool)
        is_blue[:n_blue] = True

        try:
            tri = Delaunay(all_pts)
        except Exception as exc:
            self.get_logger().warn(f'Delaunay triangulation failed: {exc}')
            return

        seen_edges = set()
        midpoints = []
        edge_segments = []
        for simplex in tri.simplices:
            for i, j in ((0, 1), (1, 2), (2, 0)):
                a, b = int(simplex[i]), int(simplex[j])
                if a > b:
                    a, b = b, a
                if (a, b) in seen_edges:
                    continue
                seen_edges.add((a, b))
                if is_blue[a] == is_blue[b]:
                    continue
                pa, pb = all_pts[a], all_pts[b]
                length = float(np.linalg.norm(pa - pb))
                if self.min_track_width <= length <= self.max_track_width:
                    midpoints.append(0.5 * (pa + pb))
                    edge_segments.append((pa, pb))

        if len(midpoints) < 3:
            return

        self.delaunay_segments = edge_segments
        mids = np.array(midpoints, dtype=np.float64)
        merged = self._merge_close_points(mids, self.merge_radius)
        if len(merged) < 3:
            return

        ordered, is_closed = self._order_centerline(merged)
        if len(ordered) < 3:
            return

        # For open-loop Lap-1 exploration, anchor path cleanly to current car pose if first midpoint is ahead
        if not is_closed:
            car_pos = np.array([self.car_x, self.car_y], dtype=np.float64)
            car_dir = np.array([math.cos(self.car_yaw), math.sin(self.car_yaw)], dtype=np.float64)
            v0 = ordered[0] - car_pos
            if float(np.dot(v0, car_dir)) > 0.8 and float(np.linalg.norm(v0)) < 8.0:
                ordered = np.vstack([car_pos, ordered])

        xy_smooth, yaw_smooth, kappa = self._fit_spline(ordered, is_closed)
        if xy_smooth is None:
            return

        v_cap = self.v_max if is_closed else min(self.v_max, self.v_explore)
        v_profile = self._compute_velocity_profile(kappa, is_closed, v_cap)

        self.path_xy = xy_smooth
        self.path_yaw = yaw_smooth
        self.path_v = v_profile
        self.is_closed = is_closed
        self.last_cone_count = total_cones
        self.last_plan_car_pos = (self.car_x, self.car_y)

        if is_closed and total_cones >= 58:
            self.loop_locked = True
            self.get_logger().info(
                f'LOOP CLOSED & LOCKED! {len(xy_smooth)} pts, cones={total_cones}, '
                f'length={len(xy_smooth) * self.resample_ds:.1f}m, '
                f'v_range=[{v_profile.min():.2f}, {v_profile.max():.2f}] m/s'
            )
        else:
            self.get_logger().info(
                f'Planned {"closed" if is_closed else "open-loop"} centerline: '
                f'{len(xy_smooth)} pts, cones={total_cones}, '
                f'len={len(xy_smooth) * self.resample_ds:.1f}m, v_cap={v_cap:.1f}m/s'
            )

    @staticmethod
    def _merge_close_points(pts: np.ndarray, radius: float) -> np.ndarray:
        used = np.zeros(len(pts), dtype=bool)
        clusters = []
        r2 = radius * radius
        for i in range(len(pts)):
            if used[i]:
                continue
            d2 = np.sum((pts - pts[i]) ** 2, axis=1)
            members = np.where((d2 <= r2) & (~used))[0]
            used[members] = True
            clusters.append(pts[members].mean(axis=0))
        return np.array(clusters, dtype=np.float64)

    def _order_centerline(self, pts: np.ndarray) -> Tuple[np.ndarray, bool]:
        """Chain midpoints starting near/ahead of vehicle using heading-consistent greedy search."""
        car_pos = np.array([self.car_x, self.car_y], dtype=np.float64)
        car_dir = np.array([math.cos(self.car_yaw), math.sin(self.car_yaw)], dtype=np.float64)

        vecs = pts - car_pos
        dists = np.linalg.norm(vecs, axis=1)
        proj = vecs @ car_dir
        # Prefer nearest midpoint slightly ahead of vehicle
        scores = dists - 0.35 * np.clip(proj, -2.0, 5.0) + np.where(proj < -2.5, 6.0, 0.0)
        start_idx = int(np.argmin(scores))

        visited = np.zeros(len(pts), dtype=bool)
        visited[start_idx] = True
        chain = [start_idx]
        cur_dir = car_dir.copy()

        while True:
            cur_pt = pts[chain[-1]]
            best_idx = -1
            best_cost = float('inf')

            for j in range(len(pts)):
                if visited[j]:
                    continue
                v = pts[j] - cur_pt
                d = float(np.linalg.norm(v))
                if d < 1e-3 or d > self.max_step_dist:
                    continue
                cos_ang = float(np.dot(v / d, cur_dir))
                if cos_ang < 0.15:
                    continue
                cost = d * (1.8 - 0.8 * cos_ang)
                if cost < best_cost:
                    best_cost = cost
                    best_idx = j

            if best_idx == -1:
                break

            step_vec = pts[best_idx] - cur_pt
            step_norm = np.linalg.norm(step_vec)
            if step_norm > 1e-3:
                cur_dir = 0.3 * cur_dir + 0.7 * (step_vec / step_norm)
                cur_dir /= np.linalg.norm(cur_dir)

            visited[best_idx] = True
            chain.append(best_idx)

        ordered = pts[chain]

        # Strict loop-closure criterion: >= 16 waypoints, > 65m arc length, and closes back within step bound
        loop_gap = float(np.linalg.norm(ordered[-1] - ordered[0]))
        total_len = float(np.sum(np.linalg.norm(np.diff(ordered, axis=0), axis=1)))
        is_closed = (len(ordered) >= 16) and (total_len > 65.0) and (loop_gap < self.max_step_dist * 1.2)

        # Verify blue cones lie predominantly on LEFT of path; only flip closed loops (open-loop follows car_dir)
        if is_closed and len(ordered) >= 4:
            left_votes = 0
            for k in range(min(len(ordered) - 1, 20)):
                tangent = ordered[k + 1] - ordered[k]
                if np.linalg.norm(tangent) < 1e-3:
                    continue
                db = np.linalg.norm(self.blue_cones - ordered[k], axis=1)
                nearest_b = self.blue_cones[int(np.argmin(db))]
                cross = tangent[0] * (nearest_b[1] - ordered[k, 1]) - tangent[1] * (nearest_b[0] - ordered[k, 0])
                left_votes += 1 if cross > 0 else -1
            if left_votes < 0:
                ordered = ordered[::-1].copy()

        return ordered, is_closed

    def _fit_spline(
        self, pts: np.ndarray, is_closed: bool
    ) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], Optional[np.ndarray]]:
        keep = [pts[0]]
        for p in pts[1:]:
            if np.linalg.norm(p - keep[-1]) > 0.25:
                keep.append(p)
        if is_closed and np.linalg.norm(keep[-1] - keep[0]) < 0.25:
            keep.pop()
        if len(keep) < 3:
            return None, None, None

        arr = np.array(keep, dtype=np.float64)
        if is_closed and len(arr) >= 6:
            for _ in range(4):
                arr = 0.25 * np.roll(arr, 1, axis=0) + 0.5 * arr + 0.25 * np.roll(arr, -1, axis=0)
        elif len(arr) >= 5:
            for _ in range(3):
                arr[1:-1] = 0.25 * arr[:-2] + 0.5 * arr[1:-1] + 0.25 * arr[2:]

        if is_closed:
            arr = np.vstack([arr, arr[0]])

        diffs = np.diff(arr, axis=0)
        seg_lens = np.linalg.norm(diffs, axis=1)
        s = np.concatenate([[0.0], np.cumsum(seg_lens)])
        total_s = float(s[-1])
        if total_s < 3.0:
            return None, None, None

        bc_type = 'periodic' if is_closed else 'natural'
        cs_x = CubicSpline(s, arr[:, 0], bc_type=bc_type)
        cs_y = CubicSpline(s, arr[:, 1], bc_type=bc_type)

        n_samples = max(12, int(round(total_s / self.resample_ds)))
        s_new = np.linspace(0.0, total_s, n_samples, endpoint=not is_closed)

        x = cs_x(s_new)
        y = cs_y(s_new)
        dx = cs_x(s_new, 1)
        dy = cs_y(s_new, 1)
        ddx = cs_x(s_new, 2)
        ddy = cs_y(s_new, 2)

        yaw = np.arctan2(dy, dx)
        denom = np.power(dx * dx + dy * dy, 1.5) + 1e-9
        kappa = (dx * ddy - dy * ddx) / denom

        return np.column_stack([x, y]), yaw, kappa

    def _compute_velocity_profile(self, kappa: np.ndarray, is_closed: bool, v_cap: float) -> np.ndarray:
        n = len(kappa)
        v = np.sqrt(self.a_lat_max / (np.abs(kappa) + 1e-4))
        v = np.clip(v, self.v_min, v_cap)

        ds = self.resample_ds
        passes = 2 if is_closed else 1

        for _ in range(passes):
            for i in range(n):
                nxt = (i + 1) % n
                if not is_closed and nxt == 0:
                    break
                v_allow = math.sqrt(v[i] * v[i] + 2.0 * self.a_acc_max * ds)
                if v[nxt] > v_allow:
                    v[nxt] = v_allow

        for _ in range(passes):
            for i in range(n - 1, -1, -1):
                prv = (i - 1) % n
                if not is_closed and i == 0:
                    break
                v_allow = math.sqrt(v[i] * v[i] + 2.0 * self.a_dec_max * ds)
                if v[prv] > v_allow:
                    v[prv] = v_allow

        return v

    def on_timer(self):
        if self.path_xy is None or self.car_x is None:
            return

        now = self.get_clock().now().to_msg()
        self.closed_pub.publish(Bool(data=bool(self.is_closed)))

        full_path = Path()
        full_path.header.stamp = now
        full_path.header.frame_id = self.map_frame
        for i in range(len(self.path_xy)):
            ps = PoseStamped()
            ps.header = full_path.header
            ps.pose.position.x = float(self.path_xy[i, 0])
            ps.pose.position.y = float(self.path_xy[i, 1])
            ps.pose.position.z = 0.05
            qx, qy, qz, qw = yaw_to_quaternion(float(self.path_yaw[i]))
            ps.pose.orientation.x = qx
            ps.pose.orientation.y = qy
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            full_path.poses.append(ps)
        self.path_pub.publish(full_path)

        vel_msg = Float64MultiArray()
        vel_msg.data = self.path_v.tolist()
        self.vel_pub.publish(vel_msg)

        d2 = (self.path_xy[:, 0] - self.car_x) ** 2 + (self.path_xy[:, 1] - self.car_y) ** 2
        nearest_idx = int(np.argmin(d2))
        n_local = max(5, int(round(self.local_horizon_m / self.resample_ds)))
        n_total = len(self.path_xy)

        local_path = Path()
        local_path.header = full_path.header
        if self.is_closed:
            for k in range(n_local):
                local_path.poses.append(full_path.poses[(nearest_idx + k) % n_total])
        else:
            end_idx = min(n_total, nearest_idx + n_local)
            for idx in range(nearest_idx, end_idx):
                local_path.poses.append(full_path.poses[idx])
        self.local_path_pub.publish(local_path)

        if self.delaunay_segments:
            m = Marker()
            m.header.stamp = now
            m.header.frame_id = self.map_frame
            m.ns = 'delaunay_edges'
            m.id = 0
            m.type = Marker.LINE_LIST
            m.action = Marker.ADD
            m.scale.x = 0.04
            m.color.r = 0.55
            m.color.g = 0.65
            m.color.b = 0.85
            m.color.a = 0.45
            for pa, pb in self.delaunay_segments:
                m.points.append(Point(x=float(pa[0]), y=float(pa[1]), z=0.02))
                m.points.append(Point(x=float(pb[0]), y=float(pb[1]), z=0.02))
            self.delaunay_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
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
