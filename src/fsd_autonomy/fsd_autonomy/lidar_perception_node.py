"""Real-time Pillar-CenterPoint 3D LiDAR cone perception node (Nightmare Mode).

Subscribes to `/lidar/points` from BetterLiDAR.Gazebo (AT128P), runs ground-leveling +
ROI filtering + GPU PyTorch Pillar-CenterPoint inference via a persistent worker process,
and publishes:
  - `/perception/lidar_cones` (ConeDetections in base_link): all live neural-network cone detections
  - `/map/cones`              (ConeDetections in base_link): high-confidence detections replacing map_node
"""

import math
import os
import struct
import subprocess
import time
from pathlib import Path
from typing import Optional

import numpy as np

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from fsd_common_msgs.msg import Cone, ConeDetections
from sensor_msgs.msg import PointCloud2


class LidarPerceptionNode(Node):
    """Deep-learning LiDAR 3D cone detector & color classifier replacing simulated map_node."""

    def __init__(self):
        super().__init__('lidar_perception_node')

        default_share = Path(get_package_share_directory('fsd_autonomy'))
        default_weights = str(default_share / 'models' / 'pillar_centerpoint_betterlidar.pth')

        self.declare_parameter('lidar_topic', '/lidar/points')
        self.declare_parameter('pytorch_python', '/home/fyr/anaconda3/envs/pytorch/bin/python')
        self.declare_parameter('weights_path', default_weights)
        self.declare_parameter('score_thresh', 0.38)
        self.declare_parameter('slam_score_thresh', 0.45)
        self.declare_parameter('slam_max_range', 22.0)
        self.declare_parameter('viz_max_range', 36.0)
        self.declare_parameter('lidar_offset_x', 0.65)
        self.declare_parameter('lidar_offset_y', 0.0)
        self.declare_parameter('ground_z_cut', 0.025)
        self.declare_parameter('publish_to_map_cones', True)

        self.lidar_topic = str(self.get_parameter('lidar_topic').value)
        self.pytorch_python = str(self.get_parameter('pytorch_python').value)
        self.weights_path = str(self.get_parameter('weights_path').value)
        self.score_thresh = float(self.get_parameter('score_thresh').value)
        self.slam_score_thresh = float(self.get_parameter('slam_score_thresh').value)
        self.slam_max_range = float(self.get_parameter('slam_max_range').value)
        self.viz_max_range = float(self.get_parameter('viz_max_range').value)
        self.lidar_offset_x = float(self.get_parameter('lidar_offset_x').value)
        self.lidar_offset_y = float(self.get_parameter('lidar_offset_y').value)
        self.ground_z_cut = float(self.get_parameter('ground_z_cut').value)
        self.publish_to_map_cones = bool(self.get_parameter('publish_to_map_cones').value)

        self.worker: Optional[subprocess.Popen] = None
        self._start_worker()

        # Publishers
        cones_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.live_det_pub = self.create_publisher(ConeDetections, '/perception/lidar_cones', 10)
        self.map_cones_pub = self.create_publisher(ConeDetections, '/map/cones', cones_qos)

        # Subscribe with depth=1 so we always process the freshest LiDAR scan
        pc_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.pc_sub = self.create_subscription(
            PointCloud2, self.lidar_topic, self.on_pointcloud, pc_qos
        )
        # Also subscribe with RELIABLE in case ros_gz_bridge uses reliable publisher QoS
        pc_qos_rel = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pc_sub_rel = self.create_subscription(
            PointCloud2, self.lidar_topic, self.on_pointcloud, pc_qos_rel
        )

        self.last_stamp_ns: int = -1
        self.frame_count: int = 0
        self.lat_sum_ms: float = 0.0
        self.last_log_t: float = time.time()

        self.get_logger().info(
            f'lidar_perception_node ready (weights={Path(self.weights_path).name}, '
            f'replace_map_node={self.publish_to_map_cones})'
        )

    def _start_worker(self):
        worker_script = str(Path(__file__).resolve().parent / 'lidar_infer_worker.py')
        if not os.path.exists(self.weights_path):
            raise FileNotFoundError(f'Pillar-CenterPoint weights not found: {self.weights_path}')

        cmd = [
            self.pytorch_python,
            '-u',
            worker_script,
            '--weights',
            self.weights_path,
            '--thresh',
            str(self.score_thresh),
        ]
        # Clean environment so pytorch conda env doesn't inherit ros_jazzy python paths
        env = os.environ.copy()
        env.pop('PYTHONPATH', None)
        env.pop('LD_PRELOAD', None)

        self.worker = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            env=env,
        )
        ready_line = self.worker.stderr.readline().decode('utf-8', errors='ignore').strip()
        if not ready_line.startswith('READY'):
            err_tail = self.worker.stderr.read().decode('utf-8', errors='ignore')
            raise RuntimeError(f'GPU inference worker failed to start: {ready_line}\n{err_tail}')
        self.get_logger().info(f'GPU Pillar-CenterPoint worker started: {ready_line}')

    @staticmethod
    def _read_exact(stream, nbytes: int) -> bytes:
        buf = bytearray()
        while len(buf) < nbytes:
            chunk = stream.read(nbytes - len(buf))
            if not chunk:
                return b''
            buf.extend(chunk)
        return bytes(buf)

    def _infer_gpu(self, pts_roi: np.ndarray) -> np.ndarray:
        if self.worker is None or self.worker.poll() is not None:
            return np.zeros((0, 8), dtype=np.float32)

        n_pts = len(pts_roi)
        self.worker.stdin.write(struct.pack('<I', n_pts))
        if n_pts > 0:
            self.worker.stdin.write(np.ascontiguousarray(pts_roi, dtype=np.float32).tobytes())
        self.worker.stdin.flush()

        hdr = self._read_exact(self.worker.stdout, 4)
        if not hdr:
            return np.zeros((0, 8), dtype=np.float32)
        (k_dets,) = struct.unpack('<I', hdr)
        if k_dets == 0:
            return np.zeros((0, 8), dtype=np.float32)
        payload = self._read_exact(self.worker.stdout, k_dets * 32)
        if not payload:
            return np.zeros((0, 8), dtype=np.float32)
        return np.frombuffer(payload, dtype=np.float32).reshape(k_dets, 8).copy()

    def on_pointcloud(self, msg: PointCloud2):
        # Deduplicate dual-QoS subscription by message timestamp
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp_ns == self.last_stamp_ns:
            return
        self.last_stamp_ns = stamp_ns

        t0 = time.perf_counter()
        raw = np.frombuffer(msg.data, dtype=np.float32)
        if raw.size < 400:
            return
        pts = raw.reshape(-1, 4).copy()

        # Estimate ground plane z_lidar and level points to z_ground = 0
        low_mask = pts[:, 2] < -0.42
        z_ground = float(np.median(pts[low_mask, 2])) if np.count_nonzero(low_mask) >= 50 else -0.55
        pts[:, 2] -= z_ground

        # Pre-filter to ROI above ground noise before IPC transfer (~600-1200 pts = ~15 KB)
        roi_mask = (
            (pts[:, 0] >= 0.0) & (pts[:, 0] < 40.0)
            & (pts[:, 1] >= -20.0) & (pts[:, 1] < 20.0)
            & (pts[:, 2] >= self.ground_z_cut) & (pts[:, 2] < 1.0)
        )
        pts_roi = pts[roi_mask]

        dets = self._infer_gpu(pts_roi)
        dt_ms = (time.perf_counter() - t0) * 1000.0

        live_msg = ConeDetections()
        live_msg.header.stamp = msg.header.stamp
        live_msg.header.frame_id = 'base_link'

        slam_msg = ConeDetections()
        slam_msg.header.stamp = msg.header.stamp
        slam_msg.header.frame_id = 'base_link'

        for row in dets:
            cls_id, score, lx, ly = int(row[0]), float(row[1]), float(row[2]), float(row[3])
            rng = math.hypot(lx, ly)
            if rng < 0.8 or rng > self.viz_max_range:
                continue

            # Transform lidar_link -> base_link
            bx = lx + self.lidar_offset_x
            by = ly + self.lidar_offset_y
            color = 'blue' if cls_id == 0 else 'yellow'

            c = Cone()
            c.position.x = bx
            c.position.y = by
            c.position.z = 0.0
            c.color = color
            c.pose_confidence = score
            c.color_confidence = score
            live_msg.cone_detections.append(c)

            if rng <= self.slam_max_range and score >= self.slam_score_thresh:
                slam_msg.cone_detections.append(c)

        self.live_det_pub.publish(live_msg)
        if self.publish_to_map_cones:
            self.map_cones_pub.publish(slam_msg)

        self.frame_count += 1
        self.lat_sum_ms += dt_ms
        now = time.time()
        if now - self.last_log_t >= 3.0:
            avg_ms = self.lat_sum_ms / max(1, self.frame_count)
            self.get_logger().info(
                f'LiDAR Pillar-CenterPoint: {len(live_msg.cone_detections)} live cones '
                f'({len(slam_msg.cone_detections)} -> SLAM <= {self.slam_max_range:.0f}m) | '
                f'avg={avg_ms:.1f}ms ({1000.0/max(0.1, avg_ms):.0f} FPS cap)'
            )
            self.frame_count = 0
            self.lat_sum_ms = 0.0
            self.last_log_t = now

    def destroy_node(self):
        if self.worker is not None and self.worker.poll() is None:
            try:
                self.worker.stdin.close()
                self.worker.terminate()
                self.worker.wait(timeout=2.0)
            except Exception:
                self.worker.kill()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LidarPerceptionNode()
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
