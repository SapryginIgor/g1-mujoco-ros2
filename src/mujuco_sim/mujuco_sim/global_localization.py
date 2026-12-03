#!/usr/bin/env python3
"""3D global localization against a saved FAST-LIO map.

ICP-matches FAST-LIO's scan against the map and broadcasts TF map -> camera_init.
ROS 2 port of HViktorTsoi/FAST_LIO_LOCALIZATION. See LOCALIZATION.md.
"""

import copy
import time
from pathlib import Path

import numpy as np
import open3d as o3d
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

MAP_VOXEL_SIZE = 0.4
SCAN_VOXEL_SIZE = 0.1
DISPLAY_VOXEL_SIZE = 0.1
FREQ_LOCALIZATION = 0.5   # Hz
LOCALIZATION_TH = 0.95    # minimum ICP fitness to accept a match
FOV = 6.28                # rad, 360° for Mid360
FOV_FAR = 40.0            # m

MAP_FRAME = 'map'
ODOM_FRAME = 'camera_init'


def quat_to_rot(x, y, z, w):
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ])


def rot_to_quat(R):
    """Shepperd's method; returns (x, y, z, w)."""
    trace = np.trace(R)
    if trace > 0:
        s = 2.0 * np.sqrt(trace + 1.0)
        return np.array([(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s])
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        return np.array([0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s])
    if R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        return np.array([(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s])
    s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
    return np.array([(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s])


def pose_to_mat(msg):
    """Message with .pose.pose (Odometry, PoseWithCovarianceStamped) -> 4x4."""
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(q.x, q.y, q.z, q.w)
    T[:3, 3] = [p.x, p.y, p.z]
    return T


def xy_yaw_to_mat(x, y, yaw):
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(0.0, 0.0, np.sin(yaw / 2), np.cos(yaw / 2))
    T[:2, 3] = [x, y]
    return T


def inverse_se3(T):
    T_inv = np.eye(4)
    T_inv[:3, :3] = T[:3, :3].T
    T_inv[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return T_inv


def to_cloud(points):
    pc = o3d.geometry.PointCloud()
    pc.points = o3d.utility.Vector3dVector(points)
    return pc


def registration_at_scale(scan, map_pc, initial, scale):
    result = o3d.pipelines.registration.registration_icp(
        scan.voxel_down_sample(SCAN_VOXEL_SIZE * scale),
        map_pc.voxel_down_sample(MAP_VOXEL_SIZE * scale),
        1.0 * scale, initial,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(),
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=20),
    )
    return result.transformation, result.fitness


def crop_map_in_fov(map_pc, T_map_to_odom, odom_msg):
    """Map points the lidar could currently see."""
    T_lidar_to_map = inverse_se3(T_map_to_odom @ pose_to_mat(odom_msg))
    pts = np.asarray(map_pc.points)
    pts_lidar = (T_lidar_to_map[:3, :3] @ pts.T).T + T_lidar_to_map[:3, 3]
    x, y = pts_lidar[:, 0], pts_lidar[:, 1]
    mask = (x < FOV_FAR) & (np.abs(np.arctan2(y, x)) < FOV / 2)
    if FOV < np.pi:
        mask &= x > 0
    return to_cloud(pts[mask])


class GlobalLocalizationNode(Node):
    def __init__(self):
        super().__init__('global_localization_node')
        self.cur_scan = None
        self.cur_odom = None
        self.T_map_to_odom = np.eye(4)
        self.localized = False

        self.pub_scan = self.create_publisher(PointCloud2, '/cur_scan_in_map', 1)
        self.pub_submap = self.create_publisher(PointCloud2, '/submap', 1)
        self.pub_map_to_odom = self.create_publisher(Odometry, '/map_to_odom', 1)
        self.pub_marker = self.create_publisher(Marker, '/localization_marker', 1)
        # Published once; latched so RViz started later still gets it
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_global_map = self.create_publisher(PointCloud2, '/global_map', latched)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.declare_parameter('map_path', '')
        # dynamic_typing: launch arguments arrive as the string "[x, y, yaw]"
        self.declare_parameter('initial_pose', [0.0, 0.0, 0.0], ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('wait_for_initial_pose', False)

        self.load_map(self.get_parameter('map_path').value)
        self.initial_guess = self.get_initial_guess()

        # Callbacks only run inside spin(), so fetch the first scan/odometry directly
        self.get_logger().info('Waiting for FAST-LIO (/cloud_registered, /Odometry) ...')
        ok_scan, scan_msg = wait_for_message(PointCloud2, self, '/cloud_registered')
        ok_odom, odom_msg = wait_for_message(Odometry, self, '/Odometry')
        if not (ok_scan and ok_odom):
            raise RuntimeError('First scan/odometry not received')
        self.cb_scan(scan_msg)
        self.cb_odom(odom_msg)

        if self.localize():
            self.get_logger().info('Initialized: first match accepted')
        else:
            self.get_logger().warn('First match rejected; retrying. Check initial_pose / map_path.')

        self.create_subscription(PointCloud2, '/cloud_registered', self.cb_scan, 1)
        self.create_subscription(Odometry, '/Odometry', self.cb_odom, 1)
        self.create_timer(1.0 / FREQ_LOCALIZATION, self.localize)
        # TF lookups need recent stamps, so re-send far more often than ICP runs
        self.create_timer(0.05, self.broadcast_tf)

    def load_map(self, map_path):
        if not map_path or not Path(map_path).is_file():
            raise RuntimeError(f"map_path '{map_path}' is not a file")
        full_map = o3d.io.read_point_cloud(map_path)
        if not full_map.has_points():
            raise RuntimeError(f"map '{map_path}' has no points")
        self.global_map = full_map.voxel_down_sample(MAP_VOXEL_SIZE)
        self.get_logger().info(f'Loaded {map_path}: {len(full_map.points)} points, '
                               f'{len(self.global_map.points)} after downsampling')

        display = np.asarray(full_map.voxel_down_sample(DISPLAY_VOXEL_SIZE).points)
        header = Header(frame_id=MAP_FRAME, stamp=self.get_clock().now().to_msg())
        self.pub_global_map.publish(point_cloud2.create_cloud_xyz32(header, display))

    def get_initial_guess(self):
        if self.get_parameter('wait_for_initial_pose').value:
            self.get_logger().info('Waiting for 2D Pose Estimate on /initialpose ...')
            ok, msg = wait_for_message(PoseWithCovarianceStamped, self, '/initialpose')
            if not ok:
                raise RuntimeError('Initial pose not received')
            # Valid as map -> camera_init only while FAST-LIO is still near its start pose
            return pose_to_mat(msg)

        raw = self.get_parameter('initial_pose').value
        if isinstance(raw, str):
            raw = raw.strip('[] ').split(',')
        x, y, yaw = (float(v) for v in raw)
        self.get_logger().info(f'Initial guess x={x:.2f} y={y:.2f} yaw={yaw:.2f}')
        return xy_yaw_to_mat(x, y, yaw)

    def localize(self):
        """ICP the latest scan against the map; on success update T_map_to_odom."""
        scan, odom = copy.copy(self.cur_scan), self.cur_odom
        guess = self.T_map_to_odom if self.localized else self.initial_guess

        tic = time.time()
        submap = crop_map_in_fov(self.global_map, guess, odom)
        header = Header(frame_id=MAP_FRAME, stamp=odom.header.stamp)
        self.pub_submap.publish(point_cloud2.create_cloud_xyz32(header, np.asarray(submap.points)[::10]))

        T, _ = registration_at_scale(scan, submap, guess, scale=5)
        T, fitness = registration_at_scale(scan, submap, T, scale=1)
        dt = time.time() - tic

        if fitness <= LOCALIZATION_TH:
            self.get_logger().warn(f'Match rejected: fitness {fitness:.3f} ({dt:.2f} s)')
            return False

        self.T_map_to_odom = T
        self.localized = True
        x, y, z = T[:3, 3]
        yaw = np.degrees(np.arctan2(T[1, 0], T[0, 0]))
        self.get_logger().info(f'Match OK: fitness {fitness:.3f}, map->camera_init '
                               f'x={x:.3f} y={y:.3f} z={z:.3f} yaw={yaw:.1f}° ({dt:.2f} s)')

        msg = Odometry()
        msg.header = header
        msg.child_frame_id = ODOM_FRAME
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        p.x, p.y, p.z = float(x), float(y), float(z)
        q.x, q.y, q.z, q.w = (float(v) for v in rot_to_quat(T[:3, :3]))
        self.pub_map_to_odom.publish(msg)
        return True

    def broadcast_tf(self):
        if not self.localized:
            return  # no 'map' frame until a match is verified
        T = self.T_map_to_odom
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = MAP_FRAME
        t.child_frame_id = ODOM_FRAME
        tr, rot = t.transform.translation, t.transform.rotation
        tr.x, tr.y, tr.z = (float(v) for v in T[:3, 3])
        rot.x, rot.y, rot.z, rot.w = (float(v) for v in rot_to_quat(T[:3, :3]))
        self.tf_broadcaster.sendTransform(t)

    def publish_marker(self, odom_msg):
        x, y, z = (self.T_map_to_odom @ pose_to_mat(odom_msg))[:3, 3]
        m = Marker()
        m.header.frame_id = MAP_FRAME
        m.header.stamp = odom_msg.header.stamp
        m.ns, m.id = 'localization', 0  # fixed id: RViz moves one sphere instead of adding new ones
        m.type, m.action = Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.4
        if self.localized:
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.0, 1.0, 1.0
        else:
            m.color.r, m.color.g, m.color.b, m.color.a = 0.5, 0.5, 0.5, 0.6
        self.pub_marker.publish(m)

    def cb_odom(self, msg):
        self.cur_odom = msg
        self.publish_marker(msg)

    def cb_scan(self, msg):
        # FAST-LIO already publishes this scan in camera_init, not the lidar frame
        msg.header.frame_id = ODOM_FRAME
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub_scan.publish(msg)
        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        self.cur_scan = to_cloud(xyz.astype(np.float64))


def main(args=None):
    rclpy.init(args=args)
    node = GlobalLocalizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
