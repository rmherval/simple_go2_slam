"""Relay the Go2 deskewed lidar cloud into base_link.

/utlidar/cloud_deskewed is published in Unitree's own odom frame, placed
there with Unitree's internal pose. Converting it back to base_link with any
other odom -> base_link transform (for example an EKF) rotates the scan by
the difference between the two estimates. This node therefore undoes the
placement with the very same Unitree pose (/utlidar/robot_odom, interpolated
at the cloud's stamp) and publishes the cloud directly in base_link, so the
scan no longer depends on which node publishes the odom -> base_link TF.
"""

import array
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

_NUMPY_TYPES = {
    PointField.INT8: 'i1',
    PointField.UINT8: 'u1',
    PointField.INT16: 'i2',
    PointField.UINT16: 'u2',
    PointField.INT32: 'i4',
    PointField.UINT32: 'u4',
    PointField.FLOAT32: 'f4',
    PointField.FLOAT64: 'f8',
}


def cloud_dtype(fields, point_step, is_bigendian):
    """Build a numpy structured dtype matching a PointCloud2 layout."""
    prefix = '>' if is_bigendian else '<'
    names, formats, offsets = [], [], []
    for field in fields:
        base = prefix + _NUMPY_TYPES[field.datatype]
        names.append(field.name)
        formats.append(base if field.count <= 1 else (base, field.count))
        offsets.append(field.offset)
    return np.dtype({
        'names': names,
        'formats': formats,
        'offsets': offsets,
        'itemsize': point_step,
    })


def quaternion_to_matrix(q):
    """Rotation matrix from a normalized quaternion [x, y, z, w]."""
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def interpolate_pose(t0, q0, t1, q1, alpha):
    """Linear position and normalized-lerp orientation between two poses."""
    translation = t0 + alpha * (t1 - t0)
    if np.dot(q0, q1) < 0.0:
        q1 = -q1
    q = q0 + alpha * (q1 - q0)
    return translation, q / np.linalg.norm(q)


def flatten_pose(translation, q):
    """Keep x, y and yaw only, as the 2D EKF did (z = 0, no roll/pitch).

    The height band of pointcloud_to_laserscan is then measured from a
    level plane, so body pitch while walking does not tilt the scan slice
    into the floor or above the obstacles at long range.
    """
    x, y, z, w = q
    yaw = np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    flat_q = np.array([0.0, 0.0, np.sin(yaw / 2.0), np.cos(yaw / 2.0)])
    return np.array([translation[0], translation[1], 0.0]), flat_q


def world_to_body(points, translation, rotation):
    """Express Nx3 world points in the body frame: R^T (p - t)."""
    return (points - translation) @ rotation


class CloudRelay(Node):
    def __init__(self):
        super().__init__('cloud_relay')
        self.declare_parameter('time_offset_seconds', 0.0)
        self.declare_parameter('cloud_world_frame', 'odom')
        self.declare_parameter('output_frame', 'base_link')
        self.declare_parameter('max_odom_gap', 0.1)
        self.declare_parameter('flatten_to_2d', True)
        # The L1 gives few points per frame. Clouds are in the odom frame,
        # so the last N frames can be merged before slicing the scan.
        self.declare_parameter('accumulate_clouds', 3)
        self.time_offset = float(
            self.get_parameter('time_offset_seconds').value
        )
        self.cloud_world_frame = str(
            self.get_parameter('cloud_world_frame').value
        )
        self.output_frame = str(self.get_parameter('output_frame').value)
        self.flatten_to_2d = bool(self.get_parameter('flatten_to_2d').value)
        self.max_odom_gap_ns = int(
            float(self.get_parameter('max_odom_gap').value) * 1e9
        )

        # (stamp_ns, translation[3], quaternion[4]) from /utlidar/robot_odom
        self.odom_buffer = deque(maxlen=500)
        # Clouds waiting for an odometry message newer than their stamp.
        self.pending = deque(maxlen=5)
        self.history = deque(
            maxlen=max(1, int(self.get_parameter('accumulate_clouds').value))
        )
        self.warned_frame = False

        self.pub = self.create_publisher(
            PointCloud2, '/cloud_local', qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, '/utlidar/robot_odom', self.odom_callback,
            qos_profile_sensor_data
        )
        self.create_subscription(
            PointCloud2, '/utlidar/cloud_deskewed', self.cloud_callback,
            qos_profile_sensor_data
        )
        self.get_logger().info(
            f'CloudRelay: {self.cloud_world_frame} -> {self.output_frame} '
            f'with /utlidar/robot_odom, time offset {self.time_offset:.3f} s.'
        )

    @staticmethod
    def stamp_ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def odom_callback(self, msg: Odometry):
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        self.odom_buffer.append((
            self.stamp_ns(msg.header.stamp),
            np.array([p.x, p.y, p.z]),
            np.array([o.x, o.y, o.z, o.w]),
        ))
        self.process_pending()

    def cloud_callback(self, msg: PointCloud2):
        if msg.header.frame_id != self.cloud_world_frame:
            if not self.warned_frame:
                self.get_logger().warning(
                    f'Cloud frame is "{msg.header.frame_id}", expected '
                    f'"{self.cloud_world_frame}". Relaying it unchanged.'
                )
                self.warned_frame = True
            self.publish(msg)
            return
        self.pending.append(msg)
        self.process_pending()

    def lookup_pose(self, stamp):
        """Pose at stamp, 'wait' if odom has not reached it yet, or None."""
        if not self.odom_buffer or stamp > self.odom_buffer[-1][0]:
            return 'wait'
        if stamp < self.odom_buffer[0][0]:
            return None
        previous = self.odom_buffer[0]
        for current in self.odom_buffer:
            if current[0] >= stamp:
                gap = current[0] - previous[0]
                if gap > self.max_odom_gap_ns:
                    return None
                alpha = 0.0 if gap == 0 else (stamp - previous[0]) / gap
                return interpolate_pose(
                    previous[1], previous[2], current[1], current[2], alpha
                )
            previous = current
        return None

    def process_pending(self):
        while self.pending:
            msg = self.pending[0]
            pose = self.lookup_pose(self.stamp_ns(msg.header.stamp))
            if isinstance(pose, str):
                return
            self.pending.popleft()
            if pose is None:
                self.get_logger().warning(
                    'No Unitree odometry around this cloud stamp; dropped.',
                    throttle_duration_sec=2.0,
                )
                continue
            if self.flatten_to_2d:
                pose = flatten_pose(*pose)
            self.publish(self.to_body(msg, *pose))

    def to_body(self, msg, translation, quaternion):
        if msg.row_step != msg.width * msg.point_step:
            raise ValueError('Padded PointCloud2 rows are not supported')
        dtype = cloud_dtype(msg.fields, msg.point_step, msg.is_bigendian)
        points = np.frombuffer(
            bytes(msg.data), dtype=dtype, count=msg.width * msg.height
        ).copy()
        if self.history and self.history[-1].dtype != dtype:
            self.history.clear()
        self.history.append(points)
        # Fill a preallocated array: np.concatenate would drop the padding
        # in the point layout and break point_step.
        merged = np.empty(sum(len(c) for c in self.history), dtype=dtype)
        start = 0
        for chunk in self.history:
            merged[start:start + len(chunk)] = chunk
            start += len(chunk)
        xyz = np.stack(
            [merged['x'], merged['y'], merged['z']], axis=1
        ).astype(np.float64)
        body = world_to_body(
            xyz, translation, quaternion_to_matrix(quaternion)
        )
        merged['x'] = body[:, 0]
        merged['y'] = body[:, 1]
        merged['z'] = body[:, 2]
        out = PointCloud2()
        out.header = msg.header
        out.header.frame_id = self.output_frame
        out.height = 1
        out.width = len(merged)
        out.fields = msg.fields
        out.is_bigendian = msg.is_bigendian
        out.point_step = msg.point_step
        out.row_step = msg.point_step * len(merged)
        out.is_dense = msg.is_dense
        out.data = array.array('B', merged.tobytes())
        return out

    def publish(self, msg):
        if self.time_offset != 0.0:
            msg.header.stamp = (
                rclpy.time.Time.from_msg(msg.header.stamp)
                + rclpy.time.Duration(seconds=self.time_offset)
            ).to_msg()
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CloudRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
