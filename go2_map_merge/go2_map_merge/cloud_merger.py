#!/usr/bin/env python3

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener


class CloudMerger(Node):

    def __init__(self):
        super().__init__('cloud_merger')

        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('robot1_topic', '/robot1/rtabmap/cloud_map')
        self.declare_parameter('robot2_topic', '/robot2/rtabmap/cloud_map')
        self.declare_parameter('output_topic', '/shared_cloud_map')
        self.declare_parameter('voxel_size', 0.08)
        self.declare_parameter('publish_rate', 1.0)

        self.world_frame = self.get_parameter('world_frame').value
        self.voxel_size = float(self.get_parameter('voxel_size').value)

        if self.voxel_size <= 0.0:
            raise ValueError('voxel_size must be greater than zero')

        self.clouds = {
            'robot1': None,
            'robot2': None,
        }

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(
            PointCloud2,
            self.get_parameter('robot1_topic').value,
            lambda msg: self.cloud_callback('robot1', msg),
            qos,
        )

        self.create_subscription(
            PointCloud2,
            self.get_parameter('robot2_topic').value,
            lambda msg: self.cloud_callback('robot2', msg),
            qos,
        )

        self.publisher = self.create_publisher(
            PointCloud2,
            self.get_parameter('output_topic').value,
            qos,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        rate = float(self.get_parameter('publish_rate').value)
        if rate <= 0.0:
            raise ValueError('publish_rate must be greater than zero')

        self.timer = self.create_timer(1.0 / rate, self.merge_clouds)

        self.get_logger().info(
            f'3D cloud merger started. Output: '
            f'{self.get_parameter("output_topic").value}'
        )

    def cloud_callback(self, robot, msg):
        self.clouds[robot] = msg

    def transform_cloud(self, msg):
        transform = self.tf_buffer.lookup_transform(
            self.world_frame,
            msg.header.frame_id,
            rclpy.time.Time(),
        )

        points = point_cloud2.read_points(
            msg,
            field_names=['x', 'y', 'z', 'rgb'],
            skip_nans=True,
        )

        if points.size == 0:
            return None

        xyz = np.column_stack((
            points['x'],
            points['y'],
            points['z'],
        )).astype(np.float32, copy=False)

        # RTAB-Map stores packed RGB bits in a FLOAT32 field.
        rgb = np.asarray(points['rgb']).view(np.uint32).copy()

        t = transform.transform.translation
        q = transform.transform.rotation

        # Quaternion (x, y, z, w) -> rotation matrix.
        x, y, z, w = q.x, q.y, q.z, q.w

        rotation = np.array([
            [1 - 2 * (y*y + z*z), 2 * (x*y - z*w),
             2 * (x*z + y*w)],
            [2 * (x*y + z*w), 1 - 2 * (x*x + z*z),
             2 * (y*z - x*w)],
            [2 * (x*z - y*w), 2 * (y*z + x*w),
             1 - 2 * (x*x + y*y)],
        ], dtype=np.float32)

        translation = np.array(
            [t.x, t.y, t.z],
            dtype=np.float32,
        )

        xyz_world = xyz @ rotation.T + translation

        # Remove invalid transformed coordinates.
        valid = np.isfinite(xyz_world).all(axis=1)
        xyz_world = xyz_world[valid]
        rgb = rgb[valid]

        if xyz_world.size == 0:
            return None

        # Keep one representative point per voxel.
        voxel_indices = np.floor(
            xyz_world / self.voxel_size
        ).astype(np.int32)

        _, unique_indices = np.unique(
            voxel_indices,
            axis=0,
            return_index=True,
        )

        xyz_world = xyz_world[unique_indices]
        rgb = rgb[unique_indices]

        return xyz_world, rgb

    def make_cloud_message(self, xyz, rgb):
        # Output layout: x, y, z, rgb = 16 bytes per point.
        dtype = np.dtype([
            ('x', '<f4'),
            ('y', '<f4'),
            ('z', '<f4'),
            ('rgb', '<u4'),
        ])

        packed = np.empty(len(xyz), dtype=dtype)

        packed['x'] = xyz[:, 0]
        packed['y'] = xyz[:, 1]
        packed['z'] = xyz[:, 2]
        packed['rgb'] = rgb

        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.world_frame

        msg.height = 1
        msg.width = len(packed)
        msg.fields = [
            PointField(name='x', offset=0,
                       datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4,
                       datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8,
                       datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12,
                       datatype=PointField.FLOAT32, count=1),
        ]

        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = msg.point_step * msg.width
        msg.is_dense = True
        msg.data = packed.tobytes()

        return msg

    def merge_clouds(self):
        if any(cloud is None for cloud in self.clouds.values()):
            return

        transformed = []

        for robot, msg in self.clouds.items():
            try:
                result = self.transform_cloud(msg)

                if result is not None:
                    transformed.append(result)

            except TransformException as exc:
                self.get_logger().warning(
                    f'{robot}: waiting for TF: {exc}'
                )
                return

            except Exception as exc:
                self.get_logger().error(
                    f'{robot}: cloud processing failed: {exc}'
                )
                return

        if len(transformed) != 2:
            return

        xyz = np.concatenate(
            [item[0] for item in transformed],
            axis=0,
        )

        rgb = np.concatenate(
            [item[1] for item in transformed],
            axis=0,
        )

        # Remove duplicate voxels across both robots.
        voxel_indices = np.floor(
            xyz / self.voxel_size
        ).astype(np.int32)

        _, unique_indices = np.unique(
            voxel_indices,
            axis=0,
            return_index=True,
        )

        xyz = xyz[unique_indices]
        rgb = rgb[unique_indices]

        output = self.make_cloud_message(xyz, rgb)
        self.publisher.publish(output)

        self.get_logger().info(
            f'Published shared 3D map: {len(xyz)} points'
        )


def main(args=None):
    rclpy.init(args=args)
    node = CloudMerger()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()