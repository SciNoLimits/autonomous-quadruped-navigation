import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from tf2_ros import Buffer, TransformListener, TransformBroadcaster
from geometry_msgs.msg import TransformStamped


def inverse_transform(transform):
    """Invert a rigid transform represented by translation and quaternion."""
    qx = transform.transform.rotation.x
    qy = transform.transform.rotation.y
    qz = transform.transform.rotation.z
    qw = transform.transform.rotation.w

    # Inverse rotation: quaternion conjugate.
    ix, iy, iz, iw = -qx, -qy, -qz, qw

    tx = transform.transform.translation.x
    ty = transform.transform.translation.y
    tz = transform.transform.translation.z

    # Rotate -translation by the inverse rotation.
    # Quaternion-vector rotation, expanded as a rotation matrix.
    r00 = 1.0 - 2.0 * (iy * iy + iz * iz)
    r01 = 2.0 * (ix * iy - iz * iw)
    r02 = 2.0 * (ix * iz + iy * iw)

    r10 = 2.0 * (ix * iy + iz * iw)
    r11 = 1.0 - 2.0 * (ix * ix + iz * iz)
    r12 = 2.0 * (iy * iz - ix * iw)

    r20 = 2.0 * (ix * iz - iy * iw)
    r21 = 2.0 * (iy * iz + ix * iw)
    r22 = 1.0 - 2.0 * (ix * ix + iy * iy)

    return (-(
        r00 * tx + r01 * ty + r02 * tz
    ), -(
        r10 * tx + r11 * ty + r12 * tz
    ), -(
        r20 * tx + r21 * ty + r22 * tz
    ), ix, iy, iz, iw)


class MapAlignment(Node):
    def __init__(self):
        super().__init__('map_alignment')

        self.declare_parameter('world_frame', 'world')
        self.declare_parameter(
            'robots',
            ['robot1', 'robot2']
        )

        self.world_frame = self.get_parameter(
            'world_frame'
        ).value

        self.robots = self.get_parameter(
            'robots'
        ).value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )
        self.tf_broadcaster = TransformBroadcaster(self)

        self.timer = self.create_timer(
            0.1, self.update_transforms
        )

        self.get_logger().info(
            f'Map alignment started. Common frame: {self.world_frame}'
        )

    def update_transforms(self):
        for robot in self.robots:
            map_frame = f'{robot}/map'
            odom_frame = f'{robot}/odom'

            try:
                # Existing RTAB-Map transform: map <- odom.
                map_from_odom = self.tf_buffer.lookup_transform(
                    map_frame,
                    odom_frame,
                    Time()
                )

                # Invert it: world(odom) <- map.
                tx, ty, tz, qx, qy, qz, qw = inverse_transform(
                    map_from_odom
                )

                world_from_map = TransformStamped()
                world_from_map.header.stamp = self.get_clock().now().to_msg()
                world_from_map.header.frame_id = self.world_frame
                world_from_map.child_frame_id = map_frame

                world_from_map.transform.translation.x = tx
                world_from_map.transform.translation.y = ty
                world_from_map.transform.translation.z = tz

                world_from_map.transform.rotation.x = qx
                world_from_map.transform.rotation.y = qy
                world_from_map.transform.rotation.z = qz
                world_from_map.transform.rotation.w = qw

                self.tf_broadcaster.sendTransform(world_from_map)

            except Exception as exc:
                self.get_logger().debug(
                    f'Waiting for {map_frame} <- {odom_frame}: {exc}'
                )


def main(args=None):
    rclpy.init(args=args)
    node = MapAlignment()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
