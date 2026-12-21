import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener


def quaternion_yaw(q):
    """Extract planar yaw from a quaternion."""
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class MapMerger(Node):

    def __init__(self):
        super().__init__('map_merger')

        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('robot1_map_topic', '/robot1/map')
        self.declare_parameter('robot2_map_topic', '/robot2/map')
        self.declare_parameter('output_topic', '/shared_map')
        self.declare_parameter('resolution', 0.05)
        self.declare_parameter('occupied_threshold', 50)

        self.world_frame = self.get_parameter('world_frame').value
        self.resolution = float(
            self.get_parameter('resolution').value
        )
        self.occupied_threshold = int(
            self.get_parameter('occupied_threshold').value
        )

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.map1 = None
        self.map2 = None

        self.map1_sub = self.create_subscription(
            OccupancyGrid,
            self.get_parameter('robot1_map_topic').value,
            self.map1_callback,
            qos,
        )

        self.map2_sub = self.create_subscription(
            OccupancyGrid,
            self.get_parameter('robot2_map_topic').value,
            self.map2_callback,
            qos,
        )

        self.map_pub = self.create_publisher(
            OccupancyGrid,
            self.get_parameter('output_topic').value,
            qos,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.timer = self.create_timer(
            2.0, self.merge_maps
        )

        self.get_logger().info(
            f'Map merger started. Output: '
            f'{self.get_parameter("output_topic").value}'
        )

    def map1_callback(self, msg):
        self.map1 = msg

    def map2_callback(self, msg):
        self.map2 = msg

    def get_map_transform(self, map_frame):
        transform = self.tf_buffer.lookup_transform(
            self.world_frame,
            map_frame,
            Time(),
        )

        t = transform.transform.translation
        q = transform.transform.rotation

        return t.x, t.y, quaternion_yaw(q)

    def map_to_world(self, x, y, origin, tf):
        ox = origin.position.x
        oy = origin.position.y
        origin_yaw = quaternion_yaw(origin.orientation)

        # Cell position in the OccupancyGrid frame.
        mx = ox + math.cos(origin_yaw) * x - math.sin(origin_yaw) * y
        my = oy + math.sin(origin_yaw) * x + math.cos(origin_yaw) * y

        # Transform into the common world frame.
        tx, ty, tf_yaw = tf

        wx = tx + math.cos(tf_yaw) * mx - math.sin(tf_yaw) * my
        wy = ty + math.sin(tf_yaw) * mx + math.cos(tf_yaw) * my

        return wx, wy

    def merge_maps(self):
        if self.map1 is None or self.map2 is None:
            self.get_logger().info(
                'Waiting for both robot maps...',
                throttle_duration_sec=5.0,
            )
            return

        maps = [self.map1, self.map2]
        transformed_maps = []

        try:
            for grid in maps:
                tf = self.get_map_transform(
                    grid.header.frame_id
                )
                transformed_maps.append((grid, tf))

        except Exception as exc:
            self.get_logger().warning(
                f'Waiting for map transforms: {exc}',
                throttle_duration_sec=5.0,
            )
            return

        # Calculate the combined world-space bounds.
        all_corners = []

        for grid, tf in transformed_maps:
            width = grid.info.width
            height = grid.info.height
            res = grid.info.resolution

            for x, y in [
                (0.0, 0.0),
                (width * res, 0.0),
                (0.0, height * res),
                (width * res, height * res),
            ]:
                all_corners.append(
                    self.map_to_world(
                        x, y, grid.info.origin, tf
                    )
                )

        min_x = min(p[0] for p in all_corners)
        min_y = min(p[1] for p in all_corners)
        max_x = max(p[0] for p in all_corners)
        max_y = max(p[1] for p in all_corners)

        res = self.resolution

        width = math.ceil((max_x - min_x) / res)
        height = math.ceil((max_y - min_y) / res)

        if width <= 0 or height <= 0:
            self.get_logger().error('Invalid merged map dimensions')
            return

        if width * height > 20_000_000:
            self.get_logger().error(
                f'Merged map too large: {width} x {height}'
            )
            return

        merged = [-1] * (width * height)

        # Project known cells from both maps into the shared grid.
        for grid, tf in transformed_maps:
            src_width = grid.info.width
            src_height = grid.info.height
            src_res = grid.info.resolution

            for index, value in enumerate(grid.data):
                if value < 0:
                    continue

                row = index // src_width
                col = index % src_width

                local_x = (col + 0.5) * src_res
                local_y = (row + 0.5) * src_res

                wx, wy = self.map_to_world(
                    local_x,
                    local_y,
                    grid.info.origin,
                    tf,
                )

                out_col = int(math.floor((wx - min_x) / res))
                out_row = int(math.floor((wy - min_y) / res))

                if not (
                    0 <= out_col < width
                    and 0 <= out_row < height
                ):
                    continue

                out_index = out_row * width + out_col
                old_value = merged[out_index]

                if old_value < 0:
                    merged[out_index] = int(value)

                elif (
                    old_value >= self.occupied_threshold
                    or value >= self.occupied_threshold
                ):
                    # Occupied evidence takes precedence.
                    merged[out_index] = max(
                        old_value, int(value)
                    )

                else:
                    # For non-occupied observations, retain
                    # the stronger free-space evidence.
                    merged[out_index] = min(
                        old_value, int(value)
                    )

        output = OccupancyGrid()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = self.world_frame

        output.info.map_load_time = output.header.stamp
        output.info.resolution = res
        output.info.width = width
        output.info.height = height

        output.info.origin.position.x = min_x
        output.info.origin.position.y = min_y
        output.info.origin.position.z = 0.0
        output.info.origin.orientation.w = 1.0

        output.data = merged

        self.map_pub.publish(output)

        known = sum(1 for value in merged if value >= 0)
        occupied = sum(
            1 for value in merged
            if value >= self.occupied_threshold
        )

        self.get_logger().info(
            f'Shared map published: {width}x{height}, '
            f'resolution={res:.3f}, known={known}, '
            f'occupied={occupied}',
            throttle_duration_sec=5.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = MapMerger()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()