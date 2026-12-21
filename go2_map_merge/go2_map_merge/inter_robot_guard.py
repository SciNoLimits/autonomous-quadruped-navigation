#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy


class InterRobotGuard(Node):

    def __init__(self):
        super().__init__('inter_robot_guard')

        self.declare_parameter('use_sim_time', True)
        self.declare_parameter('stop_distance', 1.5)
        self.declare_parameter('release_distance', 1.8)
        self.declare_parameter('odom_timeout', 0.5)
        self.declare_parameter('command_timeout', 0.5)

        # Both odometry streams originate from Gazebo world coordinates.
        # Their frame names differ, but their coordinate basis is shared.
        self.declare_parameter('assume_shared_odom_origin', True)

        self.stop_distance = float(
            self.get_parameter('stop_distance').value)
        self.release_distance = float(
            self.get_parameter('release_distance').value)
        self.odom_timeout = float(
            self.get_parameter('odom_timeout').value)
        self.command_timeout = float(
            self.get_parameter('command_timeout').value)

        if self.release_distance <= self.stop_distance:
            raise ValueError('release_distance must exceed stop_distance')

        if not self.get_parameter(
                'assume_shared_odom_origin').value:
            raise ValueError(
                'Shared odometry origin not confirmed; refusing to start')

        self.expected_frames = {
            'robot1': 'robot1/odom',
            'robot2': 'robot2/odom',
        }

        self.positions = {}
        self.odom_times = {}
        self.frame_valid = {'robot1': False, 'robot2': False}

        self.commands = {
            'robot1': Twist(),
            'robot2': Twist(),
        }
        self.command_times = {}

        self.stopped_for_proximity = False

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.publishers = {}
        self.subscriptions = []

        for robot in ('robot1', 'robot2'):
            self.publishers[robot] = self.create_publisher(
                Twist, f'/{robot}/cmd_vel_guarded', qos)

            self.subscriptions.append(
                self.create_subscription(
                    Odometry,
                    f'/{robot}/odom',
                    lambda msg, name=robot: self.odom_callback(msg, name),
                    qos))

            self.subscriptions.append(
                self.create_subscription(
                    Twist,
                    f'/{robot}/cmd_vel_nav',
                    lambda msg, name=robot: self.command_callback(msg, name),
                    qos))

        self.timer = self.create_timer(0.05, self.update)

        self.get_logger().info(
            'Inter-robot guard started: '
            f'stop={self.stop_distance:.2f}m, '
            f'release={self.release_distance:.2f}m')

    def now(self):
        return self.get_clock().now()

    def odom_callback(self, msg, robot):
        frame = msg.header.frame_id

        self.frame_valid[robot] = (
            frame == self.expected_frames[robot])

        if not self.frame_valid[robot]:
            self.get_logger().error(
                f'{robot}: unexpected odometry frame "{frame}". '
                'Motion blocked.')
            return

        self.positions[robot] = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
        )
        self.odom_times[robot] = self.now()

    def command_callback(self, msg, robot):
        self.commands[robot] = msg
        self.command_times[robot] = self.now()

    def is_fresh(self, timestamp, timeout):
        if timestamp is None:
            return False
        return (self.now() - timestamp).nanoseconds < int(
            timeout * 1e9)

    def publish_zero(self):
        zero = Twist()
        for robot in ('robot1', 'robot2'):
            self.publishers[robot].publish(zero)

    def update(self):
        # Fail closed if either odometry stream is missing or stale.
        for robot in ('robot1', 'robot2'):
            if not self.frame_valid[robot]:
                self.publish_zero()
                return

            if not self.is_fresh(
                    self.odom_times.get(robot), self.odom_timeout):
                self.publish_zero()
                return

        p1 = self.positions['robot1']
        p2 = self.positions['robot2']

        distance = math.hypot(p1[0] - p2[0], p1[1] - p2[1])

        # Hysteresis prevents rapid stop/resume oscillation.
        if distance <= self.stop_distance:
            if not self.stopped_for_proximity:
                self.get_logger().warn(
                    f'INTER-ROBOT STOP: distance={distance:.2f}m')
            self.stopped_for_proximity = True

        elif distance >= self.release_distance:
            if self.stopped_for_proximity:
                self.get_logger().info(
                    f'Inter-robot distance safe again: {distance:.2f}m')
            self.stopped_for_proximity = False

        if self.stopped_for_proximity:
            self.publish_zero()
            return

        # Do not replay old commands.
        for robot in ('robot1', 'robot2'):
            if self.is_fresh(
                    self.command_times.get(robot),
                    self.command_timeout):
                self.publishers[robot].publish(self.commands[robot])
            else:
                self.publishers[robot].publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = InterRobotGuard()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_zero()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
