#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import math
import csv
from pathlib import Path


class WaypointsLogger(Node):

    def __init__(self):
        super().__init__('waypoints_logger')

        # Subscribe to the ego car's odometry
        self.odom_topic = '/ego_racecar/odom'

        # CSV output location
        self.filename = str(
            Path.home() /
            'F1Tenth-Repository/src/waypoints/sepang_waypoints.csv'
        )

        # Minimum distance between recorded waypoints
        self.min_distance = 0.05

        self.waypoints = []
        self.last_position = None

        self.subscription = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.save_waypoint,
            10
        )

        self.get_logger().info('Waypoint recorder started!')
        self.get_logger().info(
            f'Listening to {self.odom_topic}'
        )

    def has_moved_significantly(self, x, y):

        if self.last_position is None:
            return True

        last_x, last_y = self.last_position

        distance = math.sqrt(
            (x - last_x) ** 2 +
            (y - last_y) ** 2
        )

        return distance >= self.min_distance

    def save_waypoint(self, data):

        x = data.pose.pose.position.x
        y = data.pose.pose.position.y

        q = data.pose.pose.orientation

        # Convert quaternion orientation to yaw
        sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1.0 - 2.0 * (q.y ** 2 + q.z ** 2)

        yaw = math.atan2(sin_yaw, cos_yaw)

        if self.has_moved_significantly(x, y):

            self.waypoints.append([x, y, yaw])
            self.last_position = (x, y)

            self.get_logger().info(
                f'Waypoint {len(self.waypoints)}: '
                f'x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}'
            )

    def save_to_file(self):

        if not self.waypoints:
            self.get_logger().warning('No waypoints recorded.')
            return

        output_path = Path(self.filename)
        output_path.parent.mkdir(parents=True, exist_ok=True)

        with open(output_path, 'w', newline='') as file:
            writer = csv.writer(file)

            writer.writerow(['x', 'y', 'w'])
            writer.writerows(self.waypoints)

        self.get_logger().info(
            f'Saved {len(self.waypoints)} waypoints to {self.filename}'
        )


def main(args=None):

    rclpy.init(args=args)

    node = WaypointsLogger()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info('Stopping waypoint recorder...')

    finally:
        node.save_to_file()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
