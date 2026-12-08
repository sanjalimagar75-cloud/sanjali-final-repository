#!/usr/bin/env python3
import csv
import math
import os

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped


class PurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit_node')

        self.waypoint_file = os.path.expanduser(
            '~/F1Tenth-Repository/src/waypoints/sepang_auto_waypoints.csv'
        )

        self.wheelbase = 0.3302
        self.lookahead = 0.9
        self.speed = 0.8
        self.max_steering = 0.4189

        self.waypoints = self.load_waypoints()

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, '/drive', 10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.pose_callback,
            10
        )

        self.get_logger().info(
            f'Pure Pursuit ready: {len(self.waypoints)} Sepang waypoints loaded. '
            f'Test speed: {self.speed} m/s. Car has not been commanded yet.'
        )

    def load_waypoints(self):
        points = []
        with open(self.waypoint_file, newline='') as file:
            reader = csv.DictReader(file)
            for row in reader:
                points.append((float(row['x']), float(row['y'])))

        if len(points) < 3:
            raise RuntimeError('Not enough waypoints loaded.')

        return points

    def pose_callback(self, msg):
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation

        x = position.x
        y = position.y

        sin_yaw = 2.0 * (
            orientation.w * orientation.z +
            orientation.x * orientation.y
        )
        cos_yaw = 1.0 - 2.0 * (
            orientation.y * orientation.y +
            orientation.z * orientation.z
        )
        yaw = math.atan2(sin_yaw, cos_yaw)

        nearest_index = min(
            range(len(self.waypoints)),
            key=lambda i: (
                (self.waypoints[i][0] - x) ** 2 +
                (self.waypoints[i][1] - y) ** 2
            )
        )

        target = self.waypoints[nearest_index]
        target_distance = 0.0

        for step in range(len(self.waypoints)):
            index = (nearest_index + step) % len(self.waypoints)
            candidate = self.waypoints[index]
            distance = math.hypot(candidate[0] - x, candidate[1] - y)

            if distance >= self.lookahead:
                target = candidate
                target_distance = distance
                break

        if target_distance == 0.0:
            self.publish_stop()
            return

        dx = target[0] - x
        dy = target[1] - y

        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy

        steering = math.atan2(
            2.0 * self.wheelbase * local_y,
            target_distance ** 2
        )

        steering = max(
            -self.max_steering,
            min(self.max_steering, steering)
        )

        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.header.frame_id = 'base_link'
        drive_msg.drive.speed = self.speed
        drive_msg.drive.steering_angle = steering

        self.drive_pub.publish(drive_msg)

    def publish_stop(self):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.speed = 0.0
        msg.drive.steering_angle = 0.0
        self.drive_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuit()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
