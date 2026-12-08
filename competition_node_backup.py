
import csv
import math
import os

import numpy as np
import rclpy
from std_msgs.msg import Bool

from rclpy.node import Node

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped


class CompetitionController(Node):

    def __init__(self):
        super().__init__('competition_controller')

        # Waypoint configuration
        self.waypoint_file = os.path.expanduser(
            '~/F1Tenth-Repository/src/waypoints/sepang_auto_waypoints.csv'
        )

        self.waypoints = self.load_waypoints()

        # Pure Pursuit parameters
        self.wheelbase = 0.3302
        self.lookahead = 0.9
        self.max_speed = 1.0
        self.max_steering = 0.4189

        # Follow-the-Gap parameters
        self.max_lidar_range = 8.0
        self.stop_distance = 0.45
        self.vehicle_half_width = 0.25
        self.min_gap_points = 20

        self.latest_scan = None
self.race_finished = False

self.finish_sub = self.create_subscription(
    Bool,
    '/race_finished',
    self.finish_callback,
    10
)


        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, '/drive', 10
        )

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.odom_callback,
            10
        )

        self.get_logger().info(
            f'Competition controller ready. '
            f'{len(self.waypoints)} waypoints loaded.'
        )

    def load_waypoints(self):
        points = []

        with open(self.waypoint_file, newline='') as file:
            reader = csv.DictReader(file)

            for row in reader:
                points.append((
                    float(row['x']),
                    float(row['y'])
                ))

        if len(points) < 3:
            raise RuntimeError('Insufficient waypoints.')

        return points

    def scan_callback(self, msg):
        self.latest_scan = msg

    def pure_pursuit(self, msg):

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        x, y = p.x, p.y

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        )

        nearest = min(
            range(len(self.waypoints)),
            key=lambda i:
                (self.waypoints[i][0] - x)**2 +
                (self.waypoints[i][1] - y)**2
        )

        target = None

        for step in range(len(self.waypoints)):

            index = (nearest + step) % len(self.waypoints)

            candidate = self.waypoints[index]

            distance = math.hypot(
                candidate[0] - x,
                candidate[1] - y
            )

            if distance >= self.lookahead:
                target = candidate
                break

        if target is None:
            return 0.0

        dx = target[0] - x
        dy = target[1] - y

        local_y = (
            -math.sin(yaw) * dx +
            math.cos(yaw) * dy
        )

        distance = math.hypot(dx, dy)

        steering = math.atan2(
            2.0 * self.wheelbase * local_y,
            distance**2
        )

        return float(np.clip(
            steering,
            -self.max_steering,
            self.max_steering
        ))

    def obstacle_on_path(self, steering):

        scan = self.latest_scan

        if scan is None:
            return False, float('inf')

        ranges = np.asarray(scan.ranges, dtype=float)

        angles = (
            scan.angle_min +
            np.arange(len(ranges)) * scan.angle_increment
        )

        valid = (
            np.isfinite(ranges) &
            (ranges > 0.05) &
            (ranges < self.max_lidar_range) &
            (np.abs(angles) < 1.55)
        )

        r = ranges[valid]
        a = angles[valid]

        if len(r) == 0:
            return False, float('inf')

        # Convert LiDAR points to vehicle coordinates
        px = r * np.cos(a)
        py = r * np.sin(a)

        # Estimate the Pure Pursuit path curvature
        curvature = (
            2.0 * math.sin(steering) /
            self.lookahead
        )

        expected_y = 0.5 * curvature * px**2

        # Check whether an obstacle is inside the path corridor
        corridor = (
            (px > 0.3) &
            (px < 2.5) &
            (np.abs(py - expected_y) < 0.35)
        )

        if not np.any(corridor):
            return False, float('inf')

        distance = float(np.min(px[corridor]))

        return distance < 1.8, distance

    def follow_gap(self):

        scan = self.latest_scan

        if scan is None:
            return 0.0, 0.0

        ranges = np.asarray(scan.ranges, dtype=float)

        ranges = np.nan_to_num(
            ranges,
            nan=0.0,
            posinf=self.max_lidar_range,
            neginf=0.0
        )

        ranges = np.clip(
            ranges, 0.0, self.max_lidar_range
        )

        angles = (
            scan.angle_min +
            np.arange(len(ranges)) * scan.angle_increment
        )

        forward = np.abs(angles) < 1.55

        ranges[~forward] = 0.0

        # Emergency stopping
        front = (
            (np.abs(angles) < 0.25) &
            (ranges > 0.0)
        )

        if not np.any(front):
            return 0.0, 0.0

        clearance = float(np.min(ranges[front]))

        if clearance <= self.stop_distance:
            return 0.0, 0.0

        # Find closest obstacle
        valid = np.where(ranges > 0.5)[0]

        if len(valid) == 0:
            return 0.0, 0.0

        closest = valid[np.argmin(ranges[valid])]

        distance = max(float(ranges[closest]), 0.1)

        bubble_angle = math.atan2(
            self.vehicle_half_width, distance
        )

        bubble = int(
            bubble_angle /
            abs(scan.angle_increment)
        )

        start = max(0, closest - bubble)
        end = min(len(ranges), closest + bubble + 1)

        ranges[start:end] = 0.0

        # Find free-space gaps
        indices = np.where(ranges > 0.5)[0]

        if len(indices) == 0:
            return 0.0, 0.0

        splits = np.where(np.diff(indices) > 1)[0] + 1

        gaps = np.split(indices, splits)

        gaps = [
            g for g in gaps
            if len(g) >= self.min_gap_points
        ]

        if not gaps:
            return 0.0, 0.0

        gap = max(gaps, key=len)

        # Select the clearest point in the largest gap
        best = gap[np.argmax(ranges[gap])]

        steering = float(np.clip(
            angles[best],
            -self.max_steering,
            self.max_steering
        ))

        speed = min(
            0.35,
            max(0.0, 0.35 * (
                clearance - self.stop_distance
            ))
        )

        return speed, steering

    def publish_drive(self, speed, steering):

        msg = AckermannDriveStamped()

        msg.header.stamp = self.get_clock().now().to_msg()

        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steering)

        self.drive_pub.publish(msg)
def finish_callback(self, msg):
    if msg.data:
        self.race_finished = True
        self.publish_drive(0.0, 0.0)

        self.get_logger().info(
            '10 LAPS COMPLETED! CAR STOPPED.'
        )
if self.race_finished:
    self.publish_drive(0.0, 0.0)
    return


    def odom_callback(self, msg):

        if self.latest_scan is None:
            self.publish_drive(0.0, 0.0)
            return

        steering = self.pure_pursuit(msg)

        obstacle, distance = self.obstacle_on_path(
            steering
        )

        if obstacle:

            if distance < 0.55:
                self.publish_drive(0.0, 0.0)
                return

            speed, steering = self.follow_gap()

            self.get_logger().info(
                'Obstacle detected: using Follow-the-Gap'
            )

        else:

            speed = self.max_speed

        self.publish_drive(speed, steering)


def main(args=None):

    rclpy.init(args=args)

    node = CompetitionController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.publish_drive(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
