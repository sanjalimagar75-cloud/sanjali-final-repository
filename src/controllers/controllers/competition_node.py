#!/usr/bin/env python3

import csv
import math
import os

import numpy as np
import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Bool


class CompetitionController(Node):

    def __init__(self):
        super().__init__('competition_controller')

        # =====================================
        # WAYPOINT CONFIGURATION
        # =====================================

        self.waypoint_file = os.path.expanduser(
            '~/F1Tenth-Repository/src/waypoints/sepang_auto_waypoints.csv'
        )

        self.waypoints = self.load_waypoints()

        # =====================================
        # PURE PURSUIT PARAMETERS
        # =====================================

        self.wheelbase = 0.3302
        self.lookahead = 1.2

        self.max_speed = 1.5
        self.max_steering = 0.4189

        # =====================================
        # LIDAR PARAMETERS
        # =====================================

        self.max_lidar_range = 8.0
        self.stop_distance = 0.60
        self.vehicle_half_width = 0.25
        self.min_gap_points = 20

        self.latest_scan = None
        self.race_finished = False

        # =====================================
        # PUBLISHER
        # =====================================

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            '/drive',
            10
        )

        # =====================================
        # SUBSCRIBERS
        # =====================================

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.odom_callback,
            10
        )

        self.finish_sub = self.create_subscription(
            Bool,
            '/race_finished',
            self.finish_callback,
            10
        )

        self.get_logger().info(
            f'Competition controller ready. '
            f'{len(self.waypoints)} waypoints loaded.'
        )

        self.get_logger().info(
            'Maximum speed: 1.5 m/s'
        )

    # =====================================
    # LOAD WAYPOINTS
    # =====================================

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

    # =====================================
    # RACE FINISH CALLBACK
    # =====================================

    def finish_callback(self, msg):

        if msg.data and not self.race_finished:

            self.race_finished = True

            self.publish_drive(0.0, 0.0)

            self.get_logger().info(
                '10 LAPS COMPLETED! CAR STOPPED.'
            )

    # =====================================
    # LIDAR CALLBACK
    # =====================================

    def scan_callback(self, msg):

        self.latest_scan = msg

    # =====================================
    # PURE PURSUIT
    # =====================================

    def pure_pursuit(self, msg):

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        x = p.x
        y = p.y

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

            index = (
                nearest + step
            ) % len(self.waypoints)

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

    # =====================================
    # OBSTACLE DETECTION
    # =====================================

    def obstacle_on_path(self, steering):

        scan = self.latest_scan

        if scan is None:
            return False, float('inf')

        ranges = np.asarray(
            scan.ranges,
            dtype=float
        )

        angles = (
            scan.angle_min +
            np.arange(len(ranges)) *
            scan.angle_increment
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

        px = r * np.cos(a)
        py = r * np.sin(a)

        curvature = (
            2.0 * math.sin(steering) /
            self.lookahead
        )

        expected_y = 0.5 * curvature * px**2

        corridor = (
            (px > 0.3) &
            (px < 2.5) &
            (np.abs(py - expected_y) < 0.35)
        )

        if not np.any(corridor):
            return False, float('inf')

        distance = float(
            np.min(px[corridor])
        )

        return distance < 1.8, distance

    # =====================================
    # FOLLOW THE GAP
    # =====================================

    def follow_gap(self):

        scan = self.latest_scan

        if scan is None:
            return 0.0, 0.0

        ranges = np.asarray(
            scan.ranges,
            dtype=float
        ).copy()

        ranges = np.nan_to_num(
            ranges,
            nan=0.0,
            posinf=self.max_lidar_range,
            neginf=0.0
        )

        ranges = np.clip(
            ranges,
            0.0,
            self.max_lidar_range
        )

        angles = (
            scan.angle_min +
            np.arange(len(ranges)) *
            scan.angle_increment
        )

        forward = np.abs(angles) < 1.55

        ranges[~forward] = 0.0

        # Front safety check

        front = (
            (np.abs(angles) < 0.25) &
            (ranges > 0.0)
        )

        if not np.any(front):
            return 0.0, 0.0

        clearance = float(
            np.min(ranges[front])
        )

        if clearance <= self.stop_distance:
            return 0.0, 0.0

        # Closest obstacle

        valid = np.where(
            ranges > 0.5
        )[0]

        if len(valid) == 0:
            return 0.0, 0.0

        closest = valid[
            np.argmin(ranges[valid])
        ]

        distance = max(
            float(ranges[closest]),
            0.1
        )

        bubble_angle = math.atan2(
            self.vehicle_half_width,
            distance
        )

        bubble = int(
            bubble_angle /
            abs(scan.angle_increment)
        )

        start = max(
            0,
            closest - bubble
        )

        end = min(
            len(ranges),
            closest + bubble + 1
        )

        ranges[start:end] = 0.0

        # Find available gaps

        indices = np.where(
            ranges > 0.5
        )[0]

        if len(indices) == 0:
            return 0.0, 0.0

        splits = np.where(
            np.diff(indices) > 1
        )[0] + 1

        gaps = np.split(
            indices,
            splits
        )

        gaps = [
            gap for gap in gaps
            if len(gap) >= self.min_gap_points
        ]

        if not gaps:
            return 0.0, 0.0

        gap = max(
            gaps,
            key=len
        )

        best = gap[
            np.argmax(ranges[gap])
        ]

        steering = float(np.clip(
            angles[best],
            -self.max_steering,
            self.max_steering
        ))

        # Adaptive obstacle avoidance speed

        speed = min(
            0.8,
            max(
                0.0,
                0.7 * (
                    clearance - self.stop_distance
                )
            )
        )

        return speed, steering

    # =====================================
    # PUBLISH DRIVE
    # =====================================

    def publish_drive(self, speed, steering):

        msg = AckermannDriveStamped()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steering)

        self.drive_pub.publish(msg)

    # =====================================
    # ODOMETRY CALLBACK
    # =====================================

    def odom_callback(self, msg):

        # Stop permanently after 10 laps

        if self.race_finished:

            self.publish_drive(0.0, 0.0)
            return

        # Wait for LiDAR

        if self.latest_scan is None:

            self.publish_drive(0.0, 0.0)
            return

        # Calculate Pure Pursuit steering

        steering = self.pure_pursuit(msg)

        # Check obstacles

        obstacle, distance = self.obstacle_on_path(
            steering
        )

        if obstacle:

            if distance < self.stop_distance:

                self.publish_drive(0.0, 0.0)
                return

            speed, steering = self.follow_gap()

        else:

            # Reduce speed during sharp turns

            steering_factor = (
                1.0 -
                0.35 *
                abs(steering) /
                self.max_steering
            )

            speed = (
                self.max_speed *
                steering_factor
            )

        self.publish_drive(
            speed,
            steering
        )


# =====================================
# MAIN
# =====================================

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
