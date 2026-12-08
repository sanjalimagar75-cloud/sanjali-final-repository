
import rclpy
from rclpy.node import Node

import numpy as np

from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped


class ReactiveFollowGap(Node):

    def __init__(self):
        super().__init__('reactive_node')

        # Topics
        self.scan_topic = '/scan'
        self.drive_topic = '/drive'
        self.opp_drive_topic = '/opp_drive'

        # Driving parameters
        self.max_speed = 0.5
        self.max_steering = 0.4189

        # LiDAR parameters
        self.max_lidar_range = 8.0
        self.forward_fov = 1.55
        self.vehicle_half_width = 0.25
        self.min_gap_points = 20

        # Safety parameters
        self.stop_distance = 0.45

        # LiDAR subscriber
        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.lidar_callback,
            10
        )

        # Ego vehicle publisher
        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            self.drive_topic,
            10
        )

        # Opponent vehicle publisher
        self.opp_drive_pub = self.create_publisher(
            AckermannDriveStamped,
            self.opp_drive_topic,
            10
        )

        self.get_logger().info(
            'Follow-the-Gap Controller Initialized'
        )

    # ---------------------------------
    # 1. LiDAR preprocessing
    # ---------------------------------

    def preprocess_lidar(self, ranges):

        ranges = np.array(ranges, dtype=np.float32)

        ranges = np.nan_to_num(
            ranges,
            nan=0.0,
            posinf=self.max_lidar_range,
            neginf=0.0
        )

        ranges[ranges < 0.05] = 0.0

        ranges = np.clip(
            ranges,
            0.0,
            self.max_lidar_range
        )

        # Smooth LiDAR measurements
        kernel = np.ones(5, dtype=np.float32) / 5.0

        padded = np.pad(
            ranges,
            (2, 2),
            mode='edge'
        )

        smoothed = np.convolve(
            padded,
            kernel,
            mode='valid'
        )

        return smoothed

    # ---------------------------------
    # 2. Find maximum free-space gap
    # ---------------------------------

    def find_max_gap(self, free_space_ranges):

        mask = free_space_ranges > 0.5

        indices = np.where(mask)[0]

        if len(indices) == 0:
            return None, None

        splits = np.where(
            np.diff(indices) > 1
        )[0] + 1

        gaps = np.split(indices, splits)

        valid_gaps = [
            gap for gap in gaps
            if len(gap) >= self.min_gap_points
        ]

        if not valid_gaps:
            return None, None

        largest_gap = max(
            valid_gaps,
            key=len
        )

        return largest_gap[0], largest_gap[-1]

    # ---------------------------------
    # 3. Find best target point
    # ---------------------------------

    def find_best_point(self, start_i, end_i, ranges):

        gap_ranges = ranges[start_i:end_i + 1]

        if len(gap_ranges) == 0:
            return None

        # Prefer clear space while keeping the target near
        # the vehicle's forward direction.
        max_range = max(float(np.max(gap_ranges)), 0.01)
        distance_score = gap_ranges / max_range

        indices = np.arange(start_i, end_i + 1)
        scan_center = (len(ranges) - 1) / 2.0

        center_score = 1.0 - (
            np.abs(indices - scan_center) /
            max(scan_center, 1.0)
        )

        score = (
            0.65 * distance_score +
            0.35 * center_score
        )

        return int(indices[np.argmax(score)])

    # ---------------------------------
    # 4. LiDAR callback
    # ---------------------------------

    def lidar_callback(self, data):

        ranges = np.array(
            data.ranges,
            dtype=np.float32
        )

        if len(ranges) == 0:
            self.publish_drive(0.0, 0.0)
            return

        proc_ranges = self.preprocess_lidar(ranges)

        # Calculate angle for every LiDAR beam
        angles = (
            data.angle_min +
            np.arange(len(proc_ranges)) *
            data.angle_increment
        )

        # Keep forward-facing measurements
        forward_mask = (
            np.abs(angles) <= self.forward_fov
        )

        proc_ranges[~forward_mask] = 0.0

        valid_indices = np.where(
            proc_ranges > 0.0
        )[0]

        if len(valid_indices) == 0:
            self.publish_drive(0.0, 0.0)
            return

        # ---------------------------------
        # Safety check before creating bubble
        # ---------------------------------

        front_mask = (
            (np.abs(angles) <= 0.25) &
            (proc_ranges > 0.0)
        )

        if not np.any(front_mask):
            self.publish_drive(0.0, 0.0)
            return

        front_clearance = float(
            np.min(proc_ranges[front_mask])
        )

        # Emergency stop
        if front_clearance <= self.stop_distance:
            self.publish_drive(0.0, 0.0)
            return

        # ---------------------------------
        # Find closest obstacle
        # ---------------------------------

        closest_index = valid_indices[
            np.argmin(proc_ranges[valid_indices])
        ]

        closest_distance = float(
            proc_ranges[closest_index]
        )

        # Dynamic safety bubble
        bubble_angle = np.arctan2(
            self.vehicle_half_width,
            max(closest_distance, 0.1)
        )

        bubble_radius = int(
            bubble_angle / abs(data.angle_increment)
        )

        bubble_radius = min(
            bubble_radius,
            len(proc_ranges) // 4
        )

        start = max(
            0,
            closest_index - bubble_radius
        )

        end = min(
            len(proc_ranges),
            closest_index + bubble_radius + 1
        )

        proc_ranges[start:end] = 0.0

        # ---------------------------------
        # Find largest available gap
        # ---------------------------------

        start_i, end_i = self.find_max_gap(
            proc_ranges
        )

        if start_i is None:
            self.publish_drive(0.0, 0.0)
            return

        # Find best target point
        best_point = self.find_best_point(
            start_i,
            end_i,
            proc_ranges
        )

        if best_point is None:
            self.publish_drive(0.0, 0.0)
            return

        # ---------------------------------
        # Calculate steering angle
        # ---------------------------------

        steering_angle = float(
            np.clip(
                angles[best_point],
                -self.max_steering,
                self.max_steering
            )
        )

        # ---------------------------------
        # Adaptive speed control
        # ---------------------------------

        clearance_factor = np.clip(
            (front_clearance - self.stop_distance) / 1.6,
            0.0,
            1.0
        )

        steering_factor = 1.0 - (
            0.55 *
            abs(steering_angle) /
            self.max_steering
        )

        speed = (
            self.max_speed *
            clearance_factor *
            steering_factor
        )

        speed = float(
            np.clip(speed, 0.0, self.max_speed)
        )

        # Publish driving command
        self.publish_drive(
            speed,
            steering_angle
        )

    # ---------------------------------
    # 5. Publish driving commands
    # ---------------------------------

    def publish_drive(self, speed, steering):

        # Ego vehicle command
        msg = AckermannDriveStamped()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steering)

        self.drive_pub.publish(msg)

        # Keep opponent vehicle stationary
        opp_msg = AckermannDriveStamped()

        opp_msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        opp_msg.drive.speed = 0.0
        opp_msg.drive.steering_angle = 0.0

        self.opp_drive_pub.publish(opp_msg)


# ---------------------------------
# 6. Main function
# ---------------------------------

def main(args=None):

    rclpy.init(args=args)

    reactive_node = ReactiveFollowGap()

    try:
        rclpy.spin(reactive_node)

    except KeyboardInterrupt:
        pass

    finally:
        reactive_node.publish_drive(0.0, 0.0)

        reactive_node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

