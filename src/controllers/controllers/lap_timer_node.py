#!/usr/bin/env python3

import csv
import math
import os
import time

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


class LapTimer(Node):

    def __init__(self):
        super().__init__('lap_timer_node')

        self.waypoint_file = os.path.expanduser(
            '~/F1Tenth-Repository/src/waypoints/sepang_auto_waypoints.csv'
        )

        self.output_file = os.path.expanduser(
            '~/F1Tenth-Repository/lap_times.csv'
        )

        self.waypoints = self.load_waypoints()
        self.total_points = len(self.waypoints)

        self.previous_index = None
        self.lap_count = 0
        self.start_time = None
        self.last_crossing_time = 0.0
        self.finished = False

        # Publish race completion signal

        self.finish_pub = self.create_publisher(
            Bool,
            '/race_finished',
            10
        )

        # Subscribe to odometry

        self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.odom_callback,
            10
        )

        self.get_logger().info(
            f'Lap timer ready. Loaded {self.total_points} waypoints. '
            'Waiting for start-line crossing.'
        )

    # =================================
    # LOAD WAYPOINTS
    # =================================

    def load_waypoints(self):

        points = []

        with open(self.waypoint_file, newline='') as file:

            reader = csv.DictReader(file)

            for row in reader:

                points.append((
                    float(row['x']),
                    float(row['y'])
                ))

        return points

    # =================================
    # SAVE LAP TIMES
    # =================================

    def save_lap_time(self, lap_number, lap_time):

        file_exists = os.path.exists(
            self.output_file
        )

        with open(
            self.output_file,
            'a',
            newline=''
        ) as file:

            writer = csv.writer(file)

            if not file_exists:

                writer.writerow([
                    'Lap',
                    'Lap Time (seconds)'
                ])

            writer.writerow([
                lap_number,
                round(lap_time, 3)
            ])

    # =================================
    # ODOMETRY CALLBACK
    # =================================

    def odom_callback(self, msg):

        if self.finished:
            return

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        nearest_index = min(
            range(self.total_points),
            key=lambda i: (
                (self.waypoints[i][0] - x)**2 +
                (self.waypoints[i][1] - y)**2
            )
        )

        if self.previous_index is not None:

            wrapped = (
                self.previous_index > self.total_points * 0.8
                and nearest_index < self.total_points * 0.2
            )

            if wrapped:

                now = time.monotonic()

                if now - self.last_crossing_time > 5.0:

                    self.last_crossing_time = now

                    if self.start_time is None:

                        self.start_time = now

                        self.get_logger().info(
                            'Start line detected. Timing begins!'
                        )

                    else:

                        lap_time = (
                            now - self.start_time
                        )

                        self.lap_count += 1

                        self.start_time = now

                        self.save_lap_time(
                            self.lap_count,
                            lap_time
                        )

                        self.get_logger().info(
                            f'Lap {self.lap_count}/10 completed: '
                            f'{lap_time:.3f} seconds'
                        )

                        if self.lap_count >= 10:

                            self.finished = True

                            finish_msg = Bool()
                            finish_msg.data = True

                            self.finish_pub.publish(
                                finish_msg
                            )

                            self.get_logger().info(
                                '10 LAPS COMPLETED! '
                                'Race completion signal published.'
                            )

        self.previous_index = nearest_index


# =================================
# MAIN
# =================================

def main(args=None):

    rclpy.init(args=args)

    node = LapTimer()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
