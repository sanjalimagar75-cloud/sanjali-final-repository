import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped


class TwoRobotController(Node):

    def __init__(self):
        super().__init__('two_robot_algorithm')

        # Robot 1 publisher
        self.robot1_pub = self.create_publisher(
            AckermannDriveStamped,
            '/drive',
            10
        )

        # Robot 2 publisher
        self.robot2_pub = self.create_publisher(
            AckermannDriveStamped,
            '/opp_drive',
            10
        )

        self.start_time = self.get_clock().now()

        # Execute algorithm at 20 Hz
        self.timer = self.create_timer(0.05, self.control_robots)

        self.get_logger().info("Two Robot Algorithm Started!")

    def control_robots(self):

        msg = AckermannDriveStamped()

        msg.header.stamp = self.get_clock().now().to_msg()

        elapsed = (
            self.get_clock().now() - self.start_time
        ).nanoseconds / 1e9

        if elapsed < 5.0:

            # Both robots move forward
            msg.drive.speed = 0.5
            msg.drive.steering_angle = 0.0

        else:

            # Stop both robots
            msg.drive.speed = 0.0
            msg.drive.steering_angle = 0.0

            self.robot1_pub.publish(msg)
            self.robot2_pub.publish(msg)

            self.get_logger().info("Both robots stopped!")

            self.timer.cancel()
            return

        # Publish the same command to both robots
        self.robot1_pub.publish(msg)
        self.robot2_pub.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = TwoRobotController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
