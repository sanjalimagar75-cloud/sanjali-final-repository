import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
import time


class TwoRobotController(Node):
    def __init__(self):
        super().__init__('two_robot_controller')

        self.ego_pub = self.create_publisher(
            AckermannDriveStamped, '/drive', 10
        )
        self.opp_pub = self.create_publisher(
            AckermannDriveStamped, '/opp_drive', 10
        )

        self.start_time = time.monotonic()
        self.timer = self.create_timer(0.1, self.control_robots)

        self.get_logger().info('Two-robot controller started')

    def publish_drive(self, publisher, speed, steering=0.0):
        msg = AckermannDriveStamped()
        msg.drive.speed = speed
        msg.drive.steering_angle = steering
        publisher.publish(msg)

    def control_robots(self):
        elapsed = time.monotonic() - self.start_time

        # First 2 seconds: move Robot 1 slowly
        if elapsed < 2.0:
            ego_speed = 0.25
            opp_speed = 0.0

        # Next 2 seconds: move Robot 2 slowly
        elif elapsed < 4.0:
            ego_speed = 0.0
            opp_speed = 0.25

        # After 4 seconds: stop both robots
        else:
            ego_speed = 0.0
            opp_speed = 0.0

        self.publish_drive(self.ego_pub, ego_speed)
        self.publish_drive(self.opp_pub, opp_speed)

        if elapsed >= 5.0:
            self.get_logger().info('Both robots stopped. Test complete.')
            self.timer.cancel()
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = TwoRobotController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_drive(node.ego_pub, 0.0)
            node.publish_drive(node.opp_pub, 0.0)
            rclpy.shutdown()


if __name__ == '__main__':
    main()
