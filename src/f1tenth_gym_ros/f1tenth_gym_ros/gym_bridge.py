import numpy as np
from functools import partial

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from geometry_msgs.msg import TransformStamped, Transform
from ackermann_msgs.msg import AckermannDriveStamped
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster

import gym
from transforms3d import euler


def quat(theta):
    q = euler.euler2quat(0., 0., theta, axes='sxyz')   # w, x, y, z
    return q[1], q[2], q[3], q[0]                        # x, y, z, w


class GymBridge(Node):
    def __init__(self):
        super().__init__('gym_bridge')

        for p in ['ego_namespace', 'ego_odom_topic', 'ego_opp_odom_topic',
                  'ego_scan_topic', 'ego_drive_topic', 'opp_namespace',
                  'opp_odom_topic', 'opp_ego_odom_topic', 'opp_scan_topic',
                  'opp_drive_topic', 'map_path', 'map_img_ext']:
            self.declare_parameter(p, '')
        for p in ['scan_distance_to_base_link', 'scan_fov',
                  'sx', 'sy', 'stheta', 'sx1', 'sy1', 'stheta1',
                  'sx2', 'sy2', 'stheta2', 'sx3', 'sy3', 'stheta3']:
            self.declare_parameter(p, 0.0)
        self.declare_parameter('scan_beams', 0)
        self.declare_parameter('num_agent', 0)
        self.declare_parameter('kb_teleop', False)

        get = lambda name: self.get_parameter(name).value

        n = get('num_agent')
        if type(n) != int or n < 1 or n > 4:
            raise ValueError('num_agent should be an int between 1 and 4.')
        self.n = n

        starts = []
        for k in range(n):
            s = '' if k == 0 else str(k)
            starts.append([get('sx' + s), get('sy' + s), get('stheta' + s)])

        self.env = gym.make('f110_gym:f110-v0',
                            map=get('map_path'),
                            map_ext=get('map_img_ext'),
                            num_agents=n)

        # per-car names and topics (index 0 = ego, 1..3 = opponents)
        self.ns = [get('ego_namespace'), get('opp_namespace'),
                   'opp2_racecar', 'opp3_racecar'][:n]
        scan_topics = [get('ego_scan_topic'), get('opp_scan_topic'),
                       '/opp2_scan', '/opp3_scan'][:n]
        drive_topics = [get('ego_drive_topic'), get('opp_drive_topic'),
                        '/opp2_drive', '/opp3_drive'][:n]
        odom_topics = [self.ns[0] + '/' + get('ego_odom_topic')]
        if n > 1:
            odom_topics.append(self.ns[1] + '/' + get('opp_odom_topic'))
        if n > 2:
            odom_topics.append('opp2_racecar/odom')
        if n > 3:
            odom_topics.append('opp3_racecar/odom')

        scan_fov = get('scan_fov')
        scan_beams = get('scan_beams')
        self.angle_min = -scan_fov / 2.
        self.angle_max = scan_fov / 2.
        self.angle_inc = scan_fov / scan_beams
        self.scan_distance_to_base_link = get('scan_distance_to_base_link')

        # per-car state
        self.poses = [list(s) for s in starts]
        self.speeds = [[0.0, 0.0, 0.0] for _ in range(n)]
        self.req_speed = [0.0] * n
        self.steer = [0.0] * n
        self.published = [False] * n
        self.has_opp = n > 1

        self.obs, _, self.done, _ = self.env.reset(np.array(starts))
        self.scans = [list(self.obs['scans'][i]) for i in range(n)]

        self.drive_timer = self.create_timer(0.01, self.drive_timer_callback)
        self.timer = self.create_timer(0.01, self.timer_callback)
        self.tick = 0

        self.br = TransformBroadcaster(self)
        self.scan_pubs = [self.create_publisher(LaserScan, t, 10) for t in scan_topics]
        self.odom_pubs = [self.create_publisher(Odometry, t, 10) for t in odom_topics]
        self.marker_pub = self.create_publisher(MarkerArray, '/opp_markers', 10)

        for i in range(n):
            self.create_subscription(AckermannDriveStamped, drive_topics[i],
                                     partial(self.drive_callback, i), 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                                 self.ego_reset_callback, 10)
        if n > 1:
            self.create_subscription(PoseStamped, '/goal_pose',
                                     self.opp_reset_callback, 10)
        if get('kb_teleop'):
            self.create_subscription(Twist, '/cmd_vel', self.teleop_callback, 10)

        self.get_logger().info(f'Bridge started with {n} cars: {self.ns}')

    # ---------- callbacks ----------
    def drive_callback(self, i, msg):
        self.req_speed[i] = msg.drive.speed
        self.steer[i] = msg.drive.steering_angle
        self.published[i] = True

    def ego_reset_callback(self, msg):
        p = msg.pose.pose
        _, _, th = euler.quat2euler([p.orientation.w, p.orientation.x,
                                     p.orientation.y, p.orientation.z], axes='sxyz')
        poses = [list(q) for q in self.poses]
        poses[0] = [p.position.x, p.position.y, th]
        self.obs, _, self.done, _ = self.env.reset(np.array(poses))

    def opp_reset_callback(self, msg):
        p = msg.pose
        _, _, th = euler.quat2euler([p.orientation.w, p.orientation.x,
                                     p.orientation.y, p.orientation.z], axes='sxyz')
        poses = [list(q) for q in self.poses]
        poses[1] = [p.position.x, p.position.y, th]
        self.obs, _, self.done, _ = self.env.reset(np.array(poses))

    def teleop_callback(self, msg):
        self.published[0] = True
        self.req_speed[0] = msg.linear.x
        self.steer[0] = 0.3 if msg.angular.z > 0 else (-0.3 if msg.angular.z < 0 else 0.0)

    def drive_timer_callback(self):
        # the sim steps only when EVERY car has received a drive command
        if all(self.published):
            act = np.array([[self.steer[i], self.req_speed[i]] for i in range(self.n)])
            self.obs, _, self.done, _ = self.env.step(act)
        self._update_sim_state()

    def _update_sim_state(self):
        for i in range(self.n):
            self.scans[i] = list(self.obs['scans'][i])
            self.poses[i][0] = self.obs['poses_x'][i]
            self.poses[i][1] = self.obs['poses_y'][i]
            self.poses[i][2] = self.obs['poses_theta'][i]
            self.speeds[i][0] = self.obs['linear_vels_x'][i]
            self.speeds[i][1] = self.obs['linear_vels_y'][i]
            self.speeds[i][2] = self.obs['ang_vels_z'][i]

    # ---------- publishing ----------
    def timer_callback(self):
        ts = self.get_clock().now().to_msg()
        for i in range(self.n):
            ns = self.ns[i]
            x, y, th = self.poses[i]
            qx, qy, qz, qw = quat(th)

            scan = LaserScan()
            scan.header.stamp = ts
            scan.header.frame_id = ns + '/laser'
            scan.angle_min = self.angle_min
            scan.angle_max = self.angle_max
            scan.angle_increment = self.angle_inc
            scan.range_min = 0.
            scan.range_max = 30.
            scan.ranges = self.scans[i]
            self.scan_pubs[i].publish(scan)

            odom = Odometry()
            odom.header.stamp = ts
            odom.header.frame_id = 'map'
            odom.child_frame_id = ns + '/base_link'
            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y
            odom.pose.pose.orientation.x = qx
            odom.pose.pose.orientation.y = qy
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.twist.twist.linear.x = self.speeds[i][0]
            odom.twist.twist.linear.y = self.speeds[i][1]
            odom.twist.twist.angular.z = self.speeds[i][2]
            self.odom_pubs[i].publish(odom)

            t = TransformStamped()
            t.header.stamp = ts
            t.header.frame_id = 'map'
            t.child_frame_id = ns + '/base_link'
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.br.sendTransform(t)

            lt = TransformStamped()
            lt.header.stamp = ts
            lt.header.frame_id = ns + '/base_link'
            lt.child_frame_id = ns + '/laser'
            lt.transform.translation.x = self.scan_distance_to_base_link
            lt.transform.rotation.w = 1.
            self.br.sendTransform(lt)

            if i < 2:   # only ego and opp1 have a wheel model (xacro)
                wx, wy, wz, ww = quat(self.steer[i])
                w = TransformStamped()
                w.header.stamp = ts
                w.transform.rotation.x = wx
                w.transform.rotation.y = wy
                w.transform.rotation.z = wz
                w.transform.rotation.w = ww
                for side in ('left', 'right'):
                    w.header.frame_id = f'{ns}/front_{side}_hinge'
                    w.child_frame_id = f'{ns}/front_{side}_wheel'
                    self.br.sendTransform(w)

        # simple box markers for the opponents (about 10 Hz)
        self.tick += 1
        if self.tick % 10 == 0 and self.n > 1:
            arr = MarkerArray()
            colors = [(1.0, 0.2, 0.2), (0.2, 0.4, 1.0), (1.0, 0.8, 0.0)]
            for i in range(1, self.n):
                m = Marker()
                m.header.stamp = ts
                m.header.frame_id = 'map'
                m.ns = 'opp'
                m.id = i
                m.type = Marker.CUBE
                m.action = Marker.ADD
                m.pose.position.x = self.poses[i][0]
                m.pose.position.y = self.poses[i][1]
                m.pose.position.z = 0.1
                qx, qy, qz, qw = quat(self.poses[i][2])
                m.pose.orientation.x = qx
                m.pose.orientation.y = qy
                m.pose.orientation.z = qz
                m.pose.orientation.w = qw
                m.scale.x, m.scale.y, m.scale.z = 0.5, 0.3, 0.2
                m.color.r, m.color.g, m.color.b = colors[i - 1]
                m.color.a = 1.0
                arr.markers.append(m)
            self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(GymBridge())


if __name__ == '__main__':
    main()
