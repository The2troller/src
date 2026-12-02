#!/usr/bin/env python3
import numpy as np
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty


class ExplorerNode(Node):

    def __init__(self):
        super().__init__("explore_node")
        self.setup_parameters()
        self.init_communications()

    def setup_parameters(self):
        self.MAX_ANGLE_DEG = 28.5
        self.ROBOT_RADIUS = 0.22
        self.STEP = 0.20
        self.FRONT_THRESH = 0.35
        self.EMERGENCY_THRESH = 0.25
        self.WALL_ALIGN_THRESH = 0.23
        self.ALIGN_ANGLE = 15.0
        self.MAX_LIDAR_RANGE = 4.0

        self.rotate_msg = Twist()
        self.forward_msg = Twist()
        self.forward_msg.linear.x = 0.20

        self.x = None
        self.y = None
        self.theta = None
        self.odom_received = False
        self.scan_received = False

        self.front_rs = []
        self.left_clearance = self.MAX_LIDAR_RANGE
        self.right_clearance = self.MAX_LIDAR_RANGE
        self.min_left_r = self.MAX_LIDAR_RANGE
        self.min_right_r = self.MAX_LIDAR_RANGE
        self.max_left_edge = self.MAX_LIDAR_RANGE
        self.max_right_edge = self.MAX_LIDAR_RANGE

        self.forwarding = False
        self.rotating = False
        self.last_x = None
        self.last_y = None
        self.last_theta = None
        self.target_angle = 0.0

        self.turn_dir = 90.0
        self.consecutive_rotations = 0
        self.last_was_align = False
        self.opening_dir = 0.0
        self.opening_steps = 0

    def init_communications(self):
        self.publisher_displacement = self.create_publisher(Pose, "/displacement", 10)
        self.publisher_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.subscription_client = self.create_subscription(Empty, "/explore", self.decide_move, 1)
        self.subscription_odom = self.create_subscription(Odometry, "/odom", self.odom_rec, 1)
        self.subscription_scan = self.create_subscription(LaserScan, "/scan", self.scan_rec, 1)

        self.control_timer = self.create_timer(0.05, self.control_loop)

    def decide_move(self, msg: Empty):
        if self.forwarding or self.rotating:
            return
        if not self.odom_received or not self.scan_received:
            return

        self.last_x = self.x
        self.last_y = self.y
        self.last_theta = self.theta

        front_blocked = len(self.front_rs) > 0 and min(self.front_rs) < self.FRONT_THRESH
        edge_diff = self.max_left_edge - self.max_right_edge

        if front_blocked:
            self.opening_dir = 0.0
            self.opening_steps = 0
            if self.consecutive_rotations == 0:
                diff = self.left_clearance - self.right_clearance
                if abs(diff) > 0.25 and np.random.rand() < 0.80:
                    self.turn_dir = 90.0 if diff > 0 else -90.0
                else:
                    self.turn_dir = float(np.random.choice([-90.0, 90.0]))
            elif self.consecutive_rotations >= 3:
                self.turn_dir = float(np.random.choice([-45.0, 45.0, 135.0, -135.0]))

            self.target_angle = self.theta + self.turn_dir
            self.rotating = True
            self.forwarding = False
            self.consecutive_rotations += 1
            self.last_was_align = False

        elif self.opening_dir != 0.0 and (abs(edge_diff) < 0.22 or self.opening_steps >= 4):
            self.turn_dir = self.opening_dir
            self.target_angle = self.theta + self.turn_dir
            self.opening_dir = 0.0
            self.opening_steps = 0
            self.rotating = True
            self.forwarding = False
            self.consecutive_rotations = 0
            self.last_was_align = False

        elif not self.last_was_align and (
            self.min_left_r < self.WALL_ALIGN_THRESH
            or self.min_right_r < self.WALL_ALIGN_THRESH
        ):
            if self.min_left_r <= self.min_right_r:
                align_step = -self.ALIGN_ANGLE
            else:
                align_step = self.ALIGN_ANGLE

            self.target_angle = self.theta + align_step
            self.rotating = True
            self.forwarding = False
            self.consecutive_rotations = 0
            self.last_was_align = True

        else:
            if self.opening_dir == 0.0 and abs(edge_diff) > 0.35 and np.random.rand() < 0.75:
                self.opening_dir = 90.0 if edge_diff > 0 else -90.0
                self.opening_steps = 0
            elif self.opening_dir != 0.0:
                self.opening_steps += 1

            self.forwarding = True
            self.rotating = False
            self.consecutive_rotations = 0
            self.last_was_align = False

    def control_loop(self):
        if self.forwarding:
            self._handle_forward()
        elif self.rotating:
            self._handle_rotate()

    def _handle_forward(self):
        dist_traveled = np.hypot(self.x - self.last_x, self.y - self.last_y)
        emergency_stop = (len(self.front_rs) > 0 and min(self.front_rs) < self.EMERGENCY_THRESH)

        if dist_traveled >= self.STEP or emergency_stop:
            self._finish_step()
        else:
            self.publisher_vel.publish(self.forward_msg)

    def _handle_rotate(self):
        err = (self.target_angle - self.theta + 180.0) % 360.0 - 180.0
        if abs(err) > 1.5:
            speed = np.clip(0.03 * abs(err), 0.25, 0.80)
            self.rotate_msg.angular.z = float(np.copysign(speed, err))
            self.publisher_vel.publish(self.rotate_msg)
        else:
            self._finish_step()

    def _finish_step(self):
        self.forwarding = False
        self.rotating = False
        self.publisher_vel.publish(Twist())
        d_moved = self.get_displacement()
        self.publisher_displacement.publish(d_moved)

    def get_displacement(self) -> Pose:
        dx = self.x - self.last_x
        dy = self.y - self.last_y
        dtheta = (self.theta - self.last_theta + 180.0) % 360.0 - 180.0

        rad_init = np.deg2rad(self.last_theta)
        d_moved = Pose()
        d_moved.position.x = float(dx * np.cos(rad_init) + dy * np.sin(rad_init))
        d_moved.position.y = float(-dx * np.sin(rad_init) + dy * np.cos(rad_init))
        d_moved.orientation.z = float(np.sin(np.deg2rad(dtheta) / 2.0))
        d_moved.orientation.w = float(np.cos(np.deg2rad(dtheta) / 2.0))
        return d_moved

    def odom_rec(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        sin_ = 2.0 * (q.w * q.z + q.x * q.y)
        cos_ = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.theta = float(np.rad2deg(np.arctan2(sin_, cos_)))
        self.odom_received = True

    def scan_rec(self, msg: LaserScan):
        self.MAX_LIDAR_RANGE = msg.range_max
        front_dists = []
        left_all = []
        right_all = []
        left_side = []
        right_side = []
        left_edge = []
        right_edge = []

        for i, r in enumerate(msg.ranges):
            if np.isnan(r) or np.isinf(r) or r >= msg.range_max or r <= msg.range_min:
                continue

            theta_rad = msg.angle_min + i * msg.angle_increment
            theta_deg = np.rad2deg(theta_rad)

            if abs(theta_deg) <= self.MAX_ANGLE_DEG:
                x_obs = r * np.cos(theta_rad)
                y_obs = r * np.sin(theta_rad)

                if abs(y_obs) <= self.ROBOT_RADIUS:
                    front_dists.append(x_obs)

                if theta_deg > 0:
                    left_all.append(r)
                    if theta_deg >= 15.0:
                        left_side.append(r)
                    if theta_deg >= 23.0:
                        left_edge.append(r)
                elif theta_deg < 0:
                    right_all.append(r)
                    if theta_deg <= -15.0:
                        right_side.append(r)
                    if theta_deg <= -23.0:
                        right_edge.append(r)

        self.front_rs = front_dists
        self.left_clearance = float(np.mean(left_all)) if left_all else msg.range_max
        self.right_clearance = float(np.mean(right_all)) if right_all else msg.range_max
        self.min_left_r = float(min(left_side)) if left_side else msg.range_max
        self.min_right_r = float(min(right_side)) if right_side else msg.range_max
        self.max_left_edge = float(max(left_edge)) if left_edge else msg.range_max
        self.max_right_edge = float(max(right_edge)) if right_edge else msg.range_max
        self.scan_received = True


def main(args=None):
    rclpy.init(args=args) #? Inicializa ROS
    node = ExplorerNode() #? Instancia de un nodo de clase MyNode
    rclpy.spin(node) #? Permite ejecución continua de un nodo
    rclpy.shutdown() #? Cierra el nodo al terminar la ejecución

if __name__ == "__main__":
    main()