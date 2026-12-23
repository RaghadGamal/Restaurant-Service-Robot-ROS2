#!/usr/bin/env python3
"""
Drive the robot along a list of waypoints.

Topics:
    subscribes  final_waypoints  std_msgs/String    JSON list [{"x": .., "y": ..}, ...]
                                                    from astar_planner
    subscribes  /odom            nav_msgs/Odometry  where the robot is (feedback)
    publishes   /cmd_vel         geometry_msgs/Twist
    publishes   /goal_reached    std_msgs/Bool      True once the last waypoint is reached
"""

import json
import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


class GoToGoal(Node):

    def __init__(self):

        super().__init__('go_to_goal')

        # =====================================================
        # GOAL
        # =====================================================
        self.goal_x = 0.0
        self.goal_y = 0.0

        # =====================================================
        # WAYPOINT LOGIC
        # =====================================================
        self.waypoints_list = []
        self.wp_index = 1
        self.waypoints_loaded = False

        # Every new plan starts a new trip (delivery_manager sends one per trip).
        self.wp_sub = self.create_subscription(
            String,
            'final_waypoints',
            self.waypoints_callback,
            10
        )

        # =====================================================
        # CONTROLLER PARAMETERS
        # =====================================================
        self.K_LINEAR = 1.0
        self.K_ANGULAR = 0.5

        self.MAX_LINEAR = 1.0       # m/s
        self.MAX_ANGULAR = 1.0
        self.GOAL_TOLERANCE = 0.1
        # Turn in place until the robot points (almost) at the waypoint, then drive.
        # This keeps the robot on the straight lines A* planned between tables.
        self.MAX_HEADING_ERROR = math.radians(10.0)

        # =====================================================
        # ROBOT STATE
        # =====================================================
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.odom_received = False
        self.goal_reached = False

        # =====================================================
        # ROS
        # =====================================================
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Tells delivery_manager that the robot arrived at the end of the path
        self.reached_pub = self.create_publisher(
            Bool,
            '/goal_reached',
            10
        )

        self.timer = self.create_timer(
            0.05,
            self.control_loop
        )
        self.get_logger().info('========================================')
        self.get_logger().info('        GO-TO-GOAL CONTROLLER (REAL ROBOT)')
        self.get_logger().info('========================================')
        self.get_logger().info('Waiting for /odom and /final_waypoints...')

    # =========================================================
    # WAYPOINTS CALLBACK
    # =========================================================
    def waypoints_callback(self, msg):

        try:
            data = json.loads(msg.data)

            if len(data) < 2:
                # astar_planner sends an empty list when it finds no path
                self.get_logger().error('No path to follow (empty plan).')
                return

            # Waypoints are in the same frame as /odom (the world), so they are
            # used as they are. data[0] is the start, so driving begins at data[1].
            self.waypoints_list = data
            self.wp_index = 1
            self.waypoints_loaded = True

            self.get_logger().info(f'Received {len(data)} waypoints.')

            self.load_current_waypoint()

        except Exception as e:
            self.get_logger().error(f'Parse error: {e}')

    # =========================================================
    # LOAD CURRENT WAYPOINT
    # =========================================================
    def load_current_waypoint(self):

        if self.wp_index >= len(self.waypoints_list):
            self.goal_reached = True
            self.stop_robot()
            self.reached_pub.publish(Bool(data=True))
            self.get_logger().info('================================')
            self.get_logger().info('ALL WAYPOINTS REACHED!')
            self.get_logger().info('================================')
            return

        target_wp = self.waypoints_list[self.wp_index]

        self.goal_x = target_wp['x']
        self.goal_y = target_wp['y']

        self.goal_reached = False

        self.get_logger().info(
            f'NEW WAYPOINT [{self.wp_index}/{len(self.waypoints_list) - 1}] '
            f'X={self.goal_x:.2f}, Y={self.goal_y:.2f}'
        )

    # =========================================================
    # ODOM CALLBACK
    # =========================================================
    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)
        self.odom_received = True

    # =========================================================
    # NORMALIZE ANGLE
    # =========================================================
    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    # =========================================================
    # PUBLISH CMD_VEL
    # =========================================================
    def publish_cmd(self, linear, angular):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    # =========================================================
    # STOP
    # =========================================================
    def stop_robot(self):
        self.publish_cmd(0.0, 0.0)

    # =========================================================
    # CONTROL LOOP
    # =========================================================
    def control_loop(self):
        if not self.odom_received or not self.waypoints_loaded:
            return

        if self.goal_reached:
            self.stop_robot()
            return

        # =====================================================
        # POSITION ERROR
        # =====================================================
        dx = self.goal_x - self.x
        dy = self.goal_y - self.y
        distance = math.sqrt(dx * dx + dy * dy)

        # =====================================================
        # WAYPOINT REACHED
        # =====================================================
        if distance <= self.GOAL_TOLERANCE:
            self.stop_robot()
            self.get_logger().info(
                f'Waypoint {self.wp_index} reached! '
                f'Position: X={self.x:.3f} Y={self.y:.3f}'
            )
            self.wp_index += 1
            self.load_current_waypoint()
            return

        # =====================================================
        # HEADING
        # =====================================================
        target_yaw = math.atan2(dy, dx)
        heading_error = self.normalize_angle(target_yaw - self.yaw)

        # =====================================================
        # ANGULAR CONTROL
        # =====================================================
        angular_velocity = self.K_ANGULAR * heading_error
        angular_velocity = max(-self.MAX_ANGULAR,
                               min(self.MAX_ANGULAR, angular_velocity))

        # =====================================================
        # LINEAR CONTROL
        # =====================================================
        if abs(heading_error) > self.MAX_HEADING_ERROR:
            linear_velocity = 0.0
        else:
            linear_velocity = self.K_LINEAR * distance
            linear_velocity = max(0.0, min(self.MAX_LINEAR, linear_velocity))

        # =====================================================
        # PUBLISH
        # =====================================================
        self.publish_cmd(linear_velocity, angular_velocity)

        self.get_logger().info(
            f'GOAL X={self.goal_x:.2f} Y={self.goal_y:.2f} | '
            f'POSE X={self.x:.2f} Y={self.y:.2f} YAW={math.degrees(self.yaw):.1f}° | '
            f'D={distance:.2f} ERR={math.degrees(heading_error):.1f}° | '
            f'CMD V={linear_velocity:.2f} W={angular_velocity:.2f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = GoToGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
