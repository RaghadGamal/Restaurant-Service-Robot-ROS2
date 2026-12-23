#!/usr/bin/env python3
"""
Delivery manager: the "brain" that turns a table number into robot trips.

For every order it plans two trips with astar_planner:
    1. kitchen -> chosen table   (obstacles = the other 8 tables)
    2. chosen table -> kitchen   (obstacles = all 9 tables)
go_to_goal drives each path and says when it has arrived.

Topics:
    subscribes  /order           std_msgs/Int32    table number from the order page (1-9)
    subscribes  /goal_reached    std_msgs/Bool     from go_to_goal: the robot arrived
    subscribes  final_waypoints  std_msgs/String   from astar_planner (to notice "no path")
    publishes   /positions       std_msgs/Float64MultiArray
                                 [start_x, start_y, goal_x, goal_y, table_x, table_y, ...]
    publishes   /robot_status    std_msgs/String   IDLE, GOING_TO_TABLE n, AT_TABLE n, RETURNING

States:
    IDLE --order--> GOING_TO_TABLE --arrived--> AT_TABLE --wait--> RETURNING --arrived--> IDLE
"""

from collections import deque
import json
import os

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray, Int32, String
import yaml

IDLE = 'IDLE'
GOING = 'GOING_TO_TABLE'
AT_TABLE = 'AT_TABLE'
RETURNING = 'RETURNING'


class DeliveryManager(Node):

    def __init__(self):
        super().__init__('delivery_manager')

        # How long the robot waits at the table so the customer can take the order (s)
        self.declare_parameter('wait_at_table', 5.0)
        # Where the table positions are stored (empty = the one in this package)
        self.declare_parameter('tables_file', '')
        self.wait_at_table = float(self.get_parameter('wait_at_table').value)

        self.load_tables()

        # ---- state ----
        self.state = IDLE
        self.table = None           # table being served right now
        self.queue = deque()        # orders that arrived while the robot was busy
        self.wait_timer = None

        # ---- ROS ----
        self.create_subscription(Int32, '/order', self.order_callback, 10)
        self.create_subscription(Bool, '/goal_reached', self.reached_callback, 10)
        self.create_subscription(String, 'final_waypoints', self.plan_callback, 10)
        self.positions_pub = self.create_publisher(Float64MultiArray, '/positions', 10)
        self.status_pub = self.create_publisher(String, '/robot_status', 10)

        # Repeat the status every second, so a page opened later still sees it
        self.create_timer(1.0, self.publish_status)

        self.get_logger().info(
            f'Delivery manager ready: {len(self.tables)} tables, kitchen at '
            f'({self.home[0]:.2f}, {self.home[1]:.2f}). Waiting for /order...')
        self.publish_status()

    # =========================================================
    # TABLES
    # =========================================================
    def load_tables(self):
        path = self.get_parameter('tables_file').value
        if not path:
            path = os.path.join(
                get_package_share_directory('restaurant_navigation'), 'config', 'tables.yaml')
        with open(path) as f:
            data = yaml.safe_load(f)

        self.home = (float(data['home']['x']), float(data['home']['y']))
        self.tables = {}
        for number, table in data['tables'].items():
            self.tables[int(number)] = {
                'center': (float(table['center'][0]), float(table['center'][1])),
                'goal': (float(table['goal']['x']), float(table['goal']['y'])),
            }

    def table_centers(self, skip=None):
        """Return the centres of all tables except `skip`, as a flat list."""
        flat = []
        for number in sorted(self.tables):
            if number != skip:
                flat.extend(self.tables[number]['center'])
        return flat

    # =========================================================
    # ORDERS
    # =========================================================
    def order_callback(self, msg):
        table = int(msg.data)
        if table not in self.tables:
            self.get_logger().warning(f'There is no table {table}; order ignored.')
            return

        if self.state == IDLE:
            self.start_delivery(table)
        else:
            self.queue.append(table)
            self.get_logger().info(
                f'Busy, so order for table {table} is queued '
                f'({len(self.queue)} waiting).')

    def start_delivery(self, table):
        self.table = table
        self.set_state(GOING)
        # Trip 1: start = kitchen, goal = the table, obstacles = the other 8 tables
        self.send_plan(self.home, self.tables[table]['goal'], self.table_centers(skip=table))

    def start_return(self):
        self.wait_timer.cancel()
        self.wait_timer = None
        self.set_state(RETURNING)
        # Trip 2: start = the table, goal = kitchen, obstacles = all 9 tables
        self.send_plan(self.tables[self.table]['goal'], self.home, self.table_centers())

    def finish(self):
        self.get_logger().info(f'Back in the kitchen after serving table {self.table}.')
        self.table = None
        self.set_state(IDLE)
        if self.queue:
            self.start_delivery(self.queue.popleft())

    # =========================================================
    # PLANNING
    # =========================================================
    def send_plan(self, start, goal, obstacles):
        msg = Float64MultiArray()
        msg.data = [start[0], start[1], goal[0], goal[1]] + obstacles
        self.get_logger().info(
            f'Asking A* for a path from ({start[0]:.2f}, {start[1]:.2f}) to '
            f'({goal[0]:.2f}, {goal[1]:.2f}) around {len(obstacles) // 2} tables.')
        self.positions_pub.publish(msg)

    def plan_callback(self, msg):
        """Notice when A* could not find a path, so the robot doesn't wait forever."""
        try:
            path = json.loads(msg.data)
        except ValueError:
            return
        if path or self.state not in (GOING, RETURNING):
            return
        self.get_logger().error(
            f'A* found no path while {self.status_text()}. Order for table '
            f'{self.table} cancelled.')
        self.table = None
        self.set_state(IDLE)
        if self.queue:
            self.start_delivery(self.queue.popleft())

    # =========================================================
    # ARRIVALS (from go_to_goal)
    # =========================================================
    def reached_callback(self, msg):
        if not msg.data:
            return
        if self.state == GOING:
            self.set_state(AT_TABLE)
            self.get_logger().info(
                f'Serving table {self.table} for {self.wait_at_table:.0f} s...')
            self.wait_timer = self.create_timer(self.wait_at_table, self.start_return)
        elif self.state == RETURNING:
            self.finish()

    # =========================================================
    # STATUS
    # =========================================================
    def status_text(self):
        if self.state in (GOING, AT_TABLE):
            return f'{self.state} {self.table}'
        return self.state

    def set_state(self, state):
        self.state = state
        self.get_logger().info(f'Status: {self.status_text()}')
        self.publish_status()

    def publish_status(self):
        self.status_pub.publish(String(data=self.status_text()))


def main(args=None):
    rclpy.init(args=args)
    node = DeliveryManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
