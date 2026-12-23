#!/usr/bin/env python3
"""
A* path planner for the restaurant.

It receives a start, a goal and any number of tables (obstacles), finds the
shortest path that keeps the robot away from every table, and publishes the
path as a few waypoints.

Topics:
    subscribes  /positions       std_msgs/Float64MultiArray
                                 [start_x, start_y, goal_x, goal_y,
                                  table1_x, table1_y, table2_x, table2_y, ...]
                                 (any number of tables, given by their centres)
    publishes   final_waypoints  std_msgs/String
                                 JSON list [{"x": .., "y": ..}, ...] from start to goal,
                                 or [] when there is no path
"""

import heapq
import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String

SQRT2 = math.sqrt(2.0)
MOVES = [
    (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
    (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2),
]


class AStarPlanner(Node):

    def __init__(self):
        super().__init__('astar_planner')

        # Grid cell size (m)
        self.declare_parameter('resolution', 0.05)
        # Robot radius + a safety margin (m). The dress is 0.36 m, so 0.50 keeps
        # 14 cm between the robot and the tables. Table stop points are 0.95 m in
        # front of the table centre, so this must stay below 0.95 - 0.4 = 0.55.
        self.declare_parameter('robot_radius', 0.50)
        # Size of one table with its chairs (m): 0.8 along x, 2.1 along y
        self.declare_parameter('table_size_x', 0.8)
        self.declare_parameter('table_size_y', 2.1)
        # Where the robot's centre may go: inside the walls, and in front of
        # the kitchen counter (the counter's front edge is at x = -0.9)
        self.declare_parameter('x_min', -0.45)
        self.declare_parameter('x_max', 12.45)
        self.declare_parameter('y_min', -6.45)
        self.declare_parameter('y_max', 6.45)

        self.resolution = float(self.get_parameter('resolution').value)
        robot_radius = float(self.get_parameter('robot_radius').value)
        # A table blocks a rectangle: the table itself made bigger by the robot
        # radius on every side. The planner then only has to think about the
        # robot's centre point.
        self.half_x = float(self.get_parameter('table_size_x').value) / 2 + robot_radius
        self.half_y = float(self.get_parameter('table_size_y').value) / 2 + robot_radius
        self.x_min = float(self.get_parameter('x_min').value)
        self.x_max = float(self.get_parameter('x_max').value)
        self.y_min = float(self.get_parameter('y_min').value)
        self.y_max = float(self.get_parameter('y_max').value)

        self.obstacles = []

        self.subscription = self.create_subscription(
            Float64MultiArray, '/positions', self.positions_callback, 10
        )
        self.publisher = self.create_publisher(String, 'final_waypoints', 10)

    # =========================================================
    # COLLISION CHECKS
    # =========================================================
    def blocked(self, x, y):
        """Return True if the robot's centre can't be at (x, y)."""
        if not (self.x_min <= x <= self.x_max and self.y_min <= y <= self.y_max):
            return True  # outside the room
        for ox, oy in self.obstacles:
            if abs(x - ox) < self.half_x and abs(y - oy) < self.half_y:
                return True  # too close to this table
        return False

    def segment_free(self, a, b):
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(dist / (self.resolution * 0.5)))
        for i in range(n + 1):
            t = i / n
            if self.blocked(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])):
                return False
        return True

    # =========================================================
    # A* (8-connected grid over the whole room)
    # =========================================================
    def plan(self, start, goal):
        res = self.resolution
        x_min, y_min = self.x_min, self.y_min
        cols = int(math.ceil((self.x_max - x_min) / res)) + 1
        rows = int(math.ceil((self.y_max - y_min) / res)) + 1

        def to_cell(p):
            return (int(round((p[0] - x_min) / res)),
                    int(round((p[1] - y_min) / res)))

        def to_xy(c):
            return (x_min + c[0] * res, y_min + c[1] * res)

        s = to_cell(start)
        g = to_cell(goal)

        def free(c):
            if c == s or c == g:
                return True
            x, y = to_xy(c)
            return not self.blocked(x, y)

        def h(c):
            return math.hypot(c[0] - g[0], c[1] - g[1])

        open_heap = [(h(s), 0.0, s)]
        g_cost = {s: 0.0}
        parent = {}
        closed = set()
        found = False

        while open_heap:
            _, gc, cur = heapq.heappop(open_heap)
            if cur in closed:
                continue
            if cur == g:
                found = True
                break
            closed.add(cur)

            for dx, dy, cost in MOVES:
                nb = (cur[0] + dx, cur[1] + dy)
                if not (0 <= nb[0] < cols and 0 <= nb[1] < rows):
                    continue
                if nb in closed or not free(nb):
                    continue
                ng = gc + cost
                if ng < g_cost.get(nb, float('inf')):
                    g_cost[nb] = ng
                    parent[nb] = cur
                    heapq.heappush(open_heap, (ng + h(nb), ng, nb))

        if not found:
            return None

        cells = [g]
        while cells[-1] in parent:
            cells.append(parent[cells[-1]])
        cells.reverse()

        path = [to_xy(c) for c in cells]
        path[0] = start          # exact start
        path[-1] = goal          # exact goal
        if len(path) == 1:
            path = [start, goal]
        return path

    # =========================================================
    # PATH SMOOTHING (remove unnecessary waypoints)
    # =========================================================
    def smooth(self, path):
        out = [path[0]]
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not self.segment_free(path[i], path[j]):
                j -= 1
            out.append(path[j])
            i = j
        return out

    # =========================================================
    # POSITIONS CALLBACK
    # =========================================================
    def positions_callback(self, msg):
        data = [float(v) for v in msg.data]
        # start (2) + goal (2) + 2 numbers per table
        if len(data) < 4 or len(data) % 2 != 0:
            self.get_logger().warning(
                'Expected [start_x, start_y, goal_x, goal_y, table_x, table_y, ...]')
            return

        start = (data[0], data[1])
        goal = (data[2], data[3])
        self.obstacles = [(data[i], data[i + 1]) for i in range(4, len(data), 2)]
        self.get_logger().info(
            f'Planning from {start} to {goal} around {len(self.obstacles)} tables')

        out = String()
        path = self.plan(start, goal)
        if path is None:
            self.get_logger().warning(
                "No valid path found. Is the goal inside a table's keep-out area? "
                "Try a smaller 'robot_radius' parameter.")
            out.data = '[]'
            self.publisher.publish(out)
            return

        path = self.smooth(path)
        waypoints = [{'x': round(p[0], 3), 'y': round(p[1], 3)} for p in path]
        self.get_logger().info(f'Generated Waypoints: {waypoints}')

        out.data = json.dumps(waypoints)
        self.publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = AStarPlanner()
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
