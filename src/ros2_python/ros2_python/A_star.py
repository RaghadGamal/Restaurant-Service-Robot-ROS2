#!/usr/bin/env python3

import heapq
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String, Float64MultiArray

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
        # Keep-out radius around each obstacle marker (m):
        # obstacle half-size + robot radius (~0.09 for the Burger) + margin
        self.declare_parameter('clearance', 0.20)
        # Extra free space searched around all markers (m)
        self.declare_parameter('margin', 1.0)

        self.resolution = float(self.get_parameter('resolution').value)
        self.clearance = float(self.get_parameter('clearance').value)
        self.margin = float(self.get_parameter('margin').value)

        self.obstacles = []
        self.last_coords = None

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.subscription = self.create_subscription(
            Float64MultiArray, '/positions', self.positions_callback, latched
        )
        self.publisher = self.create_publisher(String, 'final_waypoints', latched)

    # =========================================================
    # COLLISION CHECKS
    # =========================================================
    def blocked(self, x, y):
        r2 = self.clearance ** 2
        for ox, oy in self.obstacles:
            if (x - ox) ** 2 + (y - oy) ** 2 < r2:
                return True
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
    # A* (8-connected, bounded grid)
    # =========================================================
    def plan(self, start, goal):
        res = self.resolution
        pts = [start, goal] + self.obstacles
        x_min = min(p[0] for p in pts) - self.margin
        x_max = max(p[0] for p in pts) + self.margin
        y_min = min(p[1] for p in pts) - self.margin
        y_max = max(p[1] for p in pts) + self.margin
        cols = int(math.ceil((x_max - x_min) / res)) + 1
        rows = int(math.ceil((y_max - y_min) / res)) + 1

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
        if len(msg.data) < 10:
            self.get_logger().warning("Expected 10 values in /positions")
            return

        coords = [float(v) for v in msg.data[:10]]

        # The averager republishes the same values every second:
        # plan once per scene, otherwise the robot would be re-planned forever.
        if self.last_coords is not None and max(
                abs(a - b) for a, b in zip(coords, self.last_coords)) < 0.01:
            return
        self.last_coords = coords

        start = (coords[0], coords[1])
        goal = (coords[2], coords[3])
        self.obstacles = [(coords[4], coords[5]),
                          (coords[6], coords[7]),
                          (coords[8], coords[9])]

        path = self.plan(start, goal)
        if path is None:
            self.get_logger().warning(
                "No valid path found. Is the goal inside an obstacle's "
                "clearance? Try a smaller 'clearance' parameter."
            )
            return

        path = self.smooth(path)
        waypoints = [{"x": round(p[0], 3), "y": round(p[1], 3)} for p in path]
        self.get_logger().info(f"Generated Waypoints: {waypoints}")

        out = String()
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
