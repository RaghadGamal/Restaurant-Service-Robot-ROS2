#!/usr/bin/env python3
"""
Web page for sending orders to the waiter robot.

Run it, then open http://<this computer's IP>:8080 on a phone (same Wi-Fi) or
http://localhost:8080 on this computer. Tap a table to send an order.

Topics:
    publishes   /order          std_msgs/Int32      the table number of a new order
    subscribes  /robot_status   std_msgs/String     what the robot is doing, one of:
                                                    'IDLE', 'GOING_TO_TABLE <n>',
                                                    'AT_TABLE <n>', 'RETURNING'
    subscribes  /odom           nav_msgs/Odometry   robot position, for the live map

ROS parameters:
    port (int, 8080)        port of the web page
    host (str, '0.0.0.0')   '0.0.0.0' = reachable from other devices on the network,
                            '127.0.0.1' = only from this computer
"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import socket
import threading
import time

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, String
import yaml

# Only these files can be downloaded from the web folder.
WEB_FILES = {
    '/': ('index.html', 'text/html; charset=utf-8'),
    '/index.html': ('index.html', 'text/html; charset=utf-8'),
    '/style.css': ('style.css', 'text/css; charset=utf-8'),
    '/app.js': ('app.js', 'text/javascript; charset=utf-8'),
}
ODOM_MAX_AGE = 2.0      # seconds; an older position is not shown on the map
MAX_BODY_BYTES = 1024   # an order request is tiny; refuse anything bigger


class OrderUI(Node):
    """ROS side of the web page: sends orders and remembers the robot's state."""

    def __init__(self):
        super().__init__('order_ui')
        self.declare_parameter('port', 8080)
        self.declare_parameter('host', '0.0.0.0')
        self.port = int(self.get_parameter('port').value)
        self.host = str(self.get_parameter('host').value)

        self.web_dir = os.path.join(get_package_share_directory('restaurant_ui'), 'web')
        self.tables = self.load_tables()

        # The web server runs in another thread, so guard the shared state.
        self.lock = threading.Lock()
        self.status = None          # last text on /robot_status
        self.robot = None           # last (x, y, yaw) from /odom
        self.robot_time = 0.0
        self.last_order = None

        self.order_pub = self.create_publisher(Int32, '/order', 10)
        self.create_subscription(String, '/robot_status', self.status_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

    def load_tables(self):
        """Read the table positions from restaurant_navigation/config/tables.yaml."""
        path = os.path.join(get_package_share_directory('restaurant_navigation'),
                            'config', 'tables.yaml')
        with open(path) as f:
            data = yaml.safe_load(f)
        tables = []
        for number, table in sorted(data['tables'].items()):
            x, y = table['center']
            tables.append({'number': int(number), 'x': float(x), 'y': float(y)})
        return tables

    def status_callback(self, msg):
        with self.lock:
            self.status = msg.data

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.robot = (p.x, p.y, yaw)
            self.robot_time = time.monotonic()

    def state(self):
        """Everything the web page shows, as a dict (sent to it as JSON)."""
        with self.lock:
            fresh = self.robot is not None and time.monotonic() - self.robot_time < ODOM_MAX_AGE
            robot = None
            if fresh:
                x, y, yaw = self.robot
                robot = {'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 3)}
            return {
                'status': self.status,
                'manager': self.count_publishers('/robot_status') > 0,
                'robot': robot,
                'tables': self.tables,
                'lastOrder': self.last_order,
            }

    def send_order(self, table):
        """Publish an order. Returns (http status, reply dict)."""
        if table not in [t['number'] for t in self.tables]:
            return 400, {'ok': False, 'error': f'There is no table {table}.'}
        self.order_pub.publish(Int32(data=table))
        with self.lock:
            self.last_order = table
        listeners = self.count_subscribers('/order')
        self.get_logger().info(f'Order for table {table} sent ({listeners} listener(s))')
        return 200, {'ok': True, 'table': table, 'listeners': listeners}


def make_handler(node):
    """Build the HTTP request handler class that talks to the given node."""

    class Handler(BaseHTTPRequestHandler):

        def do_GET(self):
            path = self.path.split('?')[0]
            if path == '/api/state':
                self.send_json(200, node.state())
            elif path in WEB_FILES:
                name, content_type = WEB_FILES[path]
                with open(os.path.join(node.web_dir, name), 'rb') as f:
                    self.send_bytes(200, f.read(), content_type)
            else:
                self.send_json(404, {'ok': False, 'error': 'Not found'})

        def do_POST(self):
            if self.path != '/api/order':
                self.send_json(404, {'ok': False, 'error': 'Not found'})
                return
            length = int(self.headers.get('Content-Length', 0))
            if length > MAX_BODY_BYTES:
                self.send_json(413, {'ok': False, 'error': 'Request too big'})
                return
            try:
                table = int(json.loads(self.rfile.read(length))['table'])
            except (ValueError, KeyError, TypeError):
                self.send_json(400, {'ok': False, 'error': 'Send {"table": <number>}'})
                return
            self.send_json(*node.send_order(table))

        def send_json(self, code, data):
            self.send_bytes(code, json.dumps(data).encode(), 'application/json')

        def send_bytes(self, code, body, content_type):
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, fmt, *args):
            pass  # keep the terminal quiet (the page asks for the state twice a second)

    return Handler


def local_ip():
    """Best guess of this computer's address on the local network."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('10.255.255.255', 1))  # no packet is sent; this only picks a route
            return s.getsockname()[0]
    except OSError:
        return 'localhost'


def main(args=None):
    rclpy.init(args=args)
    node = OrderUI()
    server = ThreadingHTTPServer((node.host, node.port), make_handler(node))
    threading.Thread(target=server.serve_forever, daemon=True).start()

    node.get_logger().info(f'Order page: http://localhost:{node.port}')
    if node.host == '0.0.0.0':
        node.get_logger().info(f'From a phone on the same Wi-Fi: http://{local_ip()}:{node.port}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
