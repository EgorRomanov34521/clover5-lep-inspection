#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mavros_msgs.srv import CommandBool, SetMode
from mavros_msgs.msg import State
import time
import threading
from http.server import HTTPServer, BaseHTTPRequestHandler
import json
import os

class LepInspector(Node):
    def __init__(self):
        super().__init__('lep_inspector')
        self.state_sub = self.create_subscription(State, '/mavros/state', self.state_cb, 10)
        self.sp_pub = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        self.pose_sub = self.create_subscription(PoseStamped, '/aruco_tracker/pose', self.pose_cb, 10)
        self.arm_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_cli = self.create_client(SetMode, '/mavros/set_mode')
        self.state = State()
        self.current_pose = None
        self.mission_active = False
        self.web_thread = threading.Thread(target=self.start_web, daemon=True)
        self.web_thread.start()
        self.get_logger().info('LepInspector started. Web :8080')

    def state_cb(self, msg):
        self.state = msg

    def pose_cb(self, msg):
        self.current_pose = msg

    def start_web(self):
        node = self
        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path == '/' or self.path == '/index.html':
                    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'index.html')
                    self.send_response(200)
                    self.send_header('Content-type', 'text/html')
                    self.end_headers()
                    with open(path, 'rb') as f:
                        self.wfile.write(f.read())
                else:
                    self.send_response(404)
                    self.end_headers()
            def do_POST(self):
                if self.path == '/start':
                    if node.mission_active:
                        resp = {'message': 'Миссия уже идёт'}
                    else:
                        t = threading.Thread(target=node.run_mission, daemon=True)
                        t.start()
                        resp = {'message': 'Миссия запущена'}
                    self.send_response(200)
                    self.send_header('Content-type', 'application/json')
                    self.end_headers()
                    self.wfile.write(json.dumps(resp).encode())
                else:
                    self.send_response(404)
                    self.end_headers()
            def log_message(self, format, *args):
                pass
        server = HTTPServer(('0.0.0.0', 8080), Handler)
        server.serve_forever()

    def send_setpoint(self, x, y, z):
        sp = PoseStamped()
        sp.header.frame_id = 'local'
        sp.header.stamp = self.get_clock().now().to_msg()
        sp.pose.position.x = x
        sp.pose.position.y = y
        sp.pose.position.z = z
        sp.pose.orientation.w = 1.0
        self.sp_pub.publish(sp)

    def takeoff(self):
        for _ in range(100):
            self.send_setpoint(0.0, 0.0, 1.6)
            time.sleep(0.04)
        req = SetMode.Request()
        req.custom_mode = 'OFFBOARD'
        self.mode_cli.call(req)
        time.sleep(1)
        from clover2_nav_msgs.srv import ArmDisarm
        arm_cli = self.create_client(ArmDisarm, '/fcu_bridge/arm_disarm')
        req = ArmDisarm.Request()
        req.arm = True
        arm_cli.call(req)
        for _ in range(200):
            self.send_setpoint(0.0, 0.0, 1.6)
            time.sleep(0.04)

    def run_mission(self):
        self.get_logger().info('Mission started')
        self.mission_active = True
        self.takeoff()
        self.get_logger().info('Waiting for pose...')
        for i in range(300):
            if self.current_pose is not None:
                self.get_logger().info(f'Pose received: z={self.current_pose.pose.position.z:.2f}')
                break
            time.sleep(0.1)
        if self.current_pose is None:
            self.get_logger().error('No pose after takeoff')
            self.mission_active = False
            return
        waypoints = [
            (1.0, 1.0, 2.0),
            (2.0, 1.0, 2.0),
            (2.0, 2.0, 2.0),
            (1.0, 2.0, 2.0),
        ]
        for wp in waypoints:
            for _ in range(200):
                self.send_setpoint(wp[0], wp[1], wp[2])
                time.sleep(0.04)
            time.sleep(1)
        self.send_setpoint(0.0, 0.0, 0.0)
        for _ in range(200):
            self.send_setpoint(0.0, 0.0, 0.0)
            time.sleep(0.04)
        self.get_logger().info('Mission complete')
        self.mission_active = False

def main():
    rclpy.init()
    node = LepInspector()
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
