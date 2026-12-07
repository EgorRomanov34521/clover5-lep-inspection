#!/usr/bin/env python3
import json, math, threading
import numpy as np, rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
SPAWN = (1.0, 1.0, math.pi)
class C(Node):
    def __init__(self):
        super().__init__("calib"); self.done = threading.Event()
        self.create_subscription(PoseStamped, "/aruco_tracker/pose", self.cb, 10)
    def cb(self, m):
        p = m.pose.position
        y = math.atan2(2*(m.pose.orientation.w*m.pose.orientation.z + m.pose.orientation.x*m.pose.orientation.y),
                       1-2*(m.pose.orientation.y**2 + m.pose.orientation.z**2))
        pm = np.array([p.x, p.y]); dw = np.array([math.cos(SPAWN[2]), math.sin(SPAWN[2])])
        best = None
        for mir in (np.eye(2), np.array([[-1.0,0],[0,1.0]])):
            for k in range(4):
                th = k*math.pi/2
                R = np.array([[math.cos(th),-math.sin(th)],[math.sin(th),math.cos(th)]])
                M = R @ mir; t = pm - M @ np.array(SPAWN[:2]); d = M @ dw
                ang = abs((math.atan2(d[1], d[0]) - y + math.pi) % (2*math.pi) - math.pi)
                if best is None or ang < best[0]: best = (ang, M, t)
        ang, M, t = best
        json.dump({"M": M.tolist(), "t": t.tolist(), "yaw_err_rad": round(ang,3)},
                  open("/home/pi/clover2-dev/map_transform.json","w"), indent=1)
        print("CALIB OK yaw_err=%.3f" % ang); self.done.set()
def main():
    rclpy.init(); n = C()
    while not n.done.is_set(): rclpy.spin_once(n, timeout_sec=0.1)
    rclpy.shutdown()
main()
