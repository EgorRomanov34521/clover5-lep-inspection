#!/usr/bin/env python3
import time, rclpy
from rclpy.node import Node
from std_msgs.msg import Header
from geometry_msgs.msg import PoseStamped
from mavros_msgs.srv import SetMode, CommandBool
from mavros_msgs.msg import State

rclpy.init()

class Takeoff(Node):
    def __init__(self):
        super().__init__("takeoff")
        self.state_sub = self.create_subscription(State, "/mavros/state", self.state_cb, 10)
        self.sp_pub = self.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)
        self.mode_cli = self.create_client(SetMode, "/mavros/set_mode")
        self.arm_cli = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.state = State()
    def state_cb(self, m): self.state = m

n = Takeoff()
t0 = time.time()
while not n.state.connected and time.time() - t0 < 10:
    rclpy.spin_once(n, timeout_sec=0.1)
print("connected:", n.state.connected)

sp = PoseStamped()
sp.header.frame_id = "local"
sp.pose.position.z = 1.6
sp.pose.orientation.w = 1.0

# Шлём сетпоинты 2 секунды до перехода в OFFBOARD
print("sending setpoints...")
for _ in range(50):
    sp.header.stamp = n.get_clock().now().to_msg()
    n.sp_pub.publish(sp)
    time.sleep(0.04)

# OFFBOARD
print("set OFFBOARD")
req = SetMode.Request(); req.custom_mode = "OFFBOARD"
n.mode_cli.call_async(req)
time.sleep(1)

# ARM
print("arm")
req = CommandBool.Request(); req.value = True
n.arm_cli.call_async(req)
time.sleep(1)

# Продолжаем слать пока не взлетит
print("waiting for takeoff...")
t0 = time.time()
while time.time() - t0 < 30:
    sp.header.stamp = n.get_clock().now().to_msg()
    n.sp_pub.publish(sp)
    time.sleep(0.04)
    rclpy.spin_once(n, timeout_sec=0.05)
    # Проверяем высоту через локальную одометрию
    # просто ждём

print("DONE — дрон должен быть в воздухе")
rclpy.shutdown()
