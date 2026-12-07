#!/bin/bash
cd ~/clover2-dev || exit 1
source /opt/ros/jazzy/setup.bash
source install/setup.bash

echo "== убиваю старое =="
pkill -f lep_inspector || true
pkill -f "ros2 launch" || true
pkill -f px4 || true
pkill -f "gz sim" || true
sleep 4

wait_topic() {
python3 - "$1" - <<'PY'
import rclpy, time, sys
from rclpy.node import Node
import sensor_msgs.msg, geometry_msgs.msg
topic = sys.argv[1]
typ = sensor_msgs.msg.Image if "image" in topic else geometry_msgs.msg.PoseStamped
rclpy.init()
class W(Node):
    def __init__(self):
        super().__init__("waiter"); self.got = False
        self.create_subscription(typ, topic, self.cb, 10)
    def cb(self, m): self.got = True
w = W(); t0 = time.time()
while not w.got and time.time() - t0 < 120:
    rclpy.spin_once(w, timeout_sec=0.2)
if not w.got:
    print("НЕТ ТОПИА %s ЗА 120 с. Хвост лога:" % topic); print(open("/tmp/sim.log").read()[-2500:]); sys.exit(1)
print("ТОПИК ЖИВ: %s" % topic)
rclpy.shutdown()
PY
}

blind_takeoff() {
  timeout 9 ros2 topic pub -r 25 /mavros/setpoint_position/local geometry_msgs/msg/PoseStamped \
    "{header: {frame_id: 'local'}, pose: {position: {x: 0.0, y: 0.0, z: 1.6}, orientation: {w: 1.0}}}" > /dev/null 2>&1 &
  PUB=$!
  sleep 2
  ros2 service call /fcu_bridge/arm_disarm clover2_nav_msgs/srv/ArmDisarm "{arm: true}"
  wait $PUB
}

echo "== сим, попытка 1 =="
ros2 launch clover2_sim gz_simple.launch.py enable_front_camera:=true > /tmp/sim.log 2>&1 &
wait_topic /main_camera/camera/image_raw || exit 1
echo "== слепой взлёт для калибровки =="
blind_takeoff
wait_topic /aruco_tracker/pose || exit 1
if [ ! -f map_transform.json ]; then
  echo "== калибровка =="
  python3 calibrate_map.py || exit 1
fi

echo "== перегенерация мира =="
pkill -f "ros2 launch" || true; pkill -f px4 || true; pkill -f "gz sim" || true
sleep 4
python3 generate_world.py || exit 1

echo "== сим, попытка 2 =="
ros2 launch clover2_sim gz_simple.launch.py enable_front_camera:=true > /tmp/sim.log 2>&1 &
wait_topic /main_camera/camera/image_raw || exit 1

echo "== нода =="
nohup python3 lep_inspector.py > /tmp/node.log 2>&1 &
sleep 5
IP=$(hostname -I | awk '{print $1}')
echo "=================================================="
echo "ГОТОВО. Открой: http://$IP:8080  и жми Старт."
echo "Эхо: ros2 topic echo /insulators   Логи: /tmp/sim.log /tmp/node.log"
