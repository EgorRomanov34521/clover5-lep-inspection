#!/bin/bash
cd ~/clover2-dev
source /opt/ros/jazzy/setup.bash
source install/setup.bash

echo "[1] зачистка"
pkill -9 -f gz; pkill -9 -f ruby; pkill -9 -f px4; pkill -9 -f mavros; pkill -9 -f "ros2 launch"; pkill -f lep_inspector
sleep 3
rm -rf /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* /dev/shm/lttng-* /dev/shm/ros_* 2>/dev/null
rm -rf /tmp/clover2_px4_workdir 2>/dev/null

echo "[2] запуск сима (PX4 и mavros поднимутся сами, ничего руками не трогаем)"
ros2 launch clover2_sim gz_simple.launch.py enable_front_camera:=true > /tmp/sim.log 2>&1 &

echo "[3] ждём connected: True (до 150 сек)"
OK=0
for i in $(seq 1 150); do
  if ros2 topic echo /mavros/state --once 2>/dev/null | grep -q "connected: True"; then
    echo "FCU подключен на ${i}с"; OK=1; break
  fi
  sleep 1
done
if [ $OK -eq 0 ]; then echo "FCU не подключился — последние строки sim.log:"; tail -15 /tmp/sim.log; exit 1; fi

echo "[4] запуск ноды (она сама взлетит через blind_takeoff и пойдёт миссию)"
python3 lep_inspector.py
