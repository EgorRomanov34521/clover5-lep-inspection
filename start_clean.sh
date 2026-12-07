#!/bin/bash
cd ~/clover2-dev
source /opt/ros/jazzy/setup.bash
source install/setup.bash

echo "[1/4] запуск сима (сам заспавнит дрона, НЕ удаляем /tmp/clover2_gz_models)"
ros2 launch clover2_sim gz_simple.launch.py enable_front_camera:=true > /tmp/sim.log 2>&1 &

echo "[2/4] ждём, пока дрон заспавнится и PX4 подключится (до 150 с)"
for i in $(seq 1 150); do
  if ros2 topic echo /mavros/state --once 2>/dev/null | grep -q "connected: True"; then
    echo "PX4 подключен на ${i}с"; break
  fi
  sleep 1
done
ros2 topic echo /mavros/state --once | grep connected || { echo "НЕ подключен — смотри /tmp/sim.log"; exit 1; }

echo "[3/4] взлёт через mavros"
python3 takeoff.py

echo "[4/4] ждём позу трекера и стартуем ноду"
for i in $(seq 1 60); do
  ros2 topic echo /aruco_tracker/pose --once 2>/dev/null | grep -q "position:" && { echo "поза на ${i}с"; break; }
  sleep 1
done
python3 lep_inspector.py
