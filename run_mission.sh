#!/bin/bash

echo "=== Очистка ==="
pkill -9 -f gz 2>/dev/null
pkill -9 -f px4 2>/dev/null
pkill -9 -f "ros2 launch" 2>/dev/null
pkill -9 -f lep_inspector 2>/dev/null
pkill -9 -f takeoff 2>/dev/null
pkill -9 -f ros2 2>/dev/null
sleep 3
rm -rf /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* /dev/shm/lttng-* /dev/shm/ros_* 2>/dev/null
rm -rf /tmp/clover2_px4_workdir /tmp/clover2_gz_models 2>/dev/null
echo "Очистка завершена"

echo "=== Запуск симулятора ==="
cd ~/clover2-dev
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch clover2_sim gz_simple.launch.py enable_front_camera:=true > /tmp/sim.log 2>&1 &
SIM_PID=$!
echo "Симулятор запущен (PID: $SIM_PID)"

echo "=== Ожидание стабилизации PX4 (до 120 сек) ==="
STABLE=0
for i in $(seq 1 120); do
    if ros2 topic hz /mavros/state 2>&1 | grep -q "average rate"; then
        echo "PX4 стабилен на $i секунде"
        STABLE=1
        break
    fi
    sleep 1
done

if [ $STABLE -eq 0 ]; then
    echo "ОШИБКА: PX4 не стабилизировался за 120 сек"
    echo "Последние строки лога:"
    tail -20 /tmp/sim.log
    exit 1
fi

echo "=== Взлёт дрона ==="
python3 ~/clover2-dev/takeoff.py

echo "=== Ожидание позы от трекера ==="
POSE_OK=0
for i in $(seq 1 60); do
    if ros2 topic echo /aruco_tracker/pose --once 2>&1 | grep -q "position:"; then
        echo "Поза получена на $i секунде"
        POSE_OK=1
        break
    fi
    sleep 1
done

if [ $POSE_OK -eq 0 ]; then
    echo "ОШИБКА: поза не получена за 60 сек"
    exit 1
fi

echo "=== Запуск ноды миссии ==="
python3 ~/clover2-dev/lep_inspector.py > /tmp/node.log 2>&1 &
NODE_PID=$!
echo "Нода запущена (PID: $NODE_PID)"

sleep 5
echo "========================================="
echo "ГОТОВО! Открой http://localhost:8080"
echo "Жми Старт и смотри миссию"
echo "Логи: /tmp/sim.log и /tmp/node.log"
echo "========================================="

# Ждём завершения ноды
wait $NODE_PID
