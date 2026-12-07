# LEP Inspector

Система автономного осмотра ЛЭП дроном клевер2

## Архитектура
Нода lep_inspector.py на ros2 и python. Веб-интерфейс на порту 8080 для запуска миссии. Aruco-трекер для локализации в пространстве. Симулятор gazebo с миром clover2_aruco.sdf

## Запуск
    cd ~/clover2-dev
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    ros2 launch clover2_sim gz_simple.launch.py enable_front_camera:=true
    python3 lep_inspector.py

Открыть в браузере http://localhost:8080 и нажать старт

## Структура
lep_inspector.py - основная нода миссии
index.html - веб-интерфейс
world_gen.py - генератор мира с эталоном
calibration.yaml - калибровка камеры
src/clover2-sim/ - пакеты симулятора

## Зависимости
ros2 jazzy, gazeo, PX4, mavros, opencv, aruco

## Лицензия
MIT
