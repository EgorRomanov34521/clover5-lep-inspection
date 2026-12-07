# ЛЭП инспекция
Система автономного осмотра ЛЭП дроном клевер2

## Запуск
    cd ~/clover2-dev
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    ros2 launch clover2_sim gz_simple.launch.py enable_front_camera:=true
    python3 lep_inspector.py
Открыть в браузере http://localhost:8080 и нажать старт

## Клонирование репозитория
В верхней части репозитория нажмите кнопку "code" и в списке выберите donwload zip, затем распакуйте его и перенесите в виртуальную машину, далее следуйте инструкции по запуску выше
