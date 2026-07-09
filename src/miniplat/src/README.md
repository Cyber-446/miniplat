# miniplat

## Установка

### 1. Запуск ситсемы управления

```bash
cd /home/dood/miniplat_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch mobile_platform_bringup bringup.launch.py
```

### 2. Подклюючение джойстика


```bash
ros2 launch mobile_platform_bringup teleop.launch.py joy_dev:=/dev/input/js0
```

## При необходимости проверка поворота на угол и движение вперед

Поворот:

```bash
ros2 run mobile_platform_bringup turn_90deg.py
```

Вперед:

```bash
ros2 run mobile_platform_bringup drive_forward_50cm.py --speed 0.18
```

Отображение одометрии:

```bash
ros2 run mobile_platform_bringup odom_distance_monitor.py --new-lines --rate 1
```
