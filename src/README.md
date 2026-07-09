# Miniplat WS

ROS 2 Jazzy workspace для мобильной платформы с:

- `ros2_control` и UART-интерфейсом к STM32
- кинематикой `mecanum_drive_controller`
- 3D-моделью платформы и сенсорной башней
- джойстиком через `teleop_twist_joy`
- LiDAR + IMU + `LIO-SAM`

## Структура

Основные рабочие пакеты:

- `mobile_platform_description`  
  URDF/Xacro, меши, `ros2_control`-описание, конфиги RViz и контроллеров.

- `mobile_base_hardware`  
  Плагин `ros2_control`, который общается со STM32 по `/dev/ttyUSB0`.

- `mobile_platform_bringup`  
  Launch-файлы, teleop, тестовые и калибровочные скрипты.

- `pwm_teleop`  
  Старый прямой teleop нижнего уровня. Нужен только как запасной вариант.

Побочная ветка с сенсорами и SLAM лежит в:

- `miniplat/src`

Из нее используются:

- `mini_lidar`
- `bluespace_ai_xsens_ros_mti_driver`
- `LIO-SAM`

Дубликаты пакетов `mobile_*` внутри `miniplat/src` отключены через `COLCON_IGNORE`, чтобы не было конфликтов имен.

## Архитектура

Поток управления:

1. Джойстик или тестовый скрипт публикует команду в `/mecanum_drive_controller/reference`.
2. `mecanum_drive_controller` считает целевые скорости колес.
3. `ros2_control_node` передает команды в `mobile_base_hardware`.
4. `mobile_base_hardware` конвертирует команды в RPM и отправляет пакет по UART в STM32.
5. STM32 управляет моторами и отдает скорости колес от энкодеров обратно.
6. `mobile_base_hardware` публикует состояния колес в `ros2_control`.
7. `mecanum_drive_controller` считает одометрию и публикует `/mecanum_drive_controller/odometry`.

Поток локализации:

1. `mini_lidar` публикует облако точек.
2. `bluespace_ai_xsens_mti_driver` публикует IMU.
3. `LIO-SAM` берет LiDAR + IMU + одометрию базы и строит карту/траекторию.

## TF и модель

Базовые фреймы:

- `base_footprint`
- `base_link`
- `front_left_wheel_link`
- `front_right_wheel_link`
- `rear_left_wheel_link`
- `rear_right_wheel_link`

Сенсорная башня:

- `control_box_link`
- `camera_box_link`
- `lidar_link`
- `imu_link`
- `velodyne`

Главный URDF:

- [`mobile_platform.urdf.xacro`](/home/dood/miniplat_ws/src/mobile_platform_description/urdf/mobile_platform.urdf.xacro)

Параметры колес в текущей модели:

- радиус колеса: `0.095 м`
- ширина колеса: `0.045 м`
- база по длине: `0.260 м`
- база по ширине: `0.308 м`

## Актуальные калибровки

Текущее рабочее состояние:

- `feedback_scale = 0.53`
- `command_scale = 2.0`
- `tx_rate_hz = 20.0`
- `kinematics.wheels_radius = 0.095`
- `kinematics.sum_of_robot_center_projection_on_X_Y_axis = 0.292`

Файлы:

- [`mobile_platform.ros2_control.xacro`](/home/dood/miniplat_ws/src/mobile_platform_description/config/mobile_platform.ros2_control.xacro)
- [`controllers.yaml`](/home/dood/miniplat_ws/src/mobile_platform_description/config/controllers.yaml)

## Сборка

Полная сборка рабочего стека:

```bash
cd /home/dood/miniplat_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to mobile_platform_bringup
source install/setup.bash
```

Если менялись только основные пакеты базы:

```bash
cd /home/dood/miniplat_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select mobile_platform_description mobile_base_hardware mobile_platform_bringup
source install/setup.bash
```

## Просмотр модели

Проверка URDF в RViz:

```bash
cd /home/dood/miniplat_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch mobile_platform_description view_robot.launch.py use_rviz:=true
```

Если нужен `joint_state_publisher_gui`:

```bash
ros2 launch mobile_platform_description view_robot.launch.py use_rviz:=true use_joint_gui:=true
```

## Запуск реальной платформы

### 1. Базовая система управления

```bash
cd /home/dood/miniplat_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch mobile_platform_bringup bringup.launch.py
```

Что поднимается:

- `robot_state_publisher`
- `ros2_control_node`
- `joint_state_broadcaster`
- `mecanum_drive_controller`

### 2. Управление с джойстика

В отдельном терминале:

```bash
cd /home/dood/miniplat_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch mobile_platform_bringup teleop.launch.py joy_dev:=/dev/input/js0
```

Если джойстик на другом устройстве:

```bash
ros2 launch mobile_platform_bringup teleop.launch.py joy_dev:=/dev/input/js1
```

Текущая раскладка `teleop_twist_joy`:

- вперед/назад: крестовина `axis_linear.x = 7`
- влево/вправо: крестовина `axis_linear.y = 6`
- поворот `yaw`: отключен (`scale_angular.yaw = 0.0`)

Файл:

- [`teleop_twist_joy.yaml`](/home/dood/miniplat_ws/src/mobile_platform_bringup/config/teleop_twist_joy.yaml)

### 3. Полный стек с LiDAR, IMU и LIO-SAM

```bash
cd /home/dood/miniplat_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch mobile_platform_bringup full_stack.launch.py use_teleop:=true joy_dev:=/dev/input/js0
```

Запускается:

- базовый bringup
- teleop по джойстику
- `mini_lidar`
- `bluespace_ai_xsens_mti_driver`
- `LIO-SAM`
- RViz для `LIO-SAM`

### 4. Навигация

```bash
cd /home/$USER/miniplat_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch mobile_platform_navigation navigation_nav2.launch.py
```
Основной файл конфигурации - `navigation_mppi.yaml`  
Основные критерии для планирования пути находятся в блоке `controller_server`. Для изменения радиуса препятствий в карте стоимости используются параметры `inflation_radius` и `cost_scaling_factor` в блоке `inflation_layer`, который существует отдельно для глобальной и локальной карт.  
Дополнительным уровнем безопасности является `collision_monitor`, его необходимо полностью настраивать.

## Полезные топики

- `/mecanum_drive_controller/reference`  
  входная команда движения `TwistStamped`

- `/mecanum_drive_controller/odometry`  
  одометрия платформы

- `/joint_states`  
  состояния колес

- `/robot_description`  
  URDF модели

## Тестовые скрипты

Все скрипты лежат в:

- `/home/dood/miniplat_ws/src/mobile_platform_bringup/scripts`

### Монитор одометрии

```bash
ros2 run mobile_platform_bringup odom_distance_monitor.py --new-lines --rate 2
```

Показывает:

- полный путь `odom distance`
- смещение вперед `forward`
- боковой увод `lateral`
- угол `yaw`

### Проезд вперед на фиксированное время

```bash
ros2 run mobile_platform_bringup drive_forward_simple.py --speed 0.18 --duration 3.0
```

### Поворот на месте

```bash
ros2 run mobile_platform_bringup rotate_simple.py --speed 0.5 --duration 3.14 --direction left
```

### Калибровочный тест вперед

```bash
ros2 run mobile_platform_bringup drive_forward_50cm.py --speed 0.18 --duration 3.0
```

### Калибровочный тест бокового смещения

```bash
ros2 run mobile_platform_bringup drive_lateral_50cm.py --speed 0.12 --duration 3.0 --direction left
```

### Калибровочный тест поворота

```bash
ros2 run mobile_platform_bringup turn_90deg.py --angular-speed 0.6 --duration 2.6
```

### Ручная подача команды на каждое колесо

Сначала поднять режим прямого управления колесами:

```bash
ros2 launch mobile_platform_bringup wheel_debug.launch.py
```

Потом из другого терминала:

```bash
ros2 run mobile_platform_bringup wheel_command_debug.py --fl 20 --fr 0 --rl 0 --rr 0
```

Параметры:

- `--fl` `front_left`
- `--fr` `front_right`
- `--rl` `rear_left`
- `--rr` `rear_right`

Это основной инструмент для проверки соответствия физического колеса и логического joint.

## Порядок колес и диагностика

Лог в `mobile_base_hardware` печатает RPM в порядке:

- `FL`
- `RL`
- `FR`
- `RR`

Это порядок пакета нижнего уровня, а не порядок joint-ов в `ros2_control`.

Логический порядок в `ros2_control` и в URDF:

- `front_left_wheel_joint`
- `front_right_wheel_joint`
- `rear_left_wheel_joint`
- `rear_right_wheel_joint`

Если возникает сомнение в маппинге, не надо гадать по кинематике. Надо запускать `wheel_debug.launch.py` и по одному проверять каждое колесо.

## Полезные проверки

Список топиков:

```bash
ros2 topic list
```

Состояние контроллеров:

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

Проверка подписчиков на команду движения:

```bash
ros2 topic info /mecanum_drive_controller/reference -v
```

Просмотр одометрии:

```bash
ros2 topic echo /mecanum_drive_controller/odometry
```

## Что уже откалибровано

На текущем состоянии:

- линейная одометрия вперед близка к реальной
- управление по колесам согласовано
- поворот на месте работает
- угловая одометрия откалибрована в первом приближении, но может требовать еще 1-2 мелких итерации под конкретное покрытие пола

## Ограничения текущей реализации

- прямая обратная связь со STM32 сейчас использует только скорости колес от энкодеров
- абсолютных энкодерных тиков в ROS не передается
- точность угловой одометрии чувствительна к покрытию, проскальзыванию и прижиму mecanum-колес
- `pwm_teleop` не является частью основной ROS 2 архитектуры, это отдельный старый путь управления

## Ключевые файлы

- [`bringup.launch.py`](/home/dood/miniplat_ws/src/mobile_platform_bringup/launch/bringup.launch.py)
- [`full_stack.launch.py`](/home/dood/miniplat_ws/src/mobile_platform_bringup/launch/full_stack.launch.py)
- [`teleop.launch.py`](/home/dood/miniplat_ws/src/mobile_platform_bringup/launch/teleop.launch.py)
- [`view_robot.launch.py`](/home/dood/miniplat_ws/src/mobile_platform_description/launch/view_robot.launch.py)
- [`mobile_platform.urdf.xacro`](/home/dood/miniplat_ws/src/mobile_platform_description/urdf/mobile_platform.urdf.xacro)
- [`mobile_platform.ros2_control.xacro`](/home/dood/miniplat_ws/src/mobile_platform_description/config/mobile_platform.ros2_control.xacro)
- [`controllers.yaml`](/home/dood/miniplat_ws/src/mobile_platform_description/config/controllers.yaml)
- [`mobile_base_system.cpp`](/home/dood/miniplat_ws/src/mobile_base_hardware/src/mobile_base_system.cpp)
