"""
lane_following.launch.py  —  RC-2 "Las 3 Vueltas del Jirón"  (CapyTown / ESAN 2026-I)

Lanza en orden:
  1. [opcional] bringup del Yahboom Pi5 — del paquete yahboomcar_bringup
  2. lane_detector   — visión: IPM + HSV + /lane_error
  3. lane_controller — PID:   /lane_error → /cmd_vel   (con delay de 3 s)

USO RECOMENDADO (bringup en terminal separada):
  # Terminal 1:
  ros2 launch yahboomcar_bringup yahboomcar_bringup_launch.py
  # Terminal 2:
  ros2 launch capytown_esan lane_following.launch.py

Con bringup integrado (solo si el paquete yahboomcar_bringup está instalado):
  ros2 launch capytown_esan lane_following.launch.py with_bringup:=true

Grabar bag:
  ros2 launch capytown_esan lane_following.launch.py record_bag:=true

Parámetros:
  with_bringup   — bool (default: false) lanzar el bringup del Yahboom
  record_bag     — bool (default: false) grabar /lane_error, /cmd_vel, /odom
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    pkg = get_package_share_directory('capytown_esan_pkg')

    # ---- Rutas a los YAML de configuración ----
    hsv_yaml = os.path.join(pkg, 'config', 'hsv_params.yaml')
    pid_yaml  = os.path.join(pkg, 'config', 'pid_params.yaml')

    # ---- Argumentos del launch ----
    # DEFAULT: false — el bringup del Yahboom se lanza en terminal separada:
    #   ros2 launch yahboomcar_bringup yahboomcar_bringup_launch.py
    arg_bringup = DeclareLaunchArgument(
        'with_bringup', default_value='false',
        description='Lanzar el bringup del Yahboom (yahboomcar_bringup). '
                    'Recomendado: lanzarlo en terminal separada y usar false aquí.')

    arg_bag = DeclareLaunchArgument(
        'record_bag', default_value='false',
        description='Grabar ros2 bag con /lane_error, /cmd_vel y /odom')

    # ---- 1. Bringup del Yahboom (condicional) ----
    # NOTA: el bringup real está en el paquete yahboomcar_bringup (del fabricante),
    # NO en capytown_esan. Si with_bringup:=true asegúrate de que ese paquete
    # esté compilado: colcon build --packages-select yahboomcar_bringup
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('yahboomcar_bringup'),
                'launch',
                'yahboomcar_bringup_launch.py',
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('with_bringup')),
    )

    # ---- 2. lane_detector ----
    # publish_debug se controla desde hsv_params.yaml (publish_debug: true/false).
    # No se sobreescribe aquí para evitar problemas de conversión string→bool
    # en el parameter server de ROS2 Humble.
    node_detector = Node(
        package='capytown_esan_pkg',
        executable='lane_detector',
        name='lane_detector',
        output='screen',
        emulate_tty=True,
        parameters=[hsv_yaml],
    )

    # ---- 3. lane_controller (delay 3 s para que el detector ya publique) ----
    node_controller = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='capytown_esan_pkg',
                executable='lane_controller',
                name='lane_controller',
                output='screen',
                emulate_tty=True,
                parameters=[pid_yaml],
            )
        ]
    )

    # ---- 4. Grabación de bag (condicional) ----
    # ros2 bag record crea el directorio automáticamente.
    # El sufijo del directorio evita sobreescribir bags anteriores.
    bag_cmd = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '-o', '/home/pi/rc2_bags/rc2_bag',
            '/lane_error',
            '/cmd_vel',
            '/odom',
            '/lane/debug_image',
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('record_bag')),
    )

    return LaunchDescription([
        arg_bringup,
        arg_bag,
        bringup,
        node_detector,
        node_controller,
        bag_cmd,
    ])
