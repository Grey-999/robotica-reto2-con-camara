"""
rc1_manzana.launch.py  -  RC-1 "La Manzana del Tambo"

Lanza en orden:
  1. bringup.launch.py   -> driver Yahboom: /odom + /cmd_vel + /tf
  2. square_driver_azul  -> recorrido 3 vueltas al cuadrado azul (delay 5 s)

Uso:
    ros2 launch capytown_esan rc1_manzana.launch.py
    ros2 launch capytown_esan rc1_manzana.launch.py vueltas:=1

Cuando termine el recorrido, analiza el bag con:
    python3 ~/ros2_ws/src/capytown_esan/capytown_esan/error_odom.py ~/rc1_bags/<nombre_bag>
"""

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
    DeclareLaunchArgument,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    arg_vueltas = DeclareLaunchArgument(
        'vueltas',
        default_value='3',
        description='Numero de vueltas al cuadrado (RC-1 requiere 3)'
    )

    # 1. Bringup del Yahboom
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('capytown_esan'),
                'launch',
                'bringup.launch.py'
            ])
        ])
    )

    # 2. Nodo del cuadrado con delay de 5 s para que /odom este estable
    nodo_cuadrado = Node(
        package='capytown_esan',
        executable='square_driver_azul',
        name='square_driver_azul',
        output='screen',
        emulate_tty=True,
    )

    cuadrado_con_delay = TimerAction(
        period=5.0,
        actions=[nodo_cuadrado]
    )

    return LaunchDescription([
        arg_vueltas,
        bringup,
        cuadrado_con_delay,
    ])
