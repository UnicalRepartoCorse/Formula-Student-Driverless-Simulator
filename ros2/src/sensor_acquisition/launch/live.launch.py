"""
Uso:
  ros2 launch sensor_acquisition live.launch.py            # headless (in vettura)
  ros2 launch sensor_acquisition live.launch.py rviz:=true # con RViz (garage/pit)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('sensor_acquisition')

    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='false',
        description='Avvia RViz2 (utile ai box, da lasciare spento in vettura)'
    )

    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'sensors.launch.py')
        )
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'localization.launch.py')
        ),
        launch_arguments={'use_sim_time': 'false'}.items()
    )

    # Scia del GPS grezzo nel frame map, usata da localization_debug.py per
    # confrontare odometry/global col riferimento GPS.
    gps_path_node = Node(
        package='sensor_acquisition',
        executable='gps_path',
        name='gps_path',
        parameters=[{'frame_id': 'map'}],
        output='screen'
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen'
    )

    return LaunchDescription([
        rviz_arg,
        sensors_launch,
        localization_launch,
        gps_path_node,
        rviz_node,
    ])


"""
Checklist prima di ogni sessione in pista:

1. Bring-up CAN (o servizio systemd equivalente):
     sudo ip link set can0 up type can bitrate 1000000

2. Verifica segni IMU (solo se il sensore è stato rimontato/riorientato):
     ros2 topic echo /imu/data --field linear_acceleration
   → da ferma z ≈ +9.81; in curva a sinistra angular_velocity.z > 0 e
     linear_acceleration.y > 0.

3. Registrare SEMPRE un bag per l'analisi offline:
     ros2 bag record /imu/data /gps/fix /wheel_rpm /wheel/odometry \
                     /odometry/local /odometry/global /odometry/gps /tf /tf_static

4. Monitoraggio live senza RViz (da un secondo terminale):
     python3 localization_debug.py live --duration-mode wall --duration 120
"""
