"""
Trasformazioni TF statiche — sensori rispetto a base_link
Punto di riferimento (base_link): centro del semiasse posteriore a terra.

Include:
  - imu_link  → IMU Bosch MM5.10-R
  - gps_link  → MoTeC GPS-L10
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    # ── IMU — Bosch MM5.10-R ──
    # Posizione: 50 cm avanti, centrata, 315 mm da terra
    imu_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='imu_static_tf',
        arguments=[
            '--x', '0.500',
            '--y', '0.000',
            '--z', '0.315',
            '--yaw',   '0.0',
            '--pitch', '0.0',
            '--roll',  '0.0',
            '--frame-id',       'base_link',
            '--child-frame-id', 'imu_link',
        ],
    )

    # ── GPS — MoTeC GPS-L10 ──
    # Posizione: 136.5 cm avanti, centrata, 655 mm da terra
    gps_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='gps_static_tf',
        arguments=[
            '--x', '1.365',
            '--y', '0.000',
            '--z', '0.655',
            '--yaw',   '0.0',
            '--pitch', '0.0',
            '--roll',  '0.0',
            '--frame-id',       'base_link',
            '--child-frame-id', 'gps_link',
        ],
    )

    return LaunchDescription([imu_tf, gps_tf])
