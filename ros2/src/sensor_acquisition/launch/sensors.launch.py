import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory('sensor_acquisition')
    config_file = os.path.join(pkg_share, 'config', 'sensor_params.yaml')
    dbc_file = os.path.join(pkg_share, 'config', 'CAN3__Sensori.dbc')

    static_tf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'static_tf.launch.py')
        )
    )

    imu_can_node = Node(
        package='sensor_acquisition',
        executable='imu_can',
        name='imu_can_node',
        parameters=[config_file, {'dbc_file': dbc_file}],
        output='screen',
    )

    gps_can_node = Node(
        package='sensor_acquisition',
        executable='gps_can',
        name='gps_can_node',
        parameters=[config_file, {'dbc_file': dbc_file}],
        output='screen',
    )

    wheel_can_node = Node(
        package='sensor_acquisition',
        executable='wheel_can',
        name='wheel_can_node',
        parameters=[config_file, {'dbc_file': dbc_file}],
        output='screen',
    )

    wheel_odometry_node = Node(
        package='sensor_acquisition',
        executable='wheel_odometry',
        name='wheel_odometry',
        parameters=[config_file],
        output='screen',
    )

    return LaunchDescription([
        LogInfo(msg='▶ Avvio sensori in modalità REALE (hardware)'),
        static_tf,
        imu_can_node,
        gps_can_node,
        wheel_can_node,
        wheel_odometry_node,
    ])
