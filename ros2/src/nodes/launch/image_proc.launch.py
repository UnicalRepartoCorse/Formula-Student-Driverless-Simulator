import os
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    static_tf_map_to_car = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_map_to_car',
        parameters=[{'use_sim_time': True}],
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'fsds/map',
            '--child-frame-id', 'fsds/FSCar'
        ]
    )

    visual = Node(
        package='nodes',
        executable='visual',
        name='cones_visualization',
        output='screen'
    )

    # 1. INCLUDE FSDS ROS BRIDGE LAUNCH FILE
    fsds_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('fsds_ros2_bridge'),
                'launch',
                'fsds_ros2_bridge.launch.py' # Uses the official FSDS bridge file
            )
        )
    )

    # 2. C++ COMPONENT CONTAINER (Stereo Rectification Nodes)
    rectifier_container = ComposableNodeContainer(
        name='stereo_rectify_container',
        namespace='fsds',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='image_proc',
                plugin='image_proc::RectifyNode',
                name='rectify_left',
                namespace='fsds/left',
                parameters=[{'use_sim_time': True}],
                remappings=[
                    ('image', 'image_color'),
                    ('camera_info', 'camera_info')
                ],
                extra_arguments=[{'use_intra_process_comms': False}]
            ),
            ComposableNode(
                package='image_proc',
                plugin='image_proc::RectifyNode',
                name='rectify_right',
                namespace='fsds/right',
                parameters=[{'use_sim_time': True}],
                remappings=[
                    ('image', 'image_color'),
                    ('camera_info', 'camera_info')
                ],
                extra_arguments=[{'use_intra_process_comms': False}]
            ),
        ],
        output='screen'
    )

    VENV_SITE_PACKAGES = '/home/lenovo/Formula-Student-Driverless-Simulator/.venv/lib/python3.12/site-packages'
    ROS_LIB_DIR = '/opt/ros/jazzy/lib'
    
    disp_node = Node(
        package='nodes',
        executable='image_stereo',
        env={'PYTHONPATH': f"{VENV_SITE_PACKAGES}:{os.environ.get('PYTHONPATH', '')}",
             'LD_LIBRARY_PATH': f"{ROS_LIB_DIR}:{os.environ.get('LD_LIBRARY_PATH', '')}",
             'HOME': os.path.expanduser('~'),
             'ROS_LOG_DIR': os.path.expanduser('~/.ros/log'),
            },
        name='stereo_processing',
        output='screen'
    )
    
    db_node = Node(
        package='nodes',
        executable='database',
        name='database_node',
        output='screen'
    )

    return LaunchDescription([fsds_bridge_launch, static_tf_map_to_car, visual, rectifier_container, db_node, disp_node])
