import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_description = get_package_share_directory('line_follower_description')
    pkg_line_follower = get_package_share_directory('line_follower')

    track_arg = DeclareLaunchArgument(
        'track',
        default_value='oval',
        description='Pilihan lintasan: straight, oval, s_curve, sharp_turn',
    )

    urdf_file = os.path.join(pkg_description, 'urdf', 'line_follower.urdf')
    with open(urdf_file, 'r', encoding='utf-8') as f:
        robot_desc = f.read()

    params_file = os.path.join(pkg_line_follower, 'config', 'controller_params.yaml')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'verbose': 'false'}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
    )

    spawn_track = Node(
        package='line_follower',
        executable='track_generator',
        output='screen',
        parameters=[{
            'track_type': LaunchConfiguration('track'),
            'line_width': 0.07,
        }],
    )

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'line_follower_bot',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.01',
            '-Y', '0.0',
        ],
        output='screen',
    )

    ir_sensor = Node(
        package='line_follower',
        executable='ir_sensor_node',
        output='screen',
        parameters=[{
            'threshold': 50.0,
            'use_sim_time': True,
        }],
    )

    controller = Node(
        package='line_follower',
        executable='controller',
        output='screen',
        parameters=[params_file, {'use_sim_time': True}],
    )

    return LaunchDescription([
        track_arg,
        gazebo,
        robot_state_publisher,
        spawn_track,
        spawn_robot,
        ir_sensor,
        controller,
    ])
