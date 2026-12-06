import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    # =========================
    # PACKAGE
    # =========================

    pkg_gazebo_ros = get_package_share_directory(
        'gazebo_ros'
    )

    pkg_description = get_package_share_directory(
        'line_follower_description'
    )

    # =========================
    # TRACK ARGUMENT
    # =========================

    track_arg = DeclareLaunchArgument(
        'track',
        default_value='challenge',
        description=(
            'Pilihan lintasan: '
            'straight, oval, s_curve, '
            'sharp_turn, challenge'
        ),
    )

    # =========================
    # ROBOT URDF
    # =========================

    urdf_file = os.path.join(
        pkg_description,
        'urdf',
        'line_follower.urdf'
    )

    with open(
        urdf_file,
        'r',
        encoding='utf-8'
    ) as f:

        robot_desc = f.read()

    # =========================
    # GAZEBO
    # =========================

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                pkg_gazebo_ros,
                'launch',
                'gazebo.launch.py'
            )
        ),
        launch_arguments={
            'verbose': 'false'
        }.items(),
    )

    # =========================
    # ROBOT STATE PUBLISHER
    # =========================

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': robot_desc,
                'use_sim_time': True,
            }
        ],
    )

    # =========================
    # TRACK GENERATOR
    # =========================

    spawn_track = Node(
        package='line_follower',
        executable='track_generator',
        output='screen',
        parameters=[
            {
                'track_type': LaunchConfiguration(
                    'track'
                ),
                'line_width': 0.07,
            }
        ],
    )

    # =========================
    # SPAWN ROBOT
    # =========================

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic',
            'robot_description',

            '-entity',
            'line_follower_bot',

            '-x',
            '0.0',

            '-y',
            '0.0',

            '-z',
            '0.02',

            '-Y',
            '0.0',
        ],
        output='screen',
    )

    # =========================
    # IR SENSOR NODE
    # =========================

    ir_sensor_node = Node(
        package='line_follower',
        executable='ir_sensor_node',
        name='ir_sensor_node',
        output='screen',
    )

    # =========================
    # LINE FOLLOWER CONTROLLER
    # =========================

    controller = Node(
        package='line_follower',
        executable='controller',
        name='line_follower_controller',
        output='screen',
    )

    # =========================
    # LAUNCH ALL
    # =========================

    return LaunchDescription(
        [
            track_arg,
            gazebo,
            robot_state_publisher,
            spawn_track,
            spawn_robot,
            ir_sensor_node,
            controller,
        ]
    )
