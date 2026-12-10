from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file = LaunchConfiguration('config_file')
    enable_cv_lane_perception = LaunchConfiguration('enable_cv_lane_perception')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('gem_lane_control'),
                'config',
                'e2_lane_following.yaml',
            ]),
            description='E2 lane-following parameter file.',
        ),
        DeclareLaunchArgument(
            'enable_cv_lane_perception',
            default_value='false',
            description='Start the traditional CV lane detector in addition to the CNN lane detector.',
        ),
        LogInfo(msg='Starting gem_lane_control only. Do not run dbw_joystick or pure_pursuit at the same time.'),
        Node(
            package='gem_lane_control',
            executable='lane_perception',
            name='lane_perception',
            output='screen',
            parameters=[config_file],
        ),
        Node(
            package='gem_lane_control',
            executable='cv_lane_perception',
            name='cv_lane_perception',
            output='screen',
            condition=IfCondition(enable_cv_lane_perception),
            parameters=[config_file],
        ),
        Node(
            package='gem_lane_control',
            executable='pacmod_lane_controller',
            name='pacmod_lane_controller',
            output='screen',
            parameters=[config_file],
        ),
    ])
