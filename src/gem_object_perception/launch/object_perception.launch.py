from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file = LaunchConfiguration('config_file')
    enable_traffic_signs = LaunchConfiguration('enable_traffic_signs')
    enable_pedestrians = LaunchConfiguration('enable_pedestrians')
    camera_topic = LaunchConfiguration('camera_topic')
    depth_topic = LaunchConfiguration('depth_topic')
    traffic_sign_model_path = LaunchConfiguration('traffic_sign_model_path')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('gem_object_perception'),
                'config',
                'object_perception.yaml',
            ]),
            description='Object perception parameter file.',
        ),
        DeclareLaunchArgument(
            'enable_traffic_signs',
            default_value='true',
            description='Start the traffic sign detector node.',
        ),
        DeclareLaunchArgument(
            'enable_pedestrians',
            default_value='true',
            description='Start the pedestrian detector node.',
        ),
        DeclareLaunchArgument(
            'camera_topic',
            default_value='/zed/zed_node/rgb_raw/image_raw_color',
            description='Camera image topic used by both detector nodes.',
        ),
        DeclareLaunchArgument(
            'depth_topic',
            default_value='/zed/zed_node/depth/depth_registered',
            description='Registered depth topic used for traffic-sign distance estimates.',
        ),
        DeclareLaunchArgument(
            'traffic_sign_model_path',
            default_value='',
            description='Local Ultralytics YOLO .pt model path for traffic sign detection.',
        ),
        LogInfo(msg='Starting gem_object_perception only. No PACMod control topics are published.'),
        Node(
            condition=IfCondition(enable_traffic_signs),
            package='gem_object_perception',
            executable='traffic_sign_detector',
            name='traffic_sign_detector',
            output='screen',
            parameters=[
                config_file,
                {
                    'camera_topic': camera_topic,
                    'depth_topic': depth_topic,
                    'model_path': traffic_sign_model_path,
                },
            ],
        ),
        Node(
            condition=IfCondition(enable_pedestrians),
            package='gem_object_perception',
            executable='pedestrian_detector',
            name='pedestrian_detector',
            output='screen',
            parameters=[config_file, {'camera_topic': camera_topic}],
        ),
    ])
