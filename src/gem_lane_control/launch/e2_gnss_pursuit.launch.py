from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file = LaunchConfiguration('config_file')
    waypoint_file = LaunchConfiguration('waypoint_file')
    desired_speed_mps = LaunchConfiguration('desired_speed_mps')
    max_accel = LaunchConfiguration('max_accel')
    min_accel = LaunchConfiguration('min_accel')
    lane_config_file = LaunchConfiguration('lane_config_file')
    enable_bev_lane_viz = LaunchConfiguration('enable_bev_lane_viz')
    enable_stop_signs = LaunchConfiguration('enable_stop_signs')
    stop_sign_camera_topic = LaunchConfiguration('stop_sign_camera_topic')
    stop_sign_depth_topic = LaunchConfiguration('stop_sign_depth_topic')
    start_rviz = LaunchConfiguration('start_rviz')
    rviz_config_file = LaunchConfiguration('rviz_config_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('gem_lane_control'),
                'config',
                'e2_gnss_pursuit.yaml',
            ]),
        ),
        DeclareLaunchArgument(
            'waypoint_file',
            default_value='/home/gem/molten-core-ws/track_e2.csv',
            description='Absolute path to (lon, lat, heading) CSV waypoint file.',
        ),
        DeclareLaunchArgument(
            'desired_speed_mps',
            default_value='1.5',
            description='Target speed for PACMod longitudinal control.',
        ),
        DeclareLaunchArgument(
            'max_accel',
            default_value='0.8',
            description='Maximum PACMod accel command.',
        ),
        DeclareLaunchArgument(
            'min_accel',
            default_value='0.55',
            description='Minimum nonzero accel command below the startup speed threshold.',
        ),
        DeclareLaunchArgument(
            'lane_config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('gem_lane_control'),
                'config',
                'e2_lane_following.yaml',
            ]),
            description='Lane perception config used for BEV debug visualization.',
        ),
        DeclareLaunchArgument(
            'enable_bev_lane_viz',
            default_value='true',
            description='Run camera lane perception only for BEV/debug topics.',
        ),
        DeclareLaunchArgument(
            'enable_stop_signs',
            default_value='true',
            description='Run traffic sign detector and stop within 5 m of stop signs.',
        ),
        DeclareLaunchArgument(
            'stop_sign_camera_topic',
            default_value='/zed/zed_node/rgb/image_rect_color',
            description='Front RGB image topic for stop-sign detection.',
        ),
        DeclareLaunchArgument(
            'stop_sign_depth_topic',
            default_value='/zed/zed_node/depth/depth_registered',
            description='Registered depth topic aligned to the stop-sign RGB image.',
        ),
        DeclareLaunchArgument(
            'start_rviz',
            default_value='true',
            description='Start RViz with lane BEV and stop-sign debug displays.',
        ),
        DeclareLaunchArgument(
            'rviz_config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('gem_lane_control'),
                'rviz',
                'e2_gnss_pursuit_debug.rviz',
            ]),
        ),
        LogInfo(msg='Starting GNSS Pure Pursuit. Do not run dbw_joystick or lane_following at the same time.'),
        Node(
            package='gem_lane_control',
            executable='gnss_pure_pursuit',
            name='gnss_pure_pursuit',
            output='screen',
            parameters=[config_file, {'waypoint_file': waypoint_file}],
        ),
        Node(
            package='gem_lane_control',
            executable='pacmod_lane_controller',
            name='pacmod_lane_controller',
            output='screen',
            parameters=[
                config_file,
                {
                    'desired_speed_mps': ParameterValue(desired_speed_mps, value_type=float),
                    'max_accel': ParameterValue(max_accel, value_type=float),
                    'min_accel': ParameterValue(min_accel, value_type=float),
                },
            ],
        ),
        Node(
            package='gem_lane_control',
            executable='lane_perception',
            name='lane_perception_bev_viz',
            output='screen',
            condition=IfCondition(enable_bev_lane_viz),
            parameters=[
                lane_config_file,
                {
                    'lane_heading_topic': '/gem_lane_control/camera_lane_heading',
                    'lane_valid_topic': '/gem_lane_control/camera_lane_valid',
                    'bev_image_topic': '/gem_lane_control/bev_image',
                    'show_debug_window': False,
                },
            ],
        ),
        Node(
            package='gem_object_perception',
            executable='traffic_sign_detector',
            name='traffic_sign_detector',
            output='screen',
            condition=IfCondition(enable_stop_signs),
            parameters=[{
                'camera_topic': stop_sign_camera_topic,
                'depth_topic': stop_sign_depth_topic,
                'detection_status_topic': '/gem_object_perception/traffic_signs/detected',
                'stop_detected_topic': '/gem_object_perception/traffic_signs/stop_detected',
                'stop_distance_topic': '/gem_object_perception/traffic_signs/stop_distance_m',
                'annotated_image_topic': '/gem_object_perception/traffic_signs/annotated_image',
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_gnss_pursuit_debug',
            output='screen',
            condition=IfCondition(start_rviz),
            arguments=['-d', rviz_config_file],
        ),
    ])
