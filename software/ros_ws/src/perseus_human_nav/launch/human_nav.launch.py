from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch Perseus Lite human hand-signal control and safe nearest-human follower."""
    config_file = PathJoinSubstitution(
        [FindPackageShare('perseus_human_nav'), 'config', 'human_nav.yaml']
    )

    arguments = [
        DeclareLaunchArgument(
            'mode',
            default_value='hybrid',
            choices=['hand_control', 'follow', 'hybrid'],
            description='Control mode: hand_control, follow, or hybrid (hand + RALLY/FILE to follow)',
        ),
        DeclareLaunchArgument(
            'enable_cmd_vel',
            default_value='False',
            description='Publish TwistStamped to /human_vel (False = safe dry-run for testing)',
        ),
        DeclareLaunchArgument(
            'require_precursor',
            default_value='True',
            description='Require point-at-camera precursor arming before accepting commands',
        ),
        DeclareLaunchArgument(
            'camera_device',
            default_value='auto',
            description='Camera device path/index (auto detects Logitech C920)',
        ),
        DeclareLaunchArgument(
            'image_topic',
            default_value='',
            description='Optional ROS sensor_msgs/Image topic instead of opening V4L2 directly',
        ),
        DeclareLaunchArgument(
            'show_window',
            default_value='False',
            description='Show local OpenCV debug window (also publishes /human_nav/annotated_image)',
        ),
        DeclareLaunchArgument(
            'web_stream_enabled',
            default_value='True',
            description='Serve live annotated MJPEG stream + telemetry web UI for headless viewing',
        ),
        DeclareLaunchArgument(
            'web_stream_port',
            default_value='8085',
            description='HTTP port for the headless live web viewer',
        ),
        DeclareLaunchArgument(
            'require_lidar',
            default_value='False',
            description='Block forward motion if /scan_filtered is missing or stale',
        ),
        DeclareLaunchArgument(
            'terrain_model_dir',
            default_value='',
            description='Optional CaT/CaSSeD exported model directory for terrain segmentation',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='False',
            description='Use simulation clock if True',
        ),
    ]

    node = Node(
        package='perseus_human_nav',
        executable='human_nav_node',
        name='human_nav_node',
        output='screen',
        parameters=[
            config_file,
            {
                'mode': LaunchConfiguration('mode'),
                'enable_cmd_vel': ParameterValue(
                    LaunchConfiguration('enable_cmd_vel'), value_type=bool
                ),
                'require_precursor': ParameterValue(
                    LaunchConfiguration('require_precursor'), value_type=bool
                ),
                'camera_device': LaunchConfiguration('camera_device'),
                'image_topic': LaunchConfiguration('image_topic'),
                'show_window': ParameterValue(
                    LaunchConfiguration('show_window'), value_type=bool
                ),
                'web_stream_enabled': ParameterValue(
                    LaunchConfiguration('web_stream_enabled'), value_type=bool
                ),
                'web_stream_port': ParameterValue(
                    LaunchConfiguration('web_stream_port'), value_type=int
                ),
                'require_lidar': ParameterValue(
                    LaunchConfiguration('require_lidar'), value_type=bool
                ),
                'terrain_model_dir': LaunchConfiguration('terrain_model_dir'),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
            },
        ],
    )

    return LaunchDescription(arguments + [node])
