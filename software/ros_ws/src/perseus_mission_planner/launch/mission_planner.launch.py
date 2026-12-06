"""Launch the Perseus Lite Recon Mission Planner node (standalone)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Launch mission_planner_node alongside an active SLAM + Nav2 stack."""
    params_file = LaunchConfiguration('params_file')
    web_port = LaunchConfiguration('web_port')
    ollama_model = LaunchConfiguration('ollama_model')
    enable_camera = LaunchConfiguration('enable_camera')
    camera_topic = LaunchConfiguration('camera_topic')
    use_sim_time = LaunchConfiguration('use_sim_time')

    default_params = PathJoinSubstitution(
        [FindPackageShare('perseus_mission_planner'), 'config', 'mission_planner.yaml']
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'params_file',
                default_value=default_params,
                description='Path to mission_planner.yaml parameter file',
            ),
            DeclareLaunchArgument(
                'web_port',
                default_value='8086',
                description='HTTP port for the interactive Mission Planner Web UI',
            ),
            DeclareLaunchArgument(
                'ollama_model',
                default_value='qwen3.5:4b',
                description='Local Ollama model for US military AAR generation',
            ),
            DeclareLaunchArgument(
                'enable_camera',
                default_value='True',
                description='Enable live camera + YOLO / human ISR capture',
            ),
            DeclareLaunchArgument(
                'camera_topic',
                default_value='',
                description='Optional ROS sensor_msgs/Image topic (empty = Logitech C920 V4L2)',
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='False',
                description='Use simulation clock if True',
            ),
            Node(
                package='perseus_mission_planner',
                executable='mission_planner_node',
                name='mission_planner_node',
                output='screen',
                parameters=[
                    params_file,
                    {
                        'web_port': web_port,
                        'ollama_model': ollama_model,
                        'enable_camera': enable_camera,
                        'camera_topic': camera_topic,
                        'use_sim_time': use_sim_time,
                    },
                ],
            ),
        ]
    )
