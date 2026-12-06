"""All-in-one launch: Perseus Lite bringup + SLAM + Nav2 + Recon Mission Planner."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Launch full hardware/mock SLAM + Nav2 stack plus the Mission Planner Web UI."""
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    use_sim_time = LaunchConfiguration('use_sim_time')
    web_port = LaunchConfiguration('web_port')
    ollama_model = LaunchConfiguration('ollama_model')
    enable_camera = LaunchConfiguration('enable_camera')

    slam_and_nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare('perseus_lite'),
                        'launch',
                        'perseus_lite_slam_and_nav2.launch.py',
                    ]
                )
            ]
        ),
        launch_arguments={
            'use_mock_hardware': use_mock_hardware,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare('perseus_mission_planner'),
                        'launch',
                        'mission_planner.launch.py',
                    ]
                )
            ]
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'web_port': web_port,
            'ollama_model': ollama_model,
            'enable_camera': enable_camera,
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument('use_mock_hardware', default_value='False'),
            DeclareLaunchArgument('use_sim_time', default_value='False'),
            DeclareLaunchArgument('web_port', default_value='8086'),
            DeclareLaunchArgument('ollama_model', default_value='qwen3.5:4b'),
            DeclareLaunchArgument('enable_camera', default_value='True'),
            slam_and_nav2,
            planner,
        ]
    )
