import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim_share = get_package_share_directory('rover_simulation')
    nav_share = get_package_share_directory('rover_navigation')

    default_world = os.path.join(sim_share, 'worlds', 'planetary_terrain.sdf')
    default_rviz = os.path.join(nav_share, 'config', 'nav.rviz')
    slope_params = os.path.join(nav_share, 'config', 'nav2_params.yaml')
    baseline_params = os.path.join(nav_share, 'config', 'nav2_params_baseline.yaml')

    use_slope_layer = LaunchConfiguration('use_slope_layer')
    world = LaunchConfiguration('world')
    rviz_config = LaunchConfiguration('rviz_config')

    declare_use_slope_layer = DeclareLaunchArgument(
        'use_slope_layer',
        default_value='true',
        description='Use custom C++ SlopeLayer (true) or baseline ObstacleLayer (false)',
    )
    declare_world = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='Full path to the Gazebo SDF world file',
    )
    declare_rviz = DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz,
        description='Full path to the RViz2 config file',
    )

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': world,
            'rviz_config': rviz_config,
        }.items(),
    )

    ekf_launch = TimerAction(
        period=3.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'ekf.launch.py')),
            ),
        ],
    )

    nav_slope_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'navigation.launch.py')),
        launch_arguments={'params_file': slope_params}.items(),
        condition=IfCondition(use_slope_layer),
    )

    nav_baseline_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'navigation.launch.py')),
        launch_arguments={'params_file': baseline_params}.items(),
        condition=UnlessCondition(use_slope_layer),
    )

    nav_launch = TimerAction(
        period=6.0,
        actions=[nav_slope_launch, nav_baseline_launch],
    )

    return LaunchDescription([
        declare_use_slope_layer,
        declare_world,
        declare_rviz,
        sim_launch,
        ekf_launch,
        nav_launch,
    ])