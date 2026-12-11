import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory('rover_description')
    sim_share = get_package_share_directory('rover_simulation')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    default_world = os.path.join(sim_share, 'worlds', 'flat_test.sdf')
    default_rviz = os.path.join(sim_share, 'config', 'sim.rviz')
    xacro_file = os.path.join(desc_share, 'urdf', 'rover.urdf.xacro')
    bridge_config = os.path.join(sim_share, 'config', 'ros_gz_bridge.yaml')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='Full path to the Gazebo SDF world file',
    )

    rviz_config = LaunchConfiguration('rviz_config')
    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz,
        description='Full path to the RViz2 config file',
    )

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str,
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r ', LaunchConfiguration('world')],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    spawn_rover = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', 'planetary_rover',
            '-topic', '/robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.05',
        ],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config}],
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        world_arg,
        declare_rviz_config,
        gazebo,
        robot_state_publisher,
        spawn_rover,
        bridge,
        rviz2,
    ])