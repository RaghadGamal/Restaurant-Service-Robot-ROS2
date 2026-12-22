"""
Start the restaurant simulation: Gazebo, the waiter robot and the ROS <-> Gazebo bridge.

Usage:
    ros2 launch restaurant_gazebo restaurant_sim.launch.py             # with the Gazebo window
    ros2 launch restaurant_gazebo restaurant_sim.launch.py gui:=false  # no window
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gazebo_pkg = get_package_share_directory('restaurant_gazebo')
    description_pkg = get_package_share_directory('waiter_robot_description')
    ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(gazebo_pkg, 'worlds', 'restaurant.sdf')
    bridge_config = os.path.join(gazebo_pkg, 'config', 'ros_gz_bridge.yaml')
    robot_xacro = os.path.join(description_pkg, 'urdf', 'waiter_robot.urdf.xacro')

    gui = LaunchConfiguration('gui')

    # The robot model: xacro turns the .xacro files into one URDF text.
    robot_description = ParameterValue(Command(['xacro ', robot_xacro]), value_type=str)

    # Gazebo. '-r' starts the simulation running.
    # With gui:=false only the server runs ('-s'), rendering off-screen for the lidar.
    gz_flags = PythonExpression(
        ["'-r ' if '", gui, "' == 'true' else '-r -s --headless-rendering '"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [gz_flags, world_file]}.items(),
    )

    # Publishes /robot_description and the TF of every robot link.
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    # Puts the robot into Gazebo at the home pad (0, 0), 10 cm above the floor.
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'waiter_robot', '-z', '0.1'],
        output='screen',
    )

    # Connects Gazebo topics to ROS topics (list in config/ros_gz_bridge.yaml).
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the Gazebo window (true/false)'),
        gazebo,
        robot_state_publisher,
        spawn_robot,
        bridge,
    ])
