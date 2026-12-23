"""Start the delivery system: delivery_manager + astar_planner + go_to_goal."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='restaurant_navigation', executable='delivery_manager', output='screen'),
        Node(package='restaurant_navigation', executable='astar_planner', output='screen'),
        Node(package='restaurant_navigation', executable='go_to_goal', output='screen'),
    ])
