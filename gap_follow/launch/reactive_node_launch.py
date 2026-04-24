from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_name = 'gap_follow'

    wall_follow_node = Node(
        package=package_name,
        executable='wall_follow_node',
        name='wall_follow_node',
        output='screen',
    )

    follow_gap_node = Node(
        package=package_name,
        executable='follow_gap_node',
        name='follow_gap_node',
        parameters=[
            {'bubble_radius': 5.0},
        ],
        output='screen',
    )

    reactive_node = Node(
        package=package_name,
        executable='reactive_node',
        name='reactive_node',
        output='screen',
    )

    disparity_extender_node = Node(
        package=package_name,
        executable='disparity_extender_node',
        name='disparity_extender_node',
        output='screen',
    )



    return LaunchDescription([
        wall_follow_node,
        follow_gap_node,
        reactive_node, 
        disparity_extender_node,
    ])