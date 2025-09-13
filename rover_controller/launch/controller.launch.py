import os

# Core launch functionalities
from launch import LaunchDescription

# For launching ROS 2 nodes
from launch_ros.actions import Node


def generate_launch_description():

    # Name of the package containing the rover controller nodes
    package_name = 'rover_controller'

    # Rover controller node
    rover_controller_node = Node(
        package=package_name,
        executable='rover_controller_node',
        name='rover_controller_node',
        output='screen'
    )

    # Commander writer node
    commander_writer = Node(
        package=package_name,
        executable='CommanderWriter',
        name='CommanderWriter',
        output='screen'
    )

    # Serial manager node
    serial_manager = Node(
        package=package_name,
        executable='serial_manager_node',
        name='serial_manager',
        output='screen'
    )

    # Commander reader node
    commander_reader = Node(
        package=package_name,
        executable='commander_reader_node',
        name='commander_reader',
        output='screen'
    )

    odom_publisher = Node(
        package=package_name,
        executable='encoder_to_odom_node',
        name='encoder_to_odom_node',
        output='screen'
    )


    # Combine and return all launch elements
    return LaunchDescription([
        rover_controller_node,
        commander_writer,
        serial_manager,
        commander_reader,
        odom_publisher
    ])