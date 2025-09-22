import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    controller_node = Node(
        name='joint_control_node',
        package='epos_control',
        executable='joint_control',
        output='screen'
    )

    return LaunchDescription([controller_node])