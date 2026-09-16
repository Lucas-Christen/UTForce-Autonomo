"""Modo RViz-only (sem Gazebo): robot_state_publisher + simulador cinematico + RViz2.

Util para validar URDF, TF e geometria Ackermann com teleop_twist_keyboard.
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = get_package_share_directory('formula_description')
    xacro_file = os.path.join(desc_share, 'urdf', 'formula.urdf.xacro')
    rviz_config_file = os.path.join(desc_share, 'rviz', 'formula.rviz')

    robot_desc = xacro.process_file(xacro_file).toxml()

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc}],
    )

    kinematic_sim_node = Node(
        package='formula_gazebo',
        executable='kinematic_car_sim',
        name='kinematic_car_sim',
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
    )

    return LaunchDescription([robot_state_publisher_node, kinematic_sim_node, rviz_node])
