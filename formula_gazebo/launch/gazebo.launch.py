"""Simulacao completa: Gazebo Harmonic + spawn do carro + ponte ros_gz + TF + RViz2.

O piloto autonomo NAO faz parte deste launch (ver formula_autonomy/launch/pilot.launch.py),
para poder ser reiniciado sem derrubar a simulacao.
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = get_package_share_directory('formula_description')
    gz_share = get_package_share_directory('formula_gazebo')

    xacro_file = os.path.join(desc_share, 'urdf', 'formula.urdf.xacro')
    rviz_config_file = os.path.join(desc_share, 'rviz', 'formula.rviz')
    world_file = os.path.join(gz_share, 'worlds', 'track.sdf')
    bridge_config = os.path.join(gz_share, 'config', 'bridge.yaml')

    robot_desc = xacro.process_file(xacro_file).toxml()

    # Gazebo precisa encontrar package://formula_description/meshes/* -> inclui o pai de share/formula_description
    existing_resource_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_resource_path = f"{os.path.dirname(desc_share)}:{desc_share}:{existing_resource_path}:/opt/ros/jazzy/share"

    set_resource_env = SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=gz_resource_path)

    declare_rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Abrir o RViz 2 com visualizacao de camera, LiDAR e trajetoria')
    declare_headless_arg = DeclareLaunchArgument(
        'headless', default_value='false',
        description='Rodar apenas o servidor do Gazebo com renderizacao headless (sem GUI), util para testes/CI')

    gazebo_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file], output='screen',
        condition=UnlessCondition(LaunchConfiguration('headless')))
    gazebo_headless = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', world_file], output='screen',
        condition=IfCondition(LaunchConfiguration('headless')))

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
    )

    # Spawn na linha de largada (0, 0, 0.28) apontando para +X
    spawn_entity_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'formula_car',
            '-world', 'formula_track',
            '-string', robot_desc,
            '-x', '0.0', '-y', '0.0', '-z', '0.28', '-Y', '0.0',
        ],
        output='screen',
    )

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
        output='screen',
    )

    odom_to_tf_node = Node(
        package='formula_gazebo',
        executable='odom_to_tf',
        name='odom_to_tf_broadcaster',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        declare_rviz_arg,
        declare_headless_arg,
        set_resource_env,
        gazebo_gui,
        gazebo_headless,
        robot_state_publisher_node,
        spawn_entity_node,
        bridge_node,
        odom_to_tf_node,
        rviz_node,
    ])
