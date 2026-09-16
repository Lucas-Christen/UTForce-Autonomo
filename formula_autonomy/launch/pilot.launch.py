"""Lanca o piloto autonomo com os parametros de config/pilot.yaml."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('formula_autonomy'), 'config', 'pilot.yaml')

    params_arg = DeclareLaunchArgument(
        'params_file', default_value=default_params,
        description='Arquivo YAML de parametros do piloto')

    pilot_node = Node(
        package='formula_autonomy',
        executable='autonomous_pilot',
        name='autonomous_pilot',
        output='screen',
        parameters=[LaunchConfiguration('params_file')],
    )

    return LaunchDescription([params_arg, pilot_node])
