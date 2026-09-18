"""Lanca o piloto autonomo com os parametros de config/pilot.yaml (+ overlay opcional).

    ros2 launch formula_autonomy pilot.launch.py [params_file:=<yaml>] [overlay:=<yaml com so as chaves alteradas>]

Overlays prontos em config/: pilot_overlay_gnss.yaml (pose por EKF+GNSS: suavizacao, anti-stuck por GNSS, landmarks->EKF).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg_dir = os.path.join(get_package_share_directory('formula_autonomy'), 'config')

    params_arg = DeclareLaunchArgument(
        'params_file', default_value=os.path.join(cfg_dir, 'pilot.yaml'),
        description='Arquivo YAML de parametros do piloto')
    overlay_arg = DeclareLaunchArgument(
        'overlay', default_value=os.path.join(cfg_dir, 'pilot_overlay_none.yaml'),
        description='YAML com apenas as chaves a sobrescrever (ex.: pilot_overlay_gnss.yaml)')

    pilot_node = Node(
        package='formula_autonomy',
        executable='autonomous_pilot',
        name='autonomous_pilot',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), LaunchConfiguration('overlay')],
    )

    return LaunchDescription([params_arg, overlay_arg, pilot_node])
