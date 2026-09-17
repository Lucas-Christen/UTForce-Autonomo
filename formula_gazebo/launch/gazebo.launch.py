"""Simulacao completa: Gazebo Harmonic + spawn do carro + ponte ros_gz + TF + RViz2.

Args: rviz (true) | headless (false) | world (track) -> <formula_gazebo>/worlds/<world>.sdf; se existir
<world>.yaml (gerado por gen_track), a pose de largada vem dele; senao (0, 0, 0.28, yaw 0).
      localization (ground_truth | ekf): ground_truth = /odom do Gazebo + odom_to_tf (padrao);
      ekf = robot_localization (odometria de rodas medida + giroscopio + GNSS RTK simulado) publica /odom e a TF;
      o ground truth vai para /ground_truth/odom e o no localization_eval mede o erro (ATE).
      gnss_sigma / gnss_dropout: realismo do GNSS simulado.
O piloto autonomo NAO faz parte deste launch (ver formula_autonomy/launch/pilot.launch.py).
"""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawn_pose(gz_share, world):
    meta = os.path.join(gz_share, 'worlds', f'{world}.yaml')
    if os.path.exists(meta):
        with open(meta) as f:
            sp = (yaml.safe_load(f) or {}).get('start_pose', {})
        return sp.get('x', 0.0), sp.get('y', 0.0), sp.get('z', 0.28), sp.get('yaw', 0.0)
    return 0.0, 0.0, 0.28, 0.0


def _setup(context):
    desc_share = get_package_share_directory('formula_description')
    gz_share = get_package_share_directory('formula_gazebo')
    world = LaunchConfiguration('world').perform(context)
    localization = LaunchConfiguration('localization').perform(context)
    use_ekf = localization in ('ekf', 'ekf_can')
    use_can_like = localization == 'ekf_can'
    scoring = LaunchConfiguration('scoring').perform(context) == 'true'

    xacro_file = os.path.join(desc_share, 'urdf', 'formula.urdf.xacro')
    rviz_config_file = os.path.join(desc_share, 'rviz', 'formula.rviz')
    world_file = os.path.join(gz_share, 'worlds', f'{world}.sdf')
    bridge_config = os.path.join(gz_share, 'config', 'bridge_ekf.yaml' if use_ekf else 'bridge.yaml')
    ekf_config = os.path.join(gz_share, 'config', 'ekf.yaml')
    cfg = lambda name: os.path.join(gz_share, 'config', name)  # noqa: E731
    if not os.path.exists(world_file):
        raise FileNotFoundError(f'mundo nao encontrado: {world_file} (gere com: ros2 run formula_gazebo gen_track --layout {world})')

    robot_desc = xacro.process_file(xacro_file, mappings={'sensor_noise': 'true' if use_ekf else 'false'}).toxml()
    x, y, z, yaw = _spawn_pose(gz_share, world)

    existing = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    set_resource_env = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=f"{os.path.dirname(desc_share)}:{desc_share}:{existing}:/opt/ros/jazzy/share")

    gazebo_gui = ExecuteProcess(cmd=['gz', 'sim', '-r', world_file], output='screen',
                                condition=UnlessCondition(LaunchConfiguration('headless')))
    gazebo_headless = ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', world_file], output='screen',
                                     condition=IfCondition(LaunchConfiguration('headless')))

    robot_state_publisher_node = Node(
        package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
        output='screen', parameters=[{'robot_description': robot_desc, 'use_sim_time': True}])

    spawn_entity_node = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-name', 'formula_car', '-world', 'formula_track', '-string', robot_desc,
                   '-x', str(x), '-y', str(y), '-z', str(z), '-Y', str(yaw)],
        output='screen')

    bridge_node = Node(package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge',
                       parameters=[{'config_file': bridge_config, 'use_sim_time': True}], output='screen')

    if use_can_like:
        # Pilha identica a do carro: adaptador (contrato CAN) -> wheel_odometry(can_like) -> ekf_local + navsat + ekf_global
        gps_sigma = float(LaunchConfiguration('gnss_sigma').perform(context))
        localization_nodes = [
            Node(package='formula_gazebo', executable='vehicle_sensor_adapter', name='vehicle_sensor_adapter', output='screen',
                 parameters=[{'use_sim_time': True, 'gps_sigma': gps_sigma,
                              'gps_dropout': float(LaunchConfiguration('gnss_dropout').perform(context))}]),
            Node(package='formula_gazebo', executable='wheel_odometry', name='wheel_odometry', output='screen',
                 parameters=[{'use_sim_time': True, 'source': 'can_like'}]),
            Node(package='robot_localization', executable='ekf_node', name='ekf_local', output='screen',
                 parameters=[cfg('ekf_local.yaml')], remappings=[('/odometry/filtered', '/odometry/local')]),
            # NavSatFix -> ENU (frame map) com o MESMO datum do adaptador (no carro: datum = primeiro fix ou ponto de largada)
            Node(package='formula_autonomy', executable='gnss_enu', name='gnss_enu', output='screen',
                 parameters=[{'use_sim_time': True, 'datum_lat': -25.0945, 'datum_lon': -50.1633, 'default_sigma': gps_sigma}]),
            Node(package='robot_localization', executable='ekf_node', name='ekf_global', output='screen',
                 parameters=[cfg('ekf_global.yaml')], remappings=[('/odometry/filtered', '/odom')]),
            Node(package='formula_gazebo', executable='localization_eval', name='localization_eval', output='screen',
                 parameters=[{'use_sim_time': True}]),
        ]
    elif use_ekf:
        localization_nodes = [
            Node(package='formula_gazebo', executable='sensor_cov_relay', name='sensor_cov_relay', output='screen',
                 parameters=[{'use_sim_time': True}]),
            Node(package='formula_gazebo', executable='wheel_odometry', name='wheel_odometry', output='screen',
                 parameters=[{'use_sim_time': True}]),
            Node(package='formula_gazebo', executable='gnss_sim', name='gnss_sim', output='screen',
                 parameters=[{'use_sim_time': True, 'sigma_xy': float(LaunchConfiguration('gnss_sigma').perform(context)),
                              'rate_hz': 10.0, 'dropout_prob': float(LaunchConfiguration('gnss_dropout').perform(context))}]),
            Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
                 parameters=[ekf_config], remappings=[('/odometry/filtered', '/odom')]),
            Node(package='formula_gazebo', executable='localization_eval', name='localization_eval', output='screen',
                 parameters=[{'use_sim_time': True}]),
        ]
    else:
        localization_nodes = [
            Node(package='formula_gazebo', executable='odom_to_tf', name='odom_to_tf_broadcaster',
                 parameters=[{'use_sim_time': True}], output='screen'),
        ]

    rviz_node = Node(package='rviz2', executable='rviz2', name='rviz2', arguments=['-d', rviz_config_file],
                     condition=IfCondition(LaunchConfiguration('rviz')), parameters=[{'use_sim_time': True}],
                     output='screen')

    extra = []
    if scoring:
        extra.append(Node(package='formula_gazebo', executable='scorer', name='scorer', output='screen',
                          parameters=[{'use_sim_time': True}]))
    return [set_resource_env, gazebo_gui, gazebo_headless, robot_state_publisher_node, spawn_entity_node,
            bridge_node, *localization_nodes, *extra, rviz_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Abrir o RViz 2'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Servidor Gazebo sem GUI (renderizacao headless), para testes/CI'),
        DeclareLaunchArgument('world', default_value='track',
                              description='Nome do mundo em formula_gazebo/worlds (sem .sdf): track, oval, autocross_a, skidpad, acceleration'),
        DeclareLaunchArgument('gnss_sigma', default_value='0.05', description='Desvio-padrao (m) do GNSS simulado (RTK ~0.05; GNSS simples ~1.0)'),
        DeclareLaunchArgument('gnss_dropout', default_value='0.0', description='Fracao de amostras GNSS perdidas (0-1)'),
        DeclareLaunchArgument('localization', default_value='ground_truth', choices=['ground_truth', 'ekf', 'ekf_can'],
                              description='ground_truth | ekf (GNSS RTK simulado direto) | ekf_can (contrato CAN: adaptador + ekf_local + navsat + ekf_global)'),
        DeclareLaunchArgument('scoring', default_value='false',
                              description='Lanca o no scorer (cones derrubados; requer mundo com --dynamic-cones)'),
        OpaqueFunction(function=_setup),
    ])
