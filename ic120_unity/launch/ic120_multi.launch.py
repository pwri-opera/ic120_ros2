import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ic120_unity.launch_utils import parse_vehicle_names
from ic120_unity.sim_navigation import vehicle_actions


def _launch_vehicles(context):
    names = parse_vehicle_names(LaunchConfiguration('vehicles').perform(context))
    map_yaml = LaunchConfiguration('map').perform(context)
    use_rviz = LaunchConfiguration('use_rviz').perform(context)
    actions = [
        Node(package='tf2_ros', executable='static_transform_publisher', name='world_to_map',
             arguments=['--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0',
                        '--yaw', '0', '--frame-id', 'world', '--child-frame-id', 'map']),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': map_yaml, 'frame_id': 'map', 'use_sim_time': True}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_map', parameters=[
                 {'use_sim_time': True}, {'autostart': True}, {'node_names': ['map_server']}]),
    ]
    for name in names:
        actions.extend(vehicle_actions(context, prefix=name, map_yaml=map_yaml,
                                       use_rviz=use_rviz, shared_map=True))
    return actions


def generate_launch_description():
    navigation_dir = get_package_share_directory('ic120_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('vehicles', default_value='ic120_0'),
        DeclareLaunchArgument('map', default_value=os.path.join(navigation_dir, 'map', 'map.yaml')),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        OpaqueFunction(function=_launch_vehicles),
    ])
