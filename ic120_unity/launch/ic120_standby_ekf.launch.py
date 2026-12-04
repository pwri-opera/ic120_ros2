import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from ic120_unity.sim_navigation import vehicle_actions


def _launch_vehicle(context):
    navigation_dir = get_package_share_directory('ic120_navigation')
    prefix = LaunchConfiguration('common_prefix').perform(context)
    map_yaml = LaunchConfiguration(
        'map', default=os.path.join(navigation_dir, 'map', 'map.yaml')).perform(context)
    use_rviz = LaunchConfiguration('use_rviz').perform(context)
    ekf_yaml = LaunchConfiguration(
        'ekf_yaml_file', default=os.path.join(navigation_dir, 'config', 'ic120_ekf.yaml')).perform(context)
    return vehicle_actions(context, prefix=prefix, map_yaml=map_yaml,
                           use_rviz=use_rviz, shared_map=False, ekf_yaml=ekf_yaml)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('common_prefix', default_value='ic120_0'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(
                get_package_share_directory('ic120_navigation'), 'map', 'map.yaml')),
        DeclareLaunchArgument(
            'ekf_yaml_file', default_value=os.path.join(
                get_package_share_directory('ic120_navigation'), 'config', 'ic120_ekf.yaml')),
        OpaqueFunction(function=_launch_vehicle),
    ])
