import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch.conditions import IfCondition
from launch_ros.actions import Node
from nav2_common.launch import ReplaceString, RewrittenYaml


_USE_SIM_TIME = True
_USE_AUTOSTART = True
_USE_RESPAWN = True


def vehicle_actions(context, *, prefix, map_yaml, use_rviz, shared_map, ekf_yaml=None):
    navigation_dir = get_package_share_directory('ic120_navigation')
    description_dir = get_package_share_directory('ic120_description')
    unity_dir = get_package_share_directory('ic120_unity')
    tf_prefix = f'{prefix}_tf'
    through_poses_tree = ReplaceString(
        source_file=os.path.join(
            navigation_dir, 'params', 'ic120_navigate_through_poses_w_replanning_and_recovery.xml'),
        replacements={'__IC120_BASE_FRAME__': f'{tf_prefix}/base_link'},
    ).perform(context)
    rewrites = {
        'use_sim_time': 'true',
        'yaml_filename': map_yaml,
        'amcl.ros__parameters.base_frame_id': f'{tf_prefix}/base_link',
        'amcl.ros__parameters.odom_frame_id': f'{tf_prefix}/odom',
        'bt_navigator.ros__parameters.robot_base_frame': f'{tf_prefix}/base_link',
        'bt_navigator.ros__parameters.odom_topic': f'/{prefix}/odom_pose',
        'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml': through_poses_tree,
        'controller_server.ros__parameters.odom_topic': f'/{prefix}/odom_pose',
        'controller_server.ros__parameters.base_global_frame': f'{tf_prefix}/odom',
        'local_costmap.local_costmap.ros__parameters.global_frame': f'{tf_prefix}/odom',
        'local_costmap.local_costmap.ros__parameters.robot_base_frame': f'{tf_prefix}/base_link',
        'global_costmap.global_costmap.ros__parameters.robot_base_frame': f'{tf_prefix}/base_link',
        'behavior_server.ros__parameters.global_frame': f'{tf_prefix}/odom',
        'behavior_server.ros__parameters.robot_base_frame': f'{tf_prefix}/base_link',
        'velocity_smoother.ros__parameters.odom_topic': f'/{prefix}/odom_pose',
    }
    if shared_map:
        rewrites.update({
            'local_costmap.local_costmap.ros__parameters.static_layer.map_topic': '/map',
            'global_costmap.global_costmap.ros__parameters.static_layer.map_topic': '/map',
        })
    configured_params = RewrittenYaml(
        source_file=os.path.join(navigation_dir, 'params', 'navigation_parameters_sim.yaml'),
        root_key=prefix,
        param_rewrites=rewrites,
        convert_types=True,
    ).perform(context)
    configured_ekf_params = RewrittenYaml(
        source_file=ekf_yaml if ekf_yaml is not None else os.path.join(navigation_dir, 'config', 'ic120_ekf.yaml'),
        root_key=prefix,
        param_rewrites={'use_sim_time': 'true'},
        convert_types=True,
    ).perform(context)
    robot_description = xacro.process_file(
        os.path.join(description_dir, 'urdf', 'ic120_sim.xacro'),
        mappings={'tf_prefix': tf_prefix},
    ).toxml()
    parameters = {'robot_description': robot_description}
    lifecycle_nodes = [
        'controller_server', 'smoother_server', 'planner_server', 'behavior_server',
        'bt_navigator', 'waypoint_follower', 'velocity_smoother',
    ]
    tf_remappings = [('tf', '/tf'), ('tf_static', '/tf_static')]
    actions = [
        Node(package='ic120_navigation', executable='odom_broadcaster', namespace=prefix,
             name='odom_broadcaster', remappings=tf_remappings, parameters=[
                 {'odom_topic': f'/{prefix}/odom_pose'}, {'odom_frame': f'{tf_prefix}/odom'},
                 {'base_link_frame': f'{tf_prefix}/base_link'}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=prefix,
             remappings=tf_remappings, parameters=[parameters, {'use_sim_time': _USE_SIM_TIME}]),
        Node(package='rclcpp_components', executable='component_container_isolated',
             namespace=prefix, name='nav2_container', remappings=tf_remappings,
             parameters=[configured_params]),
    ]
    if not shared_map:
        actions.extend([
            Node(package='tf2_ros', executable='static_transform_publisher', namespace=prefix,
                 name='world_to_map', remappings=tf_remappings, arguments=['--x', '0', '--y', '0', '--z', '0',
                 '--roll', '0', '--pitch', '0', '--yaw', '0', '--frame-id', 'world',
                 '--child-frame-id', 'map']),
            Node(package='nav2_map_server', executable='map_server', namespace=prefix,
                 name='map_server', respawn=_USE_RESPAWN, respawn_delay=2.0,
                 remappings=tf_remappings, parameters=[configured_params]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 namespace=prefix, name='lifecycle_manager_localization', parameters=[
                     {'use_sim_time': _USE_SIM_TIME}, {'autostart': _USE_AUTOSTART},
                     {'node_names': ['map_server']}]),
        ])
    actions.extend([
        Node(package='robot_localization', executable='ekf_node', namespace=prefix,
             name='ekf_global', remappings=[
                 *tf_remappings, ('odometry/filtered', f'/{prefix}/odometry/global'),
                 ('odom0', f'/{prefix}/odom_pose'), ('odom1', f'/{prefix}/global_pose')],
             parameters=[configured_ekf_params, {
                 'map_frame': 'map', 'world_frame': 'map',
                 'odom_frame': f'{tf_prefix}/odom', 'base_link_frame': f'{tf_prefix}/base_link',
                 'use_sim_time': _USE_SIM_TIME}]),
    ])
    nav_nodes = [
        ('nav2_controller', 'controller_server', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_smoother', 'smoother_server', 'smoother_server', []),
        ('nav2_planner', 'planner_server', 'planner_server', []),
        ('nav2_behaviors', 'behavior_server', 'behavior_server', [('cmd_vel', 'cmd_vel')]),
        ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', []),
        ('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower', []),
        ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother',
         [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
    ]
    for package, executable, name, remappings in nav_nodes:
        actions.append(Node(package=package, executable=executable, namespace=prefix, name=name,
                            respawn=_USE_RESPAWN, respawn_delay=2.0,
                            parameters=[configured_params], remappings=tf_remappings + remappings))
    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                        namespace=prefix, name='lifecycle_manager_navigation', parameters=[
                            {'use_sim_time': _USE_SIM_TIME}, {'autostart': _USE_AUTOSTART},
                            {'node_names': lifecycle_nodes}]))
    rviz_config = ReplaceString(
        source_file=os.path.join(unity_dir, 'rviz2', 'ic120_standby.rviz'),
        replacements={'ic120_0': prefix},
    )
    actions.append(Node(condition=IfCondition(str(use_rviz).lower()), package='rviz2', executable='rviz2',
                        namespace=prefix, name='rviz', remappings=tf_remappings,
                        parameters=[{'use_sim_time': _USE_SIM_TIME}],
                        arguments=['--display-config', rviz_config]))
    return actions
