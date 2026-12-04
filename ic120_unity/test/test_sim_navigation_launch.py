import importlib.util
import os
import xml.etree.ElementTree as ET

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

from ic120_unity.launch_utils import parse_vehicle_names
from ic120_unity.sim_navigation import vehicle_actions


def _nodes(actions):
    return [action for action in actions if isinstance(action, Node)]


def _load_launch(name):
    path = os.path.join(os.path.dirname(__file__), '..', 'launch', f'{name}.launch.py')
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _config(nodes, executable, context, prefix):
    node = next(n for n in nodes if n.node_executable == executable)
    parameter_file = node._Node__parameters[0]
    with parameter_file.evaluate(context).open() as stream:
        return yaml.safe_load(stream)[prefix]


def _params(config, *path):
    for key in path:
        config = config[key]
    return config['ros__parameters']


def test_vehicle_actions_keep_two_vehicles_isolated_and_share_map():
    context = LaunchContext()
    first = _nodes(vehicle_actions(
        context, prefix='ic120_0', map_yaml='/maps/world.yaml',
        use_rviz=False, shared_map=True,
    ))
    second = _nodes(vehicle_actions(
        context, prefix='ic120_2', map_yaml='/maps/world.yaml',
        use_rviz=False, shared_map=True,
    ))

    assert first and second
    assert {node._Node__node_namespace for node in first} == {'ic120_0'}
    assert {node._Node__node_namespace for node in second} == {'ic120_2'}
    assert not any(node.node_executable == 'map_server' for node in first + second)
    assert not any(node.node_executable == 'static_transform_publisher' for node in first + second)
    assert sum(node.node_package == 'robot_state_publisher' for node in first + second) == 2
    for prefix, nodes in (('ic120_0', first), ('ic120_2', second)):
        yaml_config = _config(nodes, 'behavior_server', context, prefix)
        behavior = _params(yaml_config, 'behavior_server')
        assert behavior['costmap_topic'] == 'local_costmap/costmap_raw'
        assert behavior['footprint_topic'] == 'local_costmap/published_footprint'
        assert behavior['global_frame'] == f'{prefix}_tf/odom'
        assert behavior['robot_base_frame'] == f'{prefix}_tf/base_link'
        assert _params(yaml_config, 'velocity_smoother')['odom_topic'] == f'/{prefix}/odom_pose'
        for costmap in ('global_costmap', 'local_costmap'):
            params = _params(yaml_config, costmap, costmap)
            assert params['static_layer']['map_topic'] == '/map'
            assert params['static_layer']['map_subscribe_transient_local'] is True
            assert params['robot_base_frame'] == f'{prefix}_tf/base_link'
        follow_path = _params(yaml_config, 'controller_server')['FollowPath']
        assert 0 < follow_path['min_speed_theta'] <= follow_path['max_vel_theta']
        bt_config = _params(yaml_config, 'bt_navigator')
        tree = ET.parse(bt_config['default_nav_through_poses_bt_xml'])
        for tag in ('DistanceController', 'RemovePassedGoals'):
            assert tree.find(f'.//{tag}').get('robot_base_frame') == f'{prefix}_tf/base_link'
        robot = next(n for n in nodes if n.node_executable == 'robot_state_publisher')
        description = evaluate_parameters(context, robot._Node__parameters)[0]['robot_description']
        links = {link.get('name') for link in ET.fromstring(description).findall('link')}
        assert f'{prefix}_tf/base_link' in links
        assert all(link.startswith(f'{prefix}_tf/') for link in links)


def test_vehicle_actions_include_map_and_world_tf_when_not_shared():
    actions = _nodes(vehicle_actions(
        LaunchContext(), prefix='ic120_0', map_yaml='/maps/world.yaml',
        use_rviz=False, shared_map=False,
    ))

    assert sum(node._Node__node_name == 'map_server' for node in actions) == 1
    assert sum(node._Node__node_name == 'world_to_map' for node in actions) == 1


def test_single_launch_preserves_default_name_and_custom_ekf_yaml(tmp_path):
    custom = tmp_path / 'ekf.yaml'
    custom.write_text('ekf_global:\n  ros__parameters:\n    frequency: 17.0\n')
    module = _load_launch('ic120_standby_ekf')
    context = LaunchContext()
    context.launch_configurations['ekf_yaml_file'] = str(custom)
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)

    nodes = _nodes(module._launch_vehicle(context))
    config = _config(nodes, 'ekf_node', context, 'ic120_0')
    assert _params(config, 'ekf_global')['frequency'] == 17.0


def test_vehicle_name_parser_trims_and_preserves_order_and_gaps():
    assert parse_vehicle_names(' ic120_0, ic120_2 ') == ('ic120_0', 'ic120_2')


@pytest.mark.parametrize('value', ['', ' , ', 'ic120_0,', ',ic120_0', 'ic120_0,ic120_0', 'ic120_x'])
def test_vehicle_name_parser_rejects_invalid_lists(value):
    with pytest.raises(ValueError):
        parse_vehicle_names(value)


def test_multi_launch_creates_one_shared_map_and_only_requested_vehicles():
    context = LaunchContext()
    context.launch_configurations.update({
        'vehicles': 'ic120_0,ic120_2',
        'map': '/maps/world.yaml',
        'use_rviz': 'false',
    })

    nodes = _nodes(_load_launch('ic120_multi')._launch_vehicles(context))

    map_servers = [node for node in nodes if node._Node__node_name == 'map_server']
    assert [node._Node__node_namespace for node in map_servers] == [None]
    assert evaluate_parameters(context, map_servers[0]._Node__parameters)[0] == {
        'yaml_filename': '/maps/world.yaml', 'frame_id': 'map', 'use_sim_time': True
    }
    assert [node._Node__node_namespace for node in nodes if node._Node__node_name == 'world_to_map'] == [None]
    assert sum(node.node_package == 'robot_state_publisher' for node in nodes) == 2
    assert not any(node._Node__node_namespace == 'ic120_1' for node in nodes)


def test_multi_launch_rejects_bad_vehicle_list_before_creating_actions():
    context = LaunchContext()
    context.launch_configurations.update({
        'vehicles': 'ic120_0,,ic120_2',
        'map': '/maps/world.yaml',
        'use_rviz': 'false',
    })

    with pytest.raises(ValueError):
        _load_launch('ic120_multi')._launch_vehicles(context)


