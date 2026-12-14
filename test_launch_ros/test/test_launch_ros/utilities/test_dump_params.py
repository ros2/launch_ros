# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests for dump-params utilities and dry-run collection."""

import array

from launch import LaunchDescription
from launch import LaunchService
from launch.actions import EmitEvent
from launch.actions import GroupAction
from launch.events import Shutdown

from launch_ros.actions import LoadComposableNodes
from launch_ros.actions import Node
from launch_ros.actions import PushRosNamespace
from launch_ros.actions import SetParameter
from launch_ros.descriptions import ComposableNode
from launch_ros.descriptions import Parameter
from launch_ros.utilities.dump_params import attach_dump_params_collector
from launch_ros.utilities.dump_params import DumpParamsCollector
from launch_ros.utilities.dump_params import DumpParamsError
from launch_ros.utilities.dump_params import extract_ros_args
from launch_ros.utilities.dump_params import resolve_node_fqn
from launch_ros.utilities.dump_params import resolve_parameter_overrides

import pytest
import yaml


def test_extract_ros_args_follows_rcl_sections():
    argv = [
        '-p', 'not_ros:=1',  # before --ros-args: an ordinary argument
        '--ros-args', '-r', '__node:=a', '--param', 'x:=1', '--enable-rosout-logs',
        '--',
        '--remap', 'ignored:=1',  # after --: ordinary again
        '--ros-args', '--params-file', '/tmp/p.yaml', '--remap', '__ns:=/n',
    ]
    assert extract_ros_args(argv) == [
        ('-r', '__node:=a'),
        ('-p', 'x:=1'),
        ('--params-file', '/tmp/p.yaml'),
        ('-r', '__ns:=/n'),
    ]


def test_resolve_node_fqn_first_match_wins():
    # rcl_remap_first_match: the earliest __node / __ns rule wins.
    assert resolve_node_fqn([
        ('-r', '__node:=first'), ('-r', '__node:=second'),
        ('-r', '__ns:=/a'), ('-r', '__ns:=/b'),
    ]) == '/a/first'
    assert resolve_node_fqn([('-r', '__name:=n')]) == '/n'
    assert resolve_node_fqn([('-r', 'chatter:=other')]) is None


def test_resolve_parameter_overrides_node_prefixed_rules():
    ros_args = [
        ('-p', 'shared:=1'),
        ('-p', 'other_node:only_other:=2'),
        ('-p', 'talker:only_talker:=3'),
    ]
    assert resolve_parameter_overrides(ros_args, '/talker') == {
        'shared': 1, 'only_talker': 3}
    assert resolve_parameter_overrides(ros_args, '/other_node') == {
        'shared': 1, 'only_other': 2}
    # A prefix is a node name with no namespace, so it only matches /<name>.
    assert resolve_parameter_overrides(ros_args, '/ns/talker') == {'shared': 1}


def test_resolve_parameter_overrides_key_order(tmp_path):
    # rclcpp applies keys in the order they were first seen, not argv order per value.
    params_file = tmp_path / 'p.yaml'
    params_file.write_text(yaml.safe_dump({
        '/talker': {'ros__parameters': {'x': 'exact', 'nested': {'a': 1}}},
        '/**': {'ros__parameters': {'x': 'wildcard', 'y': 'wildcard'}},
    }, sort_keys=False))
    params = resolve_parameter_overrides(
        [('--params-file', str(params_file)), ('-p', 'y:=from_rule')], '/talker')
    assert params == {'x': 'wildcard', 'nested.a': 1, 'y': 'from_rule'}


def test_collector_coalesce_and_diverge():
    collector = DumpParamsCollector()
    collector.add_node('/a', {'x': 1})
    collector.add_node('/a', {'x': 1})  # identical → coalesce
    with pytest.raises(DumpParamsError):
        collector.add_node('/a', {'x': 2})


def test_dump_params_node_set_parameter_and_namespace():
    collector = DumpParamsCollector()
    ls = LaunchService(noninteractive=True)
    attach_dump_params_collector(ls.context, collector)

    ld = LaunchDescription([
        GroupAction([
            PushRosNamespace('nav'),
            SetParameter(name='use_sim_time', value=True),
            Node(
                package='demo_nodes_cpp',
                executable='talker',
                name='amcl',
                parameters=[{
                    'max_particles': 2000,
                    'robot_model_type': 'differential',
                }],
            ),
        ]),
        EmitEvent(event=Shutdown(reason='test')),
    ])
    ls.include_launch_description(ld)
    assert ls.run() == 0

    dumped = collector.to_yaml_dict()
    assert '/nav/amcl' in dumped
    params = dumped['/nav/amcl']['ros__parameters']
    assert params['use_sim_time'] is True
    assert params['max_particles'] == 2000
    assert params['robot_model_type'] == 'differential'


def _dump_params(actions):
    collector = DumpParamsCollector()
    ls = LaunchService(noninteractive=True)
    attach_dump_params_collector(ls.context, collector)
    ls.include_launch_description(LaunchDescription([
        *actions,
        EmitEvent(event=Shutdown(reason='test')),
    ]))
    assert ls.run() == 0
    return yaml.safe_load(collector.dumps())


def test_dump_params_same_name_later_source_wins():
    # Runtime argv order (not launch-file order): ros_arguments, then
    # SetParameter, then parameters=[...]. Later entry wins, matching rcl.
    dumped = _dump_params([
        SetParameter(name='from_global_and_ros', value='from_global'),
        SetParameter(name='from_all_three', value='from_global'),
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker',
            namespace='/',
            parameters=[{
                'from_all_three': 'from_parameters',
                'from_parameters_and_ros': 'from_parameters',
                'only_parameters': 1,
            }],
            ros_arguments=[
                '-p', 'from_global_and_ros:=from_ros',
                '-p', 'from_all_three:=from_ros',
                '-p', 'from_parameters_and_ros:=from_ros',
                '-p', 'only_ros:=2',
            ],
        ),
    ])
    params = dumped['/talker']['ros__parameters']
    assert params['from_global_and_ros'] == 'from_global'
    assert params['from_all_three'] == 'from_parameters'
    assert params['from_parameters_and_ros'] == 'from_parameters'
    assert params['only_parameters'] == 1
    assert params['only_ros'] == 2


def test_dump_params_parameter_descriptions():
    dumped = _dump_params([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker',
            namespace='/',
            parameters=[
                Parameter('x', 1),
                Parameter('labels', ['a', 'b']),
            ],
            ros_arguments=['-p', 'x:=99'],
        ),
    ])
    params = dumped['/talker']['ros__parameters']
    assert params['x'] == 1
    assert params['labels'] == ['a', 'b']


def test_dump_params_composable_node_arrays():
    dumped = _dump_params([
        LoadComposableNodes(
            target_container='my_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='demo_nodes_cpp',
                    plugin='demo_nodes_cpp::Talker',
                    name='talker',
                    namespace='demo',
                    parameters=[{
                        'ids': [1, 2, 3],
                        'gains': [0.5, 1.5],
                        'enabled': True,
                    }],
                ),
            ],
        ),
    ])
    params = dumped['/demo/talker']['ros__parameters']
    assert params['ids'] == [1, 2, 3]
    assert params['gains'] == [0.5, 1.5]
    assert params['enabled'] is True


def test_collector_dumps_array_values():
    collector = DumpParamsCollector()
    collector.add_node('/n', {
        'ids': array.array('q', [1, 2, 3]),
        'gains': array.array('d', [0.5, 1.5]),
    })
    dumped = yaml.safe_load(collector.dumps())
    params = dumped['/n']['ros__parameters']
    assert params['ids'] == [1, 2, 3]
    assert params['gains'] == [0.5, 1.5]


def test_dump_params_name_without_namespace_defaults_to_root():
    dumped = _dump_params([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker',
            parameters=[{'a': 1}],
        ),
    ])
    assert dumped == {'/talker': {'ros__parameters': {'a': 1}}}


def test_dump_params_params_file_in_ros_arguments(tmp_path):
    params_file = tmp_path / 'p.yaml'
    params_file.write_text(yaml.safe_dump({
        '/talker': {'ros__parameters': {'from_file': 1, 'overridden': 'file'}},
    }))
    dumped = _dump_params([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker',
            ros_arguments=['--params-file', str(params_file)],
            parameters=[{'overridden': 'parameters'}],
        ),
    ])
    assert dumped['/talker']['ros__parameters'] == {
        'from_file': 1, 'overridden': 'parameters'}


def test_dump_params_name_remaps_in_ros_arguments():
    # ros_arguments come before launch's own -r __node / __ns on argv, and rcl uses
    # the first matching rule, so these win over name= and namespace=.
    dumped = _dump_params([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker',
            namespace='demo',
            ros_arguments=['-r', '__node:=renamed', '-r', '__ns:=/elsewhere', '-p', 'a:=1'],
        ),
    ])
    assert dumped == {'/elsewhere/renamed': {'ros__parameters': {'a': 1}}}


def test_dump_params_ros_args_in_arguments():
    dumped = _dump_params([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker',
            arguments=[
                '-p', 'not_a_ros_arg:=1',
                '--ros-args', '-r', '__node:=renamed', '-p', 'x:=2', '--',
                '--some-flag',
            ],
        ),
    ])
    assert dumped == {'/renamed': {'ros__parameters': {'x': 2}}}


def test_dump_params_remappings_argument_cannot_rename_named_node():
    # remappings= is placed after launch's own -r __node:=talker, so rcl ignores it.
    dumped = _dump_params([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker',
            remappings=[('__node', 'renamed')],
        ),
    ])
    assert list(dumped) == ['/talker']


@pytest.mark.parametrize('namespace, dict_reaches_node', [
    # Name and namespace given: the dict in parameters= is written under the launch
    # name (/talker), so it does not reach the renamed node.
    ('/', False),
    # No namespace: Node writes the dict under /**, so it reaches the renamed node.
    (None, True),
])
def test_dump_params_params_file_matched_against_remapped_name(
        tmp_path, namespace, dict_reaches_node):
    params_file = tmp_path / 'p.yaml'
    params_file.write_text(yaml.safe_dump({
        '/talker': {'ros__parameters': {'for_original': 1}},
        '/renamed': {'ros__parameters': {'for_renamed': 2}},
        '/**': {'ros__parameters': {'for_all': 3}},
    }))
    dumped = _dump_params([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker',
            namespace=namespace,
            ros_arguments=['-r', '__node:=renamed'],
            parameters=[str(params_file), {'from_dict': 4}],
        ),
    ])
    expected = {'for_renamed': 2, 'for_all': 3}
    if dict_reaches_node:
        expected['from_dict'] = 4
    assert dumped == {'/renamed': {'ros__parameters': expected}}


def test_dump_params_node_prefixed_param_rule():
    dumped = _dump_params([
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker',
            ros_arguments=[
                '-p', 'other_node:not_mine:=1',
                '-p', 'talker:mine:=2',
                '-p', 'everyone:=3',
            ],
        ),
        Node(package='demo_nodes_cpp', executable='talker', name='other_node'),
    ])
    assert dumped['/talker']['ros__parameters'] == {'mine': 2, 'everyone': 3}
    assert dumped['/other_node']['ros__parameters'] == {}
