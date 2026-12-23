# Copyright 2021 Open Source Robotics Foundation, Inc.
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

"""Tests for the SetParametersFromFile Action."""

import os
from tempfile import NamedTemporaryFile

from launch import LaunchContext
from launch.actions import PopLaunchConfigurations
from launch.actions import PushLaunchConfigurations
from launch.substitutions import LaunchConfiguration
from launch.substitutions import TextSubstitution
from launch.utilities import perform_substitutions

from launch_ros.actions import Node
from launch_ros.actions import SetParameter, SetParametersFromFile
from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
from launch_ros.descriptions import ComposableNode

import pytest
import yaml


class MockContext:

    def __init__(self):
        self.launch_configurations = {}

    def perform_substitution(self, sub):
        return sub.perform(None)


def test_set_param_is_scoped():
    lc = LaunchContext()
    push_conf = PushLaunchConfigurations()
    pop_conf = PopLaunchConfigurations()
    set_param = SetParametersFromFile('./example_parameters_0.yaml')

    push_conf.execute(lc)
    set_param.execute(lc)
    assert lc.launch_configurations == {'global_params': ['./example_parameters_0.yaml']}
    pop_conf.execute(lc)
    assert lc.launch_configurations == {}


def test_set_param_with_node():
    lc = MockContext()
    node_1 = Node(
        package='asd',
        executable='bsd',
        name='my_node',
        namespace='my_ns',
        parameters=[{'asd': 'bsd1'}]
    )

    node_2 = Node(
        package='asd',
        executable='bsd',
        name='my_other_node',
        namespace='my_ns',
        parameters=[{'asd': 'bsd2'}]
    )
    param_file_path = os.path.dirname(os.path.abspath(__file__)) + '/example_parameters_1.yaml'
    set_param_file = SetParametersFromFile(param_file_path)
    set_param_single = SetParameter(name='my_param', value='my_value')
    set_param_file.execute(lc)
    set_param_single.execute(lc)
    node_1._perform_substitutions(lc)
    node_2._perform_substitutions(lc)

    actual_command_1 = [perform_substitutions(lc, item) for item in
                        node_1.cmd if isinstance(item[0], TextSubstitution)]

    actual_command_2 = [perform_substitutions(lc, item) for item in
                        node_2.cmd if isinstance(item[0], TextSubstitution)]

    assert actual_command_1[3] == '--params-file'
    assert os.path.isfile(actual_command_1[4])
    assert actual_command_1[5] == '-p'
    assert actual_command_1[6] == 'my_param:=my_value'
    assert actual_command_1[7] == '--params-file'
    assert os.path.isfile(actual_command_1[8])

    expected_param_file = {
        '/**': {
            'ros__parameters': {'param_1_name': 10}
        },
        '/my_ns': {
            'my_node': {
                'ros__parameters': {'param_2_name': 20}
            },
            'my_other_node': {
                'ros__parameters': {'param_3_name': 30}
            }
        }
    }

    with open(actual_command_1[4], 'r') as h:
        expanded_parameters_dict = yaml.load(h, Loader=yaml.FullLoader)
        assert expanded_parameters_dict == expected_param_file

    with open(actual_command_1[8], 'r') as h:
        expanded_parameters_dict = yaml.load(h, Loader=yaml.FullLoader)
        assert expanded_parameters_dict == {
            '/my_ns/my_node': {
                'ros__parameters': {'asd': 'bsd1'}
            }
        }

    assert actual_command_2[3] == '--params-file'
    assert os.path.isfile(actual_command_2[4])
    assert actual_command_2[5] == '-p'
    assert actual_command_2[6] == 'my_param:=my_value'
    assert actual_command_2[7] == '--params-file'
    assert os.path.isfile(actual_command_2[8])

    with open(actual_command_2[4], 'r') as h:
        expanded_parameters_dict = yaml.load(h, Loader=yaml.FullLoader)
        assert expanded_parameters_dict == expected_param_file

    with open(actual_command_2[8], 'r') as h:
        expanded_parameters_dict = yaml.load(h, Loader=yaml.FullLoader)
        assert expanded_parameters_dict == {
            '/my_ns/my_other_node': {
                'ros__parameters': {'asd': 'bsd2'}
            }
        }


def test_set_param_with_composable_node():
    lc = MockContext()
    node_description = ComposableNode(
        package='asd',
        plugin='my_plugin',
        name='my_node',
        namespace='my_ns',
        parameters=[{'asd': 'bsd'}]
    )
    param_file_path = os.path.dirname(os.path.abspath(__file__)) + '/example_parameters_1.yaml'
    set_param_1 = SetParametersFromFile(param_file_path)
    set_param_1.execute(lc)
    request = get_composable_node_load_request(node_description, lc)
    parameters = request.parameters
    assert len(parameters) == 3
    assert parameters[0].name == 'param_1_name'
    assert parameters[0].value.integer_value == 10
    assert parameters[1].name == 'param_2_name'
    assert parameters[1].value.integer_value == 20
    assert parameters[2].name == 'asd'
    assert parameters[2].value.string_value == 'bsd'

    lc = MockContext()
    node_description = ComposableNode(
        package='asd',
        plugin='my_plugin',
        name='my_node_2',
        namespace='my_ns',
        parameters=[{'asd': 'bsd'}]
    )
    param_file_path = os.path.dirname(os.path.abspath(__file__)) + '/example_parameters_1.yaml'
    set_param_1 = SetParametersFromFile(param_file_path)
    set_param_1.execute(lc)
    request = get_composable_node_load_request(node_description, lc)
    parameters = request.parameters
    assert len(parameters) == 2
    assert parameters[0].name == 'param_1_name'
    assert parameters[0].value.integer_value == 10
    assert parameters[1].name == 'asd'
    assert parameters[1].value.string_value == 'bsd'


def test_set_param_from_file_allow_substs():
    contents = (
        '/$(var ns_var)/my_node:\n'
        '    ros__parameters:\n'
        '        param_int: $(var val_var)\n'
    )
    with NamedTemporaryFile(mode='w', delete=False) as f:
        f.write(contents)
        param_file_path = f.name

    try:
        lc_no_subst = LaunchContext()
        lc_no_subst.launch_configurations['ns_var'] = 'my_ns'
        lc_no_subst.launch_configurations['val_var'] = '42'
        action_default = SetParametersFromFile(param_file_path)
        assert action_default.allow_substs is False
        action_default.execute(lc_no_subst)
        assert lc_no_subst.launch_configurations['global_params'] == [param_file_path]

        lc = LaunchContext()
        lc.launch_configurations['ns_var'] = 'my_ns'
        lc.launch_configurations['val_var'] = '42'
        action = SetParametersFromFile(param_file_path, allow_substs=True)
        assert perform_substitutions(lc, action.filename) == param_file_path
        assert action.allow_substs is True
        action.execute(lc)

        evaluated_path = lc.launch_configurations['global_params'][0]
        assert evaluated_path != param_file_path
        assert os.path.isfile(evaluated_path)

        # Updating launch configurations after execute() should not alter expanded parameters
        lc.launch_configurations['val_var'] = '999'

        node = Node(
            package='asd',
            executable='bsd',
            name='my_node',
            namespace='my_ns',
        )
        node._perform_substitutions(lc)
        actual_cmd = [
            perform_substitutions(lc, item) for item in node.cmd
            if isinstance(item[0], TextSubstitution)
        ]
        params_file_arg = actual_cmd[actual_cmd.index('--params-file') + 1]
        assert params_file_arg == os.path.abspath(evaluated_path)
        with open(params_file_arg, 'r') as h:
            assert yaml.safe_load(h) == {
                '/my_ns/my_node': {'ros__parameters': {'param_int': 42}}
            }

        node_description = ComposableNode(
            package='asd',
            plugin='my_plugin',
            name='my_node',
            namespace='my_ns',
        )
        request = get_composable_node_load_request(node_description, lc)
        assert len(request.parameters) == 1
        assert request.parameters[0].name == 'param_int'
        assert request.parameters[0].value.integer_value == 42

        action.cleanup()
        assert not os.path.exists(evaluated_path)
    finally:
        if os.path.exists(param_file_path):
            os.unlink(param_file_path)


def test_set_param_from_file_allow_substs_substitution():
    contents = (
        '/my_ns/my_node:\n'
        '    ros__parameters:\n'
        '        param_int: $(var val_var)\n'
    )
    with NamedTemporaryFile(mode='w', delete=False) as f:
        f.write(contents)
        param_file_path = f.name

    try:
        lc_true = LaunchContext()
        lc_true.launch_configurations['enable_substs'] = 'true'
        lc_true.launch_configurations['val_var'] = '7'
        action_true = SetParametersFromFile(
            param_file_path,
            allow_substs=LaunchConfiguration('enable_substs'),
        )
        action_true.execute(lc_true)
        evaluated_path = lc_true.launch_configurations['global_params'][0]
        assert evaluated_path != param_file_path
        with open(evaluated_path, 'r') as h:
            assert yaml.safe_load(h) == {
                '/my_ns/my_node': {'ros__parameters': {'param_int': 7}}
            }
        action_true.cleanup()
        assert not os.path.exists(evaluated_path)

        lc_false = LaunchContext()
        lc_false.launch_configurations['enable_substs'] = 'false'
        lc_false.launch_configurations['val_var'] = '7'
        action_false = SetParametersFromFile(
            param_file_path,
            allow_substs=LaunchConfiguration('enable_substs'),
        )
        action_false.execute(lc_false)
        assert lc_false.launch_configurations['global_params'] == [param_file_path]
    finally:
        if os.path.exists(param_file_path):
            os.unlink(param_file_path)

    with pytest.raises(TypeError):
        SetParametersFromFile('./example_parameters_0.yaml', allow_substs='true')
