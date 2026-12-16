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

"""Test the set_parameter frontend action."""

import io
import textwrap

from launch import LaunchContext
from launch.frontend import Parser

import pytest


def get_global_params(launch_file):
    with io.StringIO(textwrap.dedent(launch_file)) as f:
        root_entity, parser = Parser.load(f)
    ld = parser.parse_description(root_entity)
    context = LaunchContext()
    for action in ld.describe_sub_entities():
        action.visit(context)
    return dict(context.launch_configurations['global_params'])


def test_set_parameter_yaml_typed_values():
    yaml_file = """\
        launch:
            - set_parameter:
                name: a_bool
                value: true
            - set_parameter:
                name: an_int
                value: 3
            - set_parameter:
                name: a_float
                value: 2.5
            - set_parameter:
                name: a_string
                value: hello
            - set_parameter:
                name: a_list
                value: [1, 2, 3]
            - set_parameter:
                name: a_quoted_bool
                value: 'true'
        """
    assert get_global_params(yaml_file) == {
        'a_bool': True,
        'an_int': 3,
        'a_float': 2.5,
        'a_string': 'hello',
        'a_list': (1, 2, 3),
        'a_quoted_bool': True,
    }


@pytest.mark.parametrize('value, expected', [
    ('true', True),
    ('3', 3),
    ('2.5', 2.5),
    ('hello', 'hello'),
])
def test_set_parameter_xml(value, expected):
    xml_file = f"""\
        <launch>
            <set_parameter name="my_param" value="{value}"/>
        </launch>
        """
    assert get_global_params(xml_file) == {'my_param': expected}
