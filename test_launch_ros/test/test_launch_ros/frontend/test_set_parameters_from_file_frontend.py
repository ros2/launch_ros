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

import io
import os
from tempfile import NamedTemporaryFile
import textwrap

from launch import LaunchService
from launch.frontend import Parser

import pytest
import yaml


@pytest.fixture
def param_file_with_subst():
    contents = (
        '/my_ns/my_node:\n'
        '    ros__parameters:\n'
        '        param_int: $(var val_var)\n'
    )
    with NamedTemporaryFile(mode='w', delete=False) as f:
        f.write(contents)
        path = f.name
    yield path
    if os.path.exists(path):
        os.unlink(path)


def test_set_parameters_from_file_frontend_xml(param_file_with_subst):
    xml_file = textwrap.dedent(
        f"""
        <launch>
            <let name="val_var" value="42"/>
            <let name="enable_substs" value="true"/>
            <set_parameters_from_file filename="{param_file_with_subst}" allow_substs="true"/>
            <let name="val_var" value="999"/>
            <set_parameters_from_file
                filename="{param_file_with_subst}"
                allow_substs="$(var enable_substs)"/>
            <set_parameters_from_file filename="{param_file_with_subst}"/>
        </launch>
        """
    )
    with io.StringIO(xml_file) as f:
        root_entity, parser = Parser.load(f)
        ld = parser.parse_description(root_entity)
        ls = LaunchService()
        ls.include_launch_description(ld)
        assert 0 == ls.run()

        global_params = ls.context.launch_configurations['global_params']
        assert len(global_params) == 3

        assert global_params[0] != param_file_with_subst
        with open(global_params[0], 'r') as h:
            assert yaml.safe_load(h) == {
                '/my_ns/my_node': {'ros__parameters': {'param_int': 42}}
            }

        assert global_params[1] != param_file_with_subst
        with open(global_params[1], 'r') as h:
            assert yaml.safe_load(h) == {
                '/my_ns/my_node': {'ros__parameters': {'param_int': 999}}
            }

        assert global_params[2] == param_file_with_subst

        for entity in ld.entities:
            if hasattr(entity, 'cleanup'):
                entity.cleanup()


def test_set_parameters_from_file_frontend_yaml(param_file_with_subst):
    yaml_file = textwrap.dedent(
        f"""
        launch:
            - let:
                name: val_var
                value: '42'
            - let:
                name: enable_substs
                value: 'true'
            - set_parameters_from_file:
                filename: {param_file_with_subst}
                allow_substs: true
            - let:
                name: val_var
                value: '999'
            - set_parameters_from_file:
                filename: {param_file_with_subst}
                allow_substs: $(var enable_substs)
            - set_parameters_from_file:
                filename: {param_file_with_subst}
        """
    )
    with io.StringIO(yaml_file) as f:
        root_entity, parser = Parser.load(f)
        ld = parser.parse_description(root_entity)
        ls = LaunchService()
        ls.include_launch_description(ld)
        assert 0 == ls.run()

        global_params = ls.context.launch_configurations['global_params']
        assert len(global_params) == 3

        assert global_params[0] != param_file_with_subst
        with open(global_params[0], 'r') as h:
            assert yaml.safe_load(h) == {
                '/my_ns/my_node': {'ros__parameters': {'param_int': 42}}
            }

        assert global_params[1] != param_file_with_subst
        with open(global_params[1], 'r') as h:
            assert yaml.safe_load(h) == {
                '/my_ns/my_node': {'ros__parameters': {'param_int': 999}}
            }

        assert global_params[2] == param_file_with_subst

        for entity in ld.entities:
            if hasattr(entity, 'cleanup'):
                entity.cleanup()
