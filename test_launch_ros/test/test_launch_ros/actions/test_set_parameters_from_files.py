# Copyright 2023 Open Source Robotics Foundation, Inc.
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

"""Tests for the SetParametersFromFiles Action."""

import os

from launch import LaunchContext
from launch.actions import PopLaunchConfigurations
from launch.actions import PushLaunchConfigurations

from launch_ros.actions import SetParametersFromFiles


def test_set_params_from_files_is_scoped():
    lc = LaunchContext()
    push_conf = PushLaunchConfigurations()
    pop_conf = PopLaunchConfigurations()
    set_params = SetParametersFromFiles(
        ['./example_parameters_0.yaml', './example_parameters_1.yaml'])

    push_conf.execute(lc)
    set_params.execute(lc)
    assert lc.launch_configurations == {
        'global_params': ['./example_parameters_0.yaml', './example_parameters_1.yaml']}
    pop_conf.execute(lc)
    assert lc.launch_configurations == {}


def test_set_params_from_files_appends_in_order():
    lc = LaunchContext()
    set_params = SetParametersFromFiles(['/tmp/a.yaml', '/tmp/b.yaml'])
    set_params.execute(lc)
    # Files are appended in the given order so later files override earlier ones.
    assert lc.launch_configurations == {'global_params': ['/tmp/a.yaml', '/tmp/b.yaml']}

    # A second action appends after the first, preserving hierarchical override order.
    set_params_2 = SetParametersFromFiles(['/tmp/c.yaml'])
    set_params_2.execute(lc)
    assert lc.launch_configurations == {
        'global_params': ['/tmp/a.yaml', '/tmp/b.yaml', '/tmp/c.yaml']}


def test_set_params_from_files_single_element_list():
    lc = LaunchContext()
    set_params = SetParametersFromFiles(
        [os.path.join(os.path.dirname(os.path.abspath(__file__)), 'example_parameters_0.yaml')])
    set_params.execute(lc)
    assert len(lc.launch_configurations['global_params']) == 1


def test_set_params_from_files_rejects_non_list():
    import pytest
    with pytest.raises(TypeError):
        SetParametersFromFiles('/tmp/only_one.yaml')