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

"""Tests for ros2launch.api.dump_params_of_a_launch_file."""

import io
from unittest.mock import patch

import pytest

from ros2launch.api import dump_params_of_a_launch_file

import yaml


def test_dump_params_of_a_launch_file_api(tmp_path):
    launch_path = tmp_path / 'dump_params_test.launch.py'
    launch_path.write_text(
        """
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.actions import SetParameter

def generate_launch_description():
    return LaunchDescription([
        SetParameter(name='use_sim_time', value=True),
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker',
            namespace='demo',
            parameters=[{'foo': 1, 'bar': 'baz'}],
            ros_arguments=['-p', 'extra:=2'],
        ),
    ])
"""
    )

    buf = io.StringIO()
    with patch('sys.stdout', buf):
        rc = dump_params_of_a_launch_file(launch_file_path=str(launch_path))
    assert rc == 0
    dumped = buf.getvalue()
    assert not dumped.lstrip().startswith('[')
    data = yaml.safe_load(dumped)
    assert '/demo/talker' in data
    params = data['/demo/talker']['ros__parameters']
    assert params['foo'] == 1
    assert params['bar'] == 'baz'
    assert params['use_sim_time'] is True
    assert params['extra'] == 2


def test_dump_params_warns_about_timer_and_event_handler_nodes(tmp_path, capsys):
    launch_path = tmp_path / 'dump_params_deferred.launch.py'
    launch_path.write_text(
        """
from launch import LaunchDescription
from launch.actions import LogInfo
from launch.actions import RegisterEventHandler
from launch.actions import TimerAction
from launch.event_handlers import OnProcessExit
from launch.event_handlers import OnShutdown
from launch_ros.actions import Node

def generate_launch_description():
    talker = Node(package='demo_nodes_cpp', executable='talker', name='talker')
    return LaunchDescription([
        talker,
        TimerAction(period=1.0, actions=[
            Node(package='demo_nodes_cpp', executable='talker', name='delayed'),
        ]),
        RegisterEventHandler(OnProcessExit(
            target_action=talker,
            on_exit=[Node(package='demo_nodes_cpp', executable='talker', name='after')],
        )),
        RegisterEventHandler(OnShutdown(on_shutdown=[LogInfo(msg='bye')])),
    ])
"""
    )

    rc = dump_params_of_a_launch_file(launch_file_path=str(launch_path))
    captured = capsys.readouterr()
    assert rc == 0
    assert yaml.safe_load(captured.out) == {'/talker': {'ros__parameters': {}}}
    assert 'TimerAction' in captured.err
    assert 'OnProcessExit' in captured.err
    assert 'OnShutdown' not in captured.err


@pytest.mark.parametrize('process_action', [
    "ExecuteLocal(process_description=Executable(cmd=['echo', 'spawned']))",
    "ExecuteProcess(cmd=['echo', 'spawned'])",
])
def test_dump_params_does_not_spawn_processes(tmp_path, capsys, process_action):
    launch_path = tmp_path / 'dump_params_no_spawn.launch.py'
    launch_path.write_text(
        """
from launch import LaunchDescription
from launch.actions import ExecuteLocal
from launch.actions import ExecuteProcess
from launch.descriptions import Executable
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        {},
        Node(package='demo_nodes_cpp', executable='talker', name='talker'),
    ])
""".format(process_action)
    )

    # Every ExecuteLocal / ExecuteProcess spawn goes through this call.
    with patch('launch.actions.execute_local.async_execute_process') as spawn:
        rc = dump_params_of_a_launch_file(launch_file_path=str(launch_path))
    captured = capsys.readouterr()
    assert spawn.call_count == 0
    assert rc == 0
    assert yaml.safe_load(captured.out) == {'/talker': {'ros__parameters': {}}}
