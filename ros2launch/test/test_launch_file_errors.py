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
import argparse
import os

from ament_index_python.packages import PackageNotFoundError
import pytest
from ros2launch.api import api as launch_api
from ros2launch.command import launch as launch_command
from ros2launch.command.launch import LaunchCommand


@pytest.fixture
def share_dir(tmp_path, monkeypatch):
    """Fake the share directory of a package named my_pkg."""
    share = tmp_path / 'share' / 'my_pkg'
    (share / 'launch').mkdir(parents=True)
    (share / 'launch' / 'demo.launch.py').write_text('')
    (share / 'launch' / 'other.launch.xml').write_text('<launch/>')
    (share / 'package.xml').write_text('<package/>')

    def get_package_share_directory(package_name):
        if package_name == 'my_pkg':
            return str(share)
        if not package_name.replace('_', '').isalnum():
            raise ValueError(f"'{package_name}' is not a valid package name")
        raise PackageNotFoundError(f"package '{package_name}' not found")

    for module in (launch_command, launch_api):
        monkeypatch.setattr(module, 'get_package_share_directory', get_package_share_directory)
    monkeypatch.chdir(tmp_path)
    return share


def run(*argv):
    parser = argparse.ArgumentParser()
    command = LaunchCommand()
    command.add_arguments(parser, 'ros2 launch')
    return command.main(parser=parser, args=parser.parse_args(list(argv)))


def test_missing_launch_file_name_lists_launch_files(share_dir):
    with pytest.raises(RuntimeError) as exc:
        run('my_pkg')
    message = str(exc.value)
    assert 'Missing the launch file name: ros2 launch my_pkg <launch_file_name>' in message
    assert 'demo.launch.py, other.launch.xml' in message
    assert 'None' not in message


def test_missing_launch_file_path(share_dir):
    with pytest.raises(RuntimeError, match="Launch file 'missing_file.launch.py' not found"):
        run('missing_file.launch.py')
    with pytest.raises(RuntimeError, match="Launch file 'no/such/file.launch.xml' not found"):
        run('no/such/file.launch.xml')


def test_directory(share_dir, tmp_path):
    (tmp_path / 'somedir').mkdir()
    with pytest.raises(RuntimeError, match="'somedir' is a directory, not a launch file"):
        run('somedir')
    with pytest.raises(RuntimeError, match="'somedir/' is a directory, not a launch file"):
        run('somedir' + os.sep)


def test_directory_named_like_a_package(share_dir, tmp_path):
    # A directory with the name of a package, e.g. in the src folder of a
    # workspace, must not hide the package.
    (tmp_path / 'my_pkg').mkdir()
    with pytest.raises(RuntimeError, match='Missing the launch file name'):
        run('my_pkg')


def test_unknown_package(share_dir):
    with pytest.raises(RuntimeError, match="Package 'not_a_pkg' not found"):
        run('not_a_pkg', 'demo.launch.py')


def test_launch_file_in_package(share_dir):
    path = launch_command.get_launch_file_path_from_package('my_pkg', 'demo.launch.py')
    assert path == str(share_dir / 'launch' / 'demo.launch.py')
    with pytest.raises(RuntimeError, match="file 'nope.launch.py' was not found"):
        launch_command.get_launch_file_path_from_package('my_pkg', 'nope.launch.py')
