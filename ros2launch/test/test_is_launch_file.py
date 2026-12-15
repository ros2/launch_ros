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
import pytest
from ros2launch.api import is_launch_file
from ros2launch.api import LaunchFileNameCompleter


FILES = {
    # Named as launch files.
    'talker.launch.py': '',
    'talker_launch.py': '',
    'talker.launch.xml': '<launch/>',
    'talker_launch.yaml': 'launch: []\n',
    # Other names, with a launch description inside.
    'robot.xml': '<?xml version="1.0"?>\n<launch>\n</launch>\n',
    'robot.yaml': '# comment\nlaunch:\n- node: {pkg: a, exec: b}\n',
    # Not launch files.
    'package.xml': '<?xml version="1.0"?>\n<package format="3"/>\n',
    'params.yaml': 'talker:\n  ros__parameters:\n    rate: 1\n',
    'broken.xml': '<launch',
    'node.py': '',
    'README.md': '',
}
LAUNCH_FILES = {
    'talker.launch.py', 'talker_launch.py', 'talker.launch.xml', 'talker_launch.yaml',
    'robot.xml', 'robot.yaml',
}


@pytest.fixture
def share_dir(tmp_path):
    for name, content in FILES.items():
        (tmp_path / name).write_text(content)
    return tmp_path


@pytest.mark.parametrize('name', sorted(FILES))
def test_is_launch_file(share_dir, name):
    assert is_launch_file(str(share_dir / name)) == (name in LAUNCH_FILES)


def test_directory_is_not_a_launch_file(tmp_path):
    (tmp_path / 'dir.launch.py').mkdir()
    assert not is_launch_file(str(tmp_path / 'dir.launch.py'))


def test_completer_does_not_offer_package_xml(share_dir, monkeypatch):
    from ros2launch.api import api
    monkeypatch.setattr(api, 'get_package_share_directory', lambda name: str(share_dir))

    class Args:
        package_name = 'my_pkg'

    assert sorted(LaunchFileNameCompleter()('', Args())) == sorted(LAUNCH_FILES)
