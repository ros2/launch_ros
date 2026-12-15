# Copyright 2017 Open Source Robotics Foundation, Inc.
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

import os
import sys

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
try:
    from argcomplete.completers import FilesCompleter
except ImportError:
    # argcomplete is optional
    pass
try:
    from argcomplete.completers import SuppressCompleter
except ImportError:
    # argcomplete < 1.9.0
    SuppressCompleter = object
from ros2cli.command import CommandExtension
from ros2launch.api import get_launch_file_paths
from ros2launch.api import get_share_file_path_from_package
from ros2launch.api import is_launch_file
from ros2launch.api import launch_a_launch_file
from ros2launch.api import LaunchFileNameCompleter
from ros2launch.api import MultipleLaunchFilesError
from ros2launch.api import print_a_launch_file
from ros2launch.api import print_arguments_of_launch_file
from ros2launch.option import get_option_extensions
from ros2pkg.api import package_name_completer


class SuppressCompleterWorkaround(SuppressCompleter):
    """Workaround https://github.com/kislyuk/argcomplete/pull/289 ."""

    def __call__(self, *args, **kwargs):
        """Make SuppressCompleter callable by returning no completions."""
        return ()


def looks_like_a_path(name):
    """Return True if the name looks like a path to a file rather than a package name."""
    suffixes = tuple('.' + extension for extension in is_launch_file.extensions)
    return os.sep in name or name.endswith(suffixes + ('_launch.py',))


def get_launch_file_path_from_package(package_name, launch_file_name):
    """
    Return the path to a launch file given as a package name and a file name.

    :raises: RuntimeError with a message for the user if it can't be found
    """
    def path_error():
        if os.path.isdir(package_name):
            return RuntimeError("'{}' is a directory, not a launch file".format(package_name))
        return RuntimeError("Launch file '{}' not found".format(package_name))

    if launch_file_name is None and looks_like_a_path(package_name):
        raise path_error()
    try:
        package_share_directory = get_package_share_directory(package_name)
    except (PackageNotFoundError, ValueError) as exc:
        if looks_like_a_path(package_name) or os.path.isdir(package_name):
            raise path_error()
        raise RuntimeError("Package '{}' not found: {}".format(package_name, exc))
    if launch_file_name is None:
        launch_files = sorted(
            os.path.basename(p) for p in get_launch_file_paths(path=package_share_directory))
        message = 'Missing the launch file name: ros2 launch {} <launch_file_name>'.format(
            package_name)
        if launch_files:
            message += '\nLaunch files in this package: ' + ', '.join(launch_files)
        else:
            message += "\nPackage '{}' has no launch files".format(package_name)
        raise RuntimeError(message)
    try:
        return get_share_file_path_from_package(
            package_name=package_name, file_name=launch_file_name)
    except (FileNotFoundError, MultipleLaunchFilesError) as exc:
        raise RuntimeError(str(exc))


def package_name_or_launch_file_completer(prefix, parsed_args, **kwargs):
    """Complete package names or paths to launch files."""
    pass_through_kwargs = dict(kwargs)
    pass_through_kwargs['prefix'] = prefix
    pass_through_kwargs['parsed_args'] = parsed_args

    # Complete package names
    completions = list(package_name_completer(**pass_through_kwargs))

    def is_launch_file_or_dir(path):
        return is_launch_file(path) or os.path.isdir(path)

    # Complete paths to launch files
    try:
        completions.extend(filter(is_launch_file_or_dir, FilesCompleter()(**pass_through_kwargs)))
    except NameError:
        # argcomplete is optional
        pass

    return completions


class LaunchCommand(CommandExtension):
    """Run a launch file."""

    def add_arguments(self, parser, cli_name):
        """Add arguments to argparse."""
        parser.add_argument(
            '-n', '--noninteractive', default=not sys.stdin.isatty(), action='store_true',
            help=('Run the launch system non-interactively, with no terminal associated. '
                  'In this mode, launch always sends SIGINT to its processes when shutting '
                  'down, which is needed when launch is started or signaled by another '
                  'program, e.g. a script sending SIGINT to only the launch process. '
                  'This is the default when stdin is not a terminal.'))
        parser.add_argument(
            '-d', '--debug', default=False, action='store_true',
            help='Put the launch system in debug mode, provides more verbose output.')
        command_group = parser.add_mutually_exclusive_group()
        command_group.add_argument(
            '-p', '--print', '--print-description', default=False, action='store_true',
            help='Print the launch description to the console without launching it.')
        command_group.add_argument(
            '-s', '--show-args', '--show-arguments', default=False, action='store_true',
            help='Show arguments that may be given to the launch file.')
        parser.add_argument(
            '-a', '--show-all-subprocesses-output', default=False, action='store_true',
            help=("Show all launched subprocesses' output by overriding their output"
                  ' configuration using the OVERRIDE_LAUNCH_PROCESS_OUTPUT envvar.')
        )
        parser.add_argument(
            '-f', '--log-file-name', type=str, default='launch',
            help='Name of the log file (postfixed with .log automatically if not provided).')
        parser.add_argument(
            '--launch-prefix', '--prefix',
            help='Prefix command, which should go before all executables. '
                 'Command must be wrapped in quotes if it contains spaces '
                 "(e.g. --launch-prefix 'xterm -e gdb -ex run --args')."
        )
        parser.add_argument(
            '--launch-prefix-filter', '--prefix-filter',
            help=('Regex pattern for filtering which executables the --launch-prefix is applied '
                  'to by matching the executable name.')
        )
        arg = parser.add_argument(
            'package_name',
            help='Name of the ROS package which contains the launch file')
        arg.completer = package_name_or_launch_file_completer
        arg = parser.add_argument(
            'launch_file_name',
            # TODO(wjwwood) make this not optional when full launch path is supported.
            nargs='?',
            help='Name of the launch file')
        arg.completer = LaunchFileNameCompleter()
        arg = parser.add_argument(
            'launch_arguments',
            nargs='*',
            help="Arguments to the launch file; '<name>:=<value>' (for duplicates, last one wins)")
        arg.completer = SuppressCompleterWorkaround()

        self._option_extensions = get_option_extensions()
        for name in sorted(self._option_extensions.keys()):
            self._option_extensions[name].add_arguments(parser, cli_name)

    def main(self, *, parser, args):
        """Entry point for CLI program."""
        path = None
        launch_arguments = []
        if os.path.isfile(args.package_name):
            # Single file mode: the first argument is the path to a launch file.
            path = args.package_name
            if args.launch_file_name is not None:
                # Since in single file mode, the "launch file" argument is
                # actually part of the launch arguments, if set.
                launch_arguments.append(args.launch_file_name)
        else:
            # Package mode: the first argument is a package name.
            path = get_launch_file_path_from_package(
                args.package_name, args.launch_file_name)
        launch_arguments.extend(args.launch_arguments)

        if args.launch_prefix is None and args.launch_prefix_filter is not None:
            raise RuntimeError(
                '--launch-prefix must be specified if --launch-prefix-filter is provided')

        if args.show_all_subprocesses_output:
            os.environ['OVERRIDE_LAUNCH_PROCESS_OUTPUT'] = 'both'
        if args.print:
            return print_a_launch_file(launch_file_path=path)
        elif args.show_args:
            return print_arguments_of_launch_file(launch_file_path=path)
        else:
            return launch_a_launch_file(
                launch_file_path=path,
                launch_file_arguments=launch_arguments,
                noninteractive=args.noninteractive,
                args=args,
                option_extensions=self._option_extensions,
                debug=args.debug
            )
