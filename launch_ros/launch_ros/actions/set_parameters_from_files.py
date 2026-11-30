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

"""Module for the `SetParametersFromFiles` action."""

from typing import List

from launch import Action
from launch.frontend import Entity
from launch.frontend import expose_action
from launch.frontend import Parser
from launch.launch_context import LaunchContext
from launch.some_substitutions_type import SomeSubstitutionsType
from launch.utilities import normalize_to_list_of_substitutions
from launch.utilities import perform_substitutions


@expose_action('set_parameters_from_files')
class SetParametersFromFiles(Action):
    """
    Action that sets parameters for all nodes in scope based on given yaml files.

    This is the multiple-file counterpart of :class:`SetParametersFromFile`.
    The files are applied in the order they are given, so that parameters in
    later files override parameters in earlier files. This mirrors the
    overriding behaviour that :class:`Node` already implements when it is
    passed several parameter files, which is useful for hierarchical yaml
    configurations.

    For example:

    .. code-block:: python

        LaunchDescription([
            ...,
            GroupAction(
                actions = [
                    ...,
                    SetParametersFromFiles(
                        ['path/to/base.yaml', 'path/to/override.yaml']),
                    ...,
                    Node(...),  # the params will be passed to this node
                    ...,
                ]
            ),
            Node(...),  # here it won't be passed, as it's not in the same scope
            ...
        ])

    .. code-block:: xml

        <launch>
            <group>
                <set_parameters_from_files>
                    <file name='/path/to/base.yaml'/>
                    <file name='/path/to/override.yaml'/>
                </set_parameters_from_files>
                <node .../>  <!-- Node in scope, params will be passed -->
            </group>
            <node .../>  <!-- Node not in scope, params won't be passed -->
        </launch>
    """

    def __init__(
        self,
        filenames: List[SomeSubstitutionsType],
        **kwargs
    ) -> None:
        """Create a SetParametersFromFiles action."""
        super().__init__(**kwargs)
        if not isinstance(filenames, (list, tuple)):
            raise TypeError(
                'filenames must be a list of substitutions, got {}'.format(type(filenames)))
        self._input_files = [
            normalize_to_list_of_substitutions(filename) for filename in filenames
        ]

    @classmethod
    def parse(cls, entity: Entity, parser: Parser):
        """Return `SetParametersFromFiles` action and kwargs for constructing it."""
        _, kwargs = super().parse(entity, parser)
        file_names = []
        for child in entity.children:
            if child.tag_name != 'file':
                parser.parse_action(child)
                continue
            file_names.append(parser.parse_substitution(child.get_attr('name')))
        kwargs['filenames'] = file_names
        return cls, kwargs

    def execute(self, context: LaunchContext):
        """Execute the action."""
        filenames = [
            perform_substitutions(context, input_file)
            for input_file in self._input_files
        ]
        global_param_list = context.launch_configurations.get('global_params', [])
        global_param_list.extend(filenames)
        context.launch_configurations['global_params'] = global_param_list