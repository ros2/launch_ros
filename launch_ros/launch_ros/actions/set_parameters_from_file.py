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

"""Module for the `SetParametersFromFile` action."""

from typing import List
from typing import Union

from launch import Action
from launch.frontend import Entity
from launch.frontend import expose_action
from launch.frontend import Parser
from launch.launch_context import LaunchContext
from launch.some_substitutions_type import SomeSubstitutionsType
from launch.substitution import Substitution
from launch.utilities import normalize_to_list_of_substitutions
from launch.utilities import perform_substitutions
from launch.utilities.type_utils import normalize_typed_substitution
from launch.utilities.type_utils import perform_typed_substitution

from ..descriptions import ParameterFile


@expose_action('set_parameters_from_file')
class SetParametersFromFile(Action):
    """
    Action that sets parameters for all nodes in scope based on a given yaml file.

    For example:

    .. code-block:: python

        LaunchDescription([
            ...,
            GroupAction(
                actions = [
                    ...,
                    SetParametersFromFile('path/to/file.yaml'),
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
                <set_parameters_from_file filename='/path/to/file.yaml' allow_substs='true'/>
                <node .../>  <!-- Node in scope, params will be passed -->
            </group>
            <node .../>  <!-- Node not in scope, params won't be passed -->
        </launch>
    """

    def __init__(
        self,
        filename: SomeSubstitutionsType,
        allow_substs: Union[bool, SomeSubstitutionsType] = False,
        **kwargs
    ) -> None:
        """
        Create a SetParametersFromFile action.

        :param filename: Path to the yaml parameter file.
        :param allow_substs: Whether to expand launch substitutions inside the parameter file.
        """
        super().__init__(**kwargs)
        self._param_files: List[ParameterFile] = []
        self._input_file = normalize_to_list_of_substitutions(filename)
        self._allow_substs = normalize_typed_substitution(allow_substs, bool)

    @classmethod
    def parse(cls, entity: Entity, parser: Parser):
        """Return `SetParametersFromFile` action and kwargs for constructing it."""
        _, kwargs = super().parse(entity, parser)
        kwargs['filename'] = parser.parse_substitution(entity.get_attr('filename'))
        allow_substs = entity.get_attr(
            'allow_substs', data_type=bool, optional=True, can_be_str=True)
        if allow_substs is not None:
            kwargs['allow_substs'] = parser.parse_if_substitutions(allow_substs)
        return cls, kwargs

    @property
    def filename(self) -> List[Substitution]:
        """Getter for filename."""
        return self._input_file

    @property
    def allow_substs(self) -> Union[bool, List[Substitution]]:
        """Getter for allow_substs."""
        return self._allow_substs

    def cleanup(self) -> None:
        """Delete temporary parameter files created during substitution expansion."""
        for param_file in self._param_files:
            param_file.cleanup()
        self._param_files.clear()

    def execute(self, context: LaunchContext):
        """Execute the action."""
        filename = perform_substitutions(context, self._input_file)
        if perform_typed_substitution(context, self._allow_substs, bool):
            param_file = ParameterFile(filename, allow_substs=True)
            filename = str(param_file.evaluate(context))
            self._param_files.append(param_file)
        global_param_list = context.launch_configurations.get('global_params', [])
        global_param_list.append(filename)
        context.launch_configurations['global_params'] = global_param_list
