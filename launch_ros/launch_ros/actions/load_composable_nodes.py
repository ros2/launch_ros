# Copyright 2019 Open Source Robotics Foundation, Inc.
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

"""Module for the LoadComposableNodes action."""

from pathlib import Path
import threading
import time

from typing import List
from typing import Optional
from typing import Text
from typing import Union

import composition_interfaces.srv

from launch.action import Action
from launch.frontend import Entity
from launch.frontend import expose_action
from launch.frontend import Parser
from launch.launch_context import LaunchContext
import launch.logging
from launch.some_substitutions_type import SomeSubstitutionsType
from launch.some_substitutions_type import SomeSubstitutionsType_types_tuple
from launch.utilities import ensure_argument_type
from launch.utilities import is_a_subclass
from launch.utilities import normalize_to_list_of_substitutions
from launch.utilities import perform_substitutions
from launch.utilities import type_utils
from launch_ros.parameter_descriptions import ParameterFile

import lifecycle_msgs.msg

from .composable_node_container import ComposableNodeContainer
from .lifecycle_transition import LifecycleTransition

from ..descriptions import ComposableLifecycleNode
from ..descriptions import ComposableNode
from ..ros_adapters import get_ros_node
from ..utilities import add_node_name
from ..utilities import evaluate_parameters
from ..utilities import get_node_name_count
from ..utilities import make_namespace_absolute
from ..utilities import prefix_namespace
from ..utilities import to_parameters_list
from ..utilities.normalize_parameters import normalize_parameter_dict


@expose_action('load_composable_node')
class LoadComposableNodes(Action):
    """Action that loads composable ROS nodes into a running container."""

    def __init__(
        self,
        *,
        composable_node_descriptions: List[ComposableNode],
        target_container: Union[SomeSubstitutionsType, ComposableNodeContainer],
        response_timeout: Optional[float] = 60.0,
        **kwargs,
    ) -> None:
        """
        Construct a LoadComposableNodes action.

        The container node is expected to provide a `~/_container/load_node` service for
        loading purposes.
        Loading will be performed sequentially.
        When executed, this action will block until the container's load service is available.
        Make sure any LoadComposableNode action is executed only after its container processes
        has started.

        :param composable_node_descriptions: descriptions of composable nodes to be loaded
        :param target_container: the container to load the nodes into
        :param response_timeout: seconds to wait for the container to answer each load request
            before giving up on it, or None to wait indefinitely.
            The request is not re-sent, as the container may already have loaded the node.
        """
        ensure_argument_type(
            target_container,
            list(SomeSubstitutionsType_types_tuple) +
            [ComposableNodeContainer],
            'target_container',
            'LoadComposableNodes'
        )
        super().__init__(**kwargs)
        self.__composable_node_descriptions = composable_node_descriptions
        self.__target_container = target_container
        self.__response_timeout = response_timeout
        self.__final_target_container_name: Optional[Text] = None
        self.__logger = launch.logging.get_logger(__name__)

    @classmethod
    def parse(cls, entity: Entity, parser: Parser):
        """Parse load_composable_node."""
        _, kwargs = super().parse(entity, parser)

        kwargs['target_container'] = parser.parse_substitution(
            entity.get_attr('target', data_type=str))

        kwargs['composable_node_descriptions'] = []
        composable_nodes = entity.get_attr(
            'composable_node', data_type=List[Entity], optional=True) or []
        composable_lifecycle_nodes = entity.get_attr(
            'composable_lifecycle_node', data_type=List[Entity], optional=True) or []
        if not (bool(composable_nodes) or bool(composable_lifecycle_nodes)):
            raise RuntimeError(
                'Must provide at least one composable_node or composable_lifecycle_node'
            )

        for entity in composable_nodes:
            composable_node_cls, composable_node_kwargs = ComposableNode.parse(parser, entity)
            kwargs['composable_node_descriptions'].append(
                composable_node_cls(**composable_node_kwargs))
            entity.assert_entity_completely_parsed()

        for entity in composable_lifecycle_nodes:
            composable_node_cls, composable_node_kwargs = ComposableLifecycleNode.parse(
                parser, entity)
            kwargs['composable_node_descriptions'].append(
                composable_node_cls(**composable_node_kwargs))
            entity.assert_entity_completely_parsed()

        return cls, kwargs

    def _load_node(
        self,
        request: composition_interfaces.srv.LoadNode.Request,
        context: LaunchContext
    ) -> None:
        """
        Load node synchronously.

        :param request: service request to load a node
        :param context: current launch context
        """
        while not self.__rclpy_load_node_client.wait_for_service(timeout_sec=1.0):
            if context.is_shutdown:
                self.__logger.warning(
                    "Abandoning wait for the '{}' service, due to shutdown.".format(
                        self.__rclpy_load_node_client.srv_name
                    )
                )
                return

        # Asynchronously wait on service call so that we can periodically check for shutdown
        event = threading.Event()

        def unblock(future):
            event.set()

        self.__logger.debug(
            "Calling the '{}' service with request '{}'".format(
                self.__rclpy_load_node_client.srv_name, request
            )
        )

        response_future = self.__rclpy_load_node_client.call_async(request)
        response_future.add_done_callback(unblock)

        deadline = None if self.__response_timeout is None else \
            time.monotonic() + self.__response_timeout
        while not event.wait(1.0):
            if deadline is not None and time.monotonic() >= deadline:
                self.__logger.error(
                    "No response from the '{}' service after {} seconds, giving up on loading "
                    "node '{}' of type '{}' in container '{}'".format(
                        self.__rclpy_load_node_client.srv_name, self.__response_timeout,
                        request.node_name, request.plugin_name,
                        self.__final_target_container_name
                    )
                )
                response_future.cancel()
                return
            if context.is_shutdown:
                self.__logger.warning(
                    "Abandoning wait for the '{}' service response, due to shutdown.".format(
                        self.__rclpy_load_node_client.srv_name),
                )
                response_future.cancel()
                return

        # Get response
        if response_future.exception() is not None:
            raise response_future.exception()
        response = response_future.result()

        self.__logger.debug("Received response '{}'".format(response))

        node_name = response.full_node_name if response.full_node_name else request.node_name
        if response.success:
            if node_name is not None:
                add_node_name(context, node_name)
                node_name_count = get_node_name_count(context, node_name)
                if node_name_count > 1:
                    container_logger = launch.logging.get_logger(
                        self.__final_target_container_name
                    )
                    container_logger.warning(
                        'there are now at least {} nodes with the name {} created within this '
                        'launch context'.format(node_name_count, node_name)
                    )
            self.__logger.info("Loaded node '{}' in container '{}'".format(
                response.full_node_name, self.__final_target_container_name
            ))
        else:
            self.__logger.error(
                "Failed to load node '{}' of type '{}' in container '{}': {}".format(
                    node_name, request.plugin_name, self.__final_target_container_name,
                    response.error_message
                )
            )

    def _load_in_sequence(
        self,
        load_node_requests: List[composition_interfaces.srv.LoadNode.Request],
        context: LaunchContext
    ) -> None:
        """
        Load composable nodes sequentially.

        :param load_node_requests: a list of LoadNode service requests to execute
        :param context: current launch context
        """
        next_load_node_request = load_node_requests[0]
        load_node_requests = load_node_requests[1:]
        self._load_node(next_load_node_request, context)
        if len(load_node_requests) > 0:
            context.add_completion_future(
                context.asyncio_loop.run_in_executor(
                    None, self._load_in_sequence, load_node_requests, context
                )
            )

    def execute(
        self,
        context: LaunchContext
    ) -> Optional[List[Action]]:
        """Execute the action."""
        from launch_ros.utilities.dump_params import get_dump_params_collector
        from launch_ros.utilities.dump_params import is_dump_params_mode
        from launch_ros.utilities.dump_params import resolve_node_fqn

        # Dump-params: resolve load requests and record parameters without talking to a
        # container. Keep this path separate so the normal execute body stays unchanged.
        if is_dump_params_mode(context):
            collector = get_dump_params_collector(context)
            assert collector is not None
            for node_description in self.__composable_node_descriptions:
                request = get_composable_node_load_request(node_description, context)
                if request is None:
                    continue
                # The component manager passes the request's remap rules first, then
                # __node / __ns from the request, and rcl uses the first match.
                ros_args = [('-r', rule) for rule in request.remap_rules]
                if request.node_name:
                    ros_args.append(('-r', '__node:=' + request.node_name))
                if request.node_namespace:
                    ros_args.append(('-r', '__ns:=' + request.node_namespace))
                fqn = resolve_node_fqn(ros_args)
                if fqn is None:
                    collector.warn(
                        'skipped composable node without a name '
                        '(plugin={})'.format(request.plugin_name))
                    continue
                params = {}
                for parameter_msg in request.parameters:
                    name = parameter_msg.name
                    value = _parameter_value_from_msg(parameter_msg.value)
                    params[name] = value
                collector.add_node(fqn, params)
            return None

        # resolve target container node name

        if is_a_subclass(self.__target_container, ComposableNodeContainer):
            self.__final_target_container_name = self.__target_container.node_name
        elif isinstance(self.__target_container, SomeSubstitutionsType_types_tuple):
            subs = normalize_to_list_of_substitutions(self.__target_container)
            self.__final_target_container_name = perform_substitutions(
                context, subs)
        else:
            self.__logger.error(
                'target container is neither a ComposableNodeContainer nor a SubstitutionType')
            return

        # Create a client to load nodes in the target container.
        self.__rclpy_load_node_client = get_ros_node(context).create_client(
            composition_interfaces.srv.LoadNode, '{}/_container/load_node'.format(
                self.__final_target_container_name
            )
        )

        # Generate load requests before execute() exits to avoid race with context changing
        # due to scope change (e.g. if loading nodes from within a GroupAction).
        load_node_requests = []
        autostart_actions = []
        for node_description in self.__composable_node_descriptions:
            request = get_composable_node_load_request(node_description, context)
            # The request can be None if the node description's condition evaluates to False
            if request is not None:
                load_node_requests.append(request)

            # If autostart is enabled, transition to the 'active' state.
            if hasattr(node_description, 'node_autostart') and \
               type_utils.perform_typed_substitution(
                    context, node_description.node_autostart, bool):
                node_namespace = request.node_namespace
                if node_namespace[-1] != '/':
                    node_namespace += '/'
                complete_node_name = node_namespace + request.node_name
                if not complete_node_name.startswith('/'):
                    complete_node_name = '/' + complete_node_name
                self.__logger.info(
                    'Autostart enabled for requested lifecycle node {}'.format(complete_node_name))
                node_description.init_lifecycle_event_manager(context)
                autostart_actions.append(
                    LifecycleTransition(
                        lifecycle_node_names=[complete_node_name],
                        transition_ids=[lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE,
                                        lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE]
                    ))

        if load_node_requests:
            context.add_completion_future(
                context.asyncio_loop.run_in_executor(
                    None, self._load_in_sequence, load_node_requests, context
                )
            )

        load_actions = super().execute(context)
        if load_actions is not None and len(autostart_actions) != 0:
            return load_actions + autostart_actions
        if load_actions is not None:
            return load_actions
        if len(autostart_actions) != 0:
            return autostart_actions


def _parameter_value_from_msg(value_msg):
    """Convert an rcl_interfaces/ParameterValue message into a YAML-safe Python value."""
    # from_parameter_msg() keeps integer and double arrays as array.array, which
    # yaml.safe_dump() cannot represent. parameter_value_to_python() returns lists.
    from rclpy.parameter import parameter_value_to_python
    return parameter_value_to_python(value_msg)


def get_composable_node_load_request(
    composable_node_description: ComposableNode,
    context: LaunchContext
):
    """Get the request that will be sent to the composable node container."""
    if composable_node_description.condition() is not None:
        if not composable_node_description.condition().evaluate(context):
            # Return no request if the node description's condition evaluates to False
            return None

    request = composition_interfaces.srv.LoadNode.Request()
    request.package_name = perform_substitutions(
        context, composable_node_description.package
    )
    request.plugin_name = perform_substitutions(
        context, composable_node_description.node_plugin
    )
    if composable_node_description.node_name is not None:
        request.node_name = perform_substitutions(
            context, composable_node_description.node_name
        )
    expanded_ns = composable_node_description.node_namespace
    if expanded_ns is not None:
        expanded_ns = perform_substitutions(context, expanded_ns)
    base_ns = context.launch_configurations.get('ros_namespace', None)
    combined_ns = make_namespace_absolute(prefix_namespace(base_ns, expanded_ns))
    if combined_ns is not None:
        request.node_namespace = combined_ns
    # request.log_level = perform_substitutions(context, node_description.log_level)
    remappings = []
    global_remaps = context.launch_configurations.get('ros_remaps', None)
    if global_remaps:
        remappings.extend([f'{src}:={dst}' for src, dst in global_remaps])
    if composable_node_description.remappings:
        remappings.extend([
            f'{perform_substitutions(context, src)}:={perform_substitutions(context, dst)}'
            for src, dst in composable_node_description.remappings
        ])
    if remappings:
        request.remap_rules = remappings
    params_container = context.launch_configurations.get('global_params', None)
    parameters = []
    if params_container is not None:
        for param in params_container:
            if isinstance(param, tuple):
                subs = normalize_parameter_dict({param[0]: param[1]})
                parameters.append(subs)
            else:
                param_file_path = Path(param).resolve()
                assert param_file_path.is_file()
                subs = ParameterFile(param_file_path)
                parameters.append(subs)
    if composable_node_description.parameters is not None:
        parameters.extend(list(composable_node_description.parameters))
    if parameters:
        request.parameters = [
            param.to_parameter_msg() for param in to_parameters_list(
                context, request.node_name, combined_ns,
                evaluate_parameters(
                    context, parameters
                )
            )
        ]

    if composable_node_description.extra_arguments is not None:
        request.extra_arguments = [
            param.to_parameter_msg() for param in to_parameters_list(
                context, request.node_name, combined_ns,
                evaluate_parameters(
                    context, composable_node_description.extra_arguments
                )
            )
        ]
    return request
