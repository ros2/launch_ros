Reference
=========

All the actions, substitutions and descriptions of ``launch_ros``, with the names used in XML and YAML launch files.
The links lead to the API documentation, which lists every argument.
Attributes in XML and YAML mostly have the same names as the arguments in Python.
These are the exceptions:

- ``Node``, ``LifecycleNode`` and ``ComposableNodeContainer``: ``pkg``, ``exec``, ``args`` and ``ros_args`` instead of ``package``, ``executable``, ``arguments`` and ``ros_arguments``.
- ``Node`` and ``ComposableNode``: ``<remap from="..." to="..."/>`` and ``<param .../>`` children instead of ``remappings`` and ``parameters``.
- ``ComposableNode``: ``pkg`` instead of ``package``, and ``<extra_arg name="..." value="..."/>`` children instead of ``extra_arguments``.
- ``ComposableNodeContainer`` and ``LoadComposableNodes``: ``<composable_node>`` and ``<composable_lifecycle_node>`` children instead of ``composable_node_descriptions``.
- ``LoadComposableNodes``: ``target`` instead of ``target_container``.
- ``SetRemap``: ``from`` and ``to`` instead of ``src`` and ``dst``.
- ``RosTimer``: child actions instead of ``actions``.

For the actions and substitutions of ``launch`` itself (``group``, ``include``, ``arg``, ``$(var)``, ...), see the `launch reference <https://docs.ros.org/en/rolling/p/launch/user_docs/reference.html>`__.

Actions
-------

.. list-table::
   :header-rows: 1
   :widths: 30 30 40

   * - Python
     - XML / YAML
     - Description
   * - :class:`~launch_ros.actions.ComposableNodeContainer`
     - ``node_container``
     - Start a container with components.
   * - :class:`~launch_ros.actions.LifecycleNode`
     - ``lifecycle_node``
     - Start a lifecycle node.
   * - :class:`~launch_ros.actions.LifecycleTransition`
     - (Python only)
     - Request lifecycle transitions by node name.
   * - :class:`~launch_ros.actions.LoadComposableNodes`
     - ``load_composable_node``
     - Load components into a running container.
   * - :class:`~launch_ros.actions.Node`
     - ``node``
     - Start a ROS node.
   * - :class:`~launch_ros.actions.PushRosNamespace`
     - ``push_ros_namespace``
     - Prepend a namespace to the nodes in scope.
   * - :class:`~launch_ros.actions.RosTimer`
     - ``ros_timer``
     - Run actions after a period of ROS time.
   * - :class:`~launch_ros.actions.SetParameter`
     - ``set_parameter``
     - Set a parameter for the nodes in scope.
   * - :class:`~launch_ros.actions.SetParametersFromFile`
     - ``set_parameters_from_file``
     - Pass a parameter file to the nodes in scope.
   * - :class:`~launch_ros.actions.SetRemap`
     - ``set_remap``
     - Add a remapping rule for the nodes in scope.
   * - :class:`~launch_ros.actions.SetROSLogDir`
     - ``set_ros_log_dir``
     - Set the log directory in scope.
   * - :class:`~launch_ros.actions.SetUseSimTime`
     - ``set_use_sim_time``
     - Set ``use_sim_time`` for the nodes in scope.

``PushROSNamespace`` and ``ROSTimer`` are aliases of ``PushRosNamespace`` and ``RosTimer``.
In XML and YAML, ``push-ros-namespace`` is an alias of ``push_ros_namespace``.

Substitutions
-------------

.. list-table::
   :header-rows: 1
   :widths: 30 30 40

   * - Python
     - XML / YAML
     - Description
   * - :class:`~launch_ros.substitutions.AmentIndexResource`
     - ``ament-index-resource``
     - Path of a resource in the ament index.
   * - :class:`~launch_ros.substitutions.ExecutableInPackage`
     - ``exec-in-pkg``
     - Path of an executable in a package.
   * - :class:`~launch_ros.substitutions.FindPackagePrefix`
     - ``find-pkg-prefix``
     - Install prefix of a package.
   * - :class:`~launch_ros.substitutions.FindPackageShare`
     - ``find-pkg-share``
     - Share directory of a package.
   * - :class:`~launch_ros.substitutions.Parameter`
     - ``param``
     - Value of a parameter set with ``SetParameter``.

In XML and YAML, substitutions are written as ``$(name arg1 arg2 ...)``, e.g. ``$(find-pkg-share demo_nodes_cpp)``.

Descriptions
------------

Descriptions are not actions: they describe a component or a parameter, and are passed to an action.
In XML and YAML, ``composable_node`` and ``composable_lifecycle_node`` go inside ``node_container`` or ``load_composable_node``, and ``param`` goes inside ``node`` or ``composable_node``; the table lists the attributes ``param`` takes for each kind.

.. list-table::
   :header-rows: 1
   :widths: 30 30 40

   * - Python
     - XML / YAML
     - Description
   * - :class:`~launch_ros.descriptions.ComposableNode`
     - ``composable_node``
     - A component.
   * - :class:`~launch_ros.descriptions.ComposableLifecycleNode`
     - ``composable_lifecycle_node``
     - A lifecycle component.
   * - :class:`~launch_ros.descriptions.Parameter`
     - ``param name value``
     - A single parameter, name and value.
   * - :class:`~launch_ros.descriptions.ParameterFile`
     - ``param from``
     - A parameter file.
   * - :class:`~launch_ros.descriptions.ParameterValue`
     - ``param value type``
     - A parameter value with an explicit type.

Event handlers and events
-------------------------

These are used from Python launch files, with :class:`launch.actions.RegisterEventHandler` and :class:`launch.actions.EmitEvent`.

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Python
     - Description
   * - :class:`~launch_ros.event_handlers.OnStateTransition`
     - React to a state transition of a lifecycle node.

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Python
     - Description
   * - :class:`~launch_ros.events.lifecycle.ChangeState`
     - Request a transition of a lifecycle node.
   * - :class:`~launch_ros.events.lifecycle.StateTransition`
     - A lifecycle node changed its state.
