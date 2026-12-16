Tutorials
=========

Each tutorial is a self-contained launch file that you can save and run with ``ros2 launch``.
They use nodes from ``demo_nodes_cpp``, ``composition`` and ``lifecycle``, which are part of a desktop installation of ROS 2.
Most examples are shown in Python and XML; YAML uses the same names as XML (see :doc:`reference`).

.. contents::
   :local:
   :depth: 1

Configuring a node
------------------

:class:`launch_ros.actions.Node` takes the name, namespace, remappings and parameters of the node.
Create ``config/blackboard.yaml`` next to the launch file:

.. code-block:: yaml

   /**:
     ros__parameters:
       robot_name: from_file
       max_speed: 1.5

``node_config.launch.py``:

.. code-block:: python

   from launch import LaunchDescription
   from launch.substitutions import PathJoinSubstitution, ThisLaunchFileDir
   from launch_ros.actions import Node


   def generate_launch_description():
       return LaunchDescription([
           Node(
               package='demo_nodes_cpp', executable='talker',
               name='my_talker', namespace='robot1',
               remappings=[('chatter', 'news')]),
           Node(
               package='demo_nodes_cpp', executable='parameter_blackboard',
               name='blackboard', namespace='robot1',
               parameters=[
                   PathJoinSubstitution([ThisLaunchFileDir(), 'config', 'blackboard.yaml']),
                   {'robot_name': 'from_launch', 'wheels': 4},
               ],
               ros_arguments=['--log-level', 'warn']),
       ])

``node_config.launch.xml``:

.. code-block:: xml

   <launch>
     <node pkg="demo_nodes_cpp" exec="talker" name="my_talker" namespace="robot1">
       <remap from="chatter" to="news"/>
     </node>
     <node pkg="demo_nodes_cpp" exec="parameter_blackboard" name="blackboard" namespace="robot1"
           ros_args="--log-level warn">
       <param from="$(dirname)/config/blackboard.yaml"/>
       <param name="robot_name" value="from_launch"/>
       <param name="wheels" value="4"/>
     </node>
   </launch>

``node_config.launch.yaml``:

.. code-block:: yaml

   launch:
   - node:
       pkg: demo_nodes_cpp
       exec: talker
       name: my_talker
       namespace: robot1
       remap:
       - from: chatter
         to: news
   - node:
       pkg: demo_nodes_cpp
       exec: parameter_blackboard
       name: blackboard
       namespace: robot1
       ros_args: --log-level warn
       param:
       - from: $(dirname)/config/blackboard.yaml
       - name: robot_name
         value: from_launch
       - name: wheels
         value: 4

Run it, and in another terminal check the result:

.. code-block:: console

   $ ros2 launch node_config.launch.py

.. code-block:: console

   $ ros2 node list
   /robot1/blackboard
   /robot1/my_talker
   $ ros2 topic list | grep news
   /robot1/news
   $ ros2 param get /robot1/blackboard robot_name
   String value is: from_launch
   $ ros2 param get /robot1/blackboard max_speed
   Double value is: 1.5
   $ ros2 param get /robot1/blackboard wheels
   Integer value is: 4

- ``name`` and ``namespace`` replace the name and namespace set in the code of the node.
  A relative namespace, like ``robot1``, is added to the namespace of the enclosing scope (see the next tutorial); an absolute one, like ``/robot1``, is used as is.
- ``remappings`` is a list of ``(from, to)`` pairs. ``chatter`` is relative, so it is remapped inside the namespace of the node.
- ``parameters`` is a list of YAML files and dictionaries, applied in order: ``robot_name`` from the dictionary wins over the one in the file.
- ``ros_arguments`` are passed after ``--ros-args``, here to set the log level. Non-ROS arguments go in ``arguments``.

All of this becomes the command line of the node:

.. figure:: images/node_command_line.png
   :alt: The fields of a Node action turned into --ros-args arguments of the process

   How a ``Node`` action becomes a command line.

.. code-block:: text

   <prefix>/lib/demo_nodes_cpp/talker --ros-args -r __node:=my_talker -r __ns:=/robot1 -r chatter:=news
   <prefix>/lib/demo_nodes_cpp/parameter_blackboard --ros-args --log-level warn --ros-args -r __node:=blackboard -r __ns:=/robot1 --params-file <dir>/config/blackboard.yaml --params-file /tmp/launch_params_xxxx

The dictionary parameters are written to a temporary YAML file for the node:

.. code-block:: yaml

   "/robot1/blackboard":
     "ros__parameters":
       "robot_name": "from_launch"
       "wheels": 4

Namespaces, remappings and parameters for a group
-------------------------------------------------

Instead of repeating the namespace, remappings or parameters in each node, set them for a whole scope:

- :class:`launch_ros.actions.PushRosNamespace` prepends a namespace to the nodes that follow.
- :class:`launch_ros.actions.SetRemap` adds a remapping rule.
- :class:`launch_ros.actions.SetParameter` and :class:`launch_ros.actions.SetParametersFromFile` add parameters.

They apply to the nodes that come after them, until the end of the enclosing :class:`launch.actions.GroupAction` (or of the launch file, if they are not in a group).

``scoped.launch.py``:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import GroupAction
   from launch_ros.actions import Node, PushRosNamespace, SetParameter, SetRemap


   def generate_launch_description():
       return LaunchDescription([
           SetParameter(name='use_sim_time', value=True),
           GroupAction([
               PushRosNamespace('robot1'),
               SetRemap(src='chatter', dst='news'),
               SetParameter(name='robot_name', value='r1'),
               Node(package='demo_nodes_cpp', executable='talker'),
               Node(package='demo_nodes_cpp', executable='parameter_blackboard'),
           ]),
           Node(package='demo_nodes_cpp', executable='listener'),
       ])

``scoped.launch.xml``:

.. code-block:: xml

   <launch>
     <set_parameter name="use_sim_time" value="true"/>
     <group>
       <push_ros_namespace namespace="robot1"/>
       <set_remap from="chatter" to="news"/>
       <set_parameter name="robot_name" value="r1"/>
       <node pkg="demo_nodes_cpp" exec="talker"/>
       <node pkg="demo_nodes_cpp" exec="parameter_blackboard"/>
     </group>
     <node pkg="demo_nodes_cpp" exec="listener"/>
   </launch>

``scoped.launch.yaml``:

.. code-block:: yaml

   launch:
   - set_parameter:
       name: use_sim_time
       value: "true"
   - group:
       children:
       - push_ros_namespace:
           namespace: robot1
       - set_remap:
           from: chatter
           to: news
       - set_parameter:
           name: robot_name
           value: r1
       - node:
           pkg: demo_nodes_cpp
           exec: talker
       - node:
           pkg: demo_nodes_cpp
           exec: parameter_blackboard
   - node:
       pkg: demo_nodes_cpp
       exec: listener

.. figure:: images/scoping.png
   :alt: SetParameter at the top level applies to every node; the namespace, remap and parameter set inside the group only apply to the nodes in the group

   What each node receives.

.. code-block:: console

   $ ros2 node list
   /listener
   /robot1/parameter_blackboard
   /robot1/talker
   $ ros2 topic list | grep -E "news|chatter"
   /chatter
   /robot1/news
   $ ros2 param get /robot1/parameter_blackboard robot_name
   String value is: r1
   $ ros2 param get /listener use_sim_time
   Boolean value is: True

The ``listener`` is outside the group, so it stays in the root namespace and keeps listening on ``/chatter``; in this example it gets no messages.

The same works for included launch files: a ``PushRosNamespace`` before an include puts all the nodes of the included file in that namespace, as shown in `Finding packages and including launch files`_.

Parameters
----------

Parameters can come from dictionaries, YAML files, and launch-wide settings.
Create ``config/global.yaml``:

.. code-block:: yaml

   /**:
     ros__parameters:
       from_global_file: true

and ``config/templated.yaml``, which uses substitutions:

.. code-block:: yaml

   /**:
     ros__parameters:
       robot_name: $(var robot)
       frame: $(var robot)/base_link

``params.launch.py``:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import DeclareLaunchArgument, LogInfo
   from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, ThisLaunchFileDir
   from launch_ros.actions import Node, SetParameter, SetParametersFromFile
   from launch_ros.descriptions import ParameterFile, ParameterValue
   from launch_ros.substitutions import Parameter


   def generate_launch_description():
       config = PathJoinSubstitution([ThisLaunchFileDir(), 'config'])
       return LaunchDescription([
           DeclareLaunchArgument('robot', default_value='r2'),
           DeclareLaunchArgument('id', default_value='007'),
           SetParameter(name='max_speed', value=2.0),
           SetParametersFromFile(PathJoinSubstitution([config, 'global.yaml'])),
           LogInfo(msg=['max_speed for every node: ', Parameter('max_speed')]),
           Node(
               package='demo_nodes_cpp', executable='parameter_blackboard',
               parameters=[
                   ParameterFile(PathJoinSubstitution([config, 'templated.yaml']),
                                 allow_substs=True),
                   {
                       'id_as_int': LaunchConfiguration('id'),
                       'id_as_string': ParameterValue(LaunchConfiguration('id'), value_type=str),
                       'wheel_ids': [1, 2, 3, 4],
                   },
               ]),
       ])

``params.launch.xml``:

.. code-block:: xml

   <launch>
     <arg name="robot" default="r2"/>
     <arg name="id" default="007"/>
     <set_parameter name="max_speed" value="2.0"/>
     <set_parameters_from_file filename="$(dirname)/config/global.yaml"/>
     <log_info message="max_speed for every node: $(param max_speed)"/>
     <node pkg="demo_nodes_cpp" exec="parameter_blackboard">
       <param from="$(dirname)/config/templated.yaml" allow_substs="true"/>
       <param name="id_as_int" value="$(var id)"/>
       <param name="id_as_string" value="$(var id)" type="str"/>
       <param name="wheel_ids" value="[1, 2, 3, 4]"/>
     </node>
   </launch>

.. code-block:: console

   $ ros2 launch params.launch.py
   [INFO] [launch.user]: max_speed for every node: 2.0
   ...

.. code-block:: console

   $ ros2 param get /parameter_blackboard from_global_file
   Boolean value is: True
   $ ros2 param get /parameter_blackboard frame
   String value is: r2/base_link
   $ ros2 param get /parameter_blackboard id_as_int
   Integer value is: 7
   $ ros2 param get /parameter_blackboard id_as_string
   String value is: 007
   $ ros2 param get /parameter_blackboard wheel_ids
   Integer values are: [1, 2, 3, 4]

- Values given as strings, including launch arguments, are parsed as YAML, so ``007`` becomes the integer ``7``.
  Use :class:`launch_ros.descriptions.ParameterValue` with ``value_type=str`` (``type="str"`` in XML) to keep it as a string.
- :class:`launch_ros.descriptions.ParameterFile` with ``allow_substs=True`` replaces substitutions like ``$(var robot)`` inside the YAML file before passing it to the node.
- :class:`launch_ros.actions.SetParametersFromFile` passes a file to every node in scope, like ``SetParameter`` does for a single parameter.
- The :class:`launch_ros.substitutions.Parameter` substitution, ``$(param name)``, reads a value set with ``SetParameter``.
  If the parameter was not set, launch fails with ``parameter 'max_speed' not found``; ``$(param max_speed 1.0)`` gives a default value instead.

Parameters given to a node apply on top of the ones set for its scope, in order, so the node can override them.

Finding packages and including launch files
-------------------------------------------

Substitutions find files in installed packages, so launch files don't depend on where things are installed:

- :class:`launch_ros.substitutions.FindPackageShare` (``$(find-pkg-share pkg)``): the share directory of a package, where launch and config files are installed.
- :class:`launch_ros.substitutions.FindPackagePrefix` (``$(find-pkg-prefix pkg)``): the install prefix of a package.
- :class:`launch_ros.substitutions.ExecutableInPackage` (``$(exec-in-pkg exe pkg)``): the path to an executable.

``include_pkg.launch.py`` includes the talker/listener launch file installed by ``demo_nodes_cpp``, inside a namespace:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import GroupAction, IncludeLaunchDescription, LogInfo
   from launch.substitutions import PathJoinSubstitution
   from launch_ros.actions import PushRosNamespace
   from launch_ros.substitutions import ExecutableInPackage, FindPackagePrefix, FindPackageShare


   def generate_launch_description():
       talker_listener = PathJoinSubstitution([
           FindPackageShare('demo_nodes_cpp'), 'launch', 'topics', 'talker_listener_launch.py'])
       return LaunchDescription([
           LogInfo(msg=['share: ', FindPackageShare('demo_nodes_cpp')]),
           LogInfo(msg=['prefix: ', FindPackagePrefix('demo_nodes_cpp')]),
           LogInfo(msg=['talker: ', ExecutableInPackage('talker', 'demo_nodes_cpp')]),
           GroupAction([
               PushRosNamespace('robot1'),
               IncludeLaunchDescription(talker_listener),
           ]),
       ])

``include_pkg.launch.xml``:

.. code-block:: xml

   <launch>
     <log_info message="share: $(find-pkg-share demo_nodes_cpp)"/>
     <log_info message="prefix: $(find-pkg-prefix demo_nodes_cpp)"/>
     <log_info message="talker: $(exec-in-pkg talker demo_nodes_cpp)"/>
     <group>
       <push_ros_namespace namespace="robot1"/>
       <include file="$(find-pkg-share demo_nodes_cpp)/launch/topics/talker_listener_launch.xml"/>
     </group>
   </launch>

.. code-block:: console

   $ ros2 launch include_pkg.launch.py
   [INFO] [launch.user]: share: <prefix>/share/demo_nodes_cpp
   [INFO] [launch.user]: prefix: <prefix>
   [INFO] [launch.user]: talker: <prefix>/lib/demo_nodes_cpp/talker
   ...

.. code-block:: console

   $ ros2 node list
   /robot1/listener
   /robot1/talker

Composable nodes
----------------

Composable nodes (components) are loaded into a container process instead of running in their own process, so nodes in the same container can exchange messages without serialization (intra-process communication).

- :class:`launch_ros.actions.ComposableNodeContainer` starts a container, e.g. ``component_container`` from ``rclcpp_components``, and loads the given components into it.
- :class:`launch_ros.actions.LoadComposableNodes` loads components into a container that is already running, started by this or another launch file.
- :class:`launch_ros.descriptions.ComposableNode` describes each component: package, plugin class, name, namespace, parameters, remappings and ``extra_arguments`` such as ``use_intra_process_comms``.

``composition.launch.py`` starts a container with the talker, and loads the listener two seconds later:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import TimerAction
   from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
   from launch_ros.descriptions import ComposableNode


   def generate_launch_description():
       container = ComposableNodeContainer(
           name='my_container', namespace='',
           package='rclcpp_components', executable='component_container',
           composable_node_descriptions=[
               ComposableNode(
                   package='composition', plugin='composition::Talker', name='talker',
                   remappings=[('chatter', 'news')],
                   extra_arguments=[{'use_intra_process_comms': True}]),
           ],
           output='screen')
       load_listener = LoadComposableNodes(
           target_container='/my_container',
           composable_node_descriptions=[
               ComposableNode(
                   package='composition', plugin='composition::Listener', name='listener',
                   remappings=[('chatter', 'news')],
                   extra_arguments=[{'use_intra_process_comms': True}]),
           ])
       return LaunchDescription([
           container,
           TimerAction(period=2.0, actions=[load_listener]),
       ])

``composition.launch.xml``:

.. code-block:: xml

   <launch>
     <node_container pkg="rclcpp_components" exec="component_container"
                     name="my_container" namespace="" output="screen">
       <composable_node pkg="composition" plugin="composition::Talker" name="talker">
         <remap from="chatter" to="news"/>
         <extra_arg name="use_intra_process_comms" value="true"/>
       </composable_node>
     </node_container>
     <timer period="2.0">
       <load_composable_node target="/my_container">
         <composable_node pkg="composition" plugin="composition::Listener" name="listener">
           <remap from="chatter" to="news"/>
           <extra_arg name="use_intra_process_comms" value="true"/>
         </composable_node>
       </load_composable_node>
     </timer>
   </launch>

.. code-block:: console

   $ ros2 launch composition.launch.py
   [INFO] [component_container-1]: process started with pid [...]
   [component_container-1] [INFO] [...] [my_container]: Load Library: <prefix>/lib/libtalker_component.so
   [component_container-1] [INFO] [...] [my_container]: Found class: rclcpp_components::NodeFactoryTemplate<composition::Talker>
   [component_container-1] [INFO] [...] [my_container]: Instantiate class: rclcpp_components::NodeFactoryTemplate<composition::Talker>
   [INFO] [launch_ros.actions.load_composable_nodes]: Loaded node '/talker' in container '/my_container'
   [component_container-1] [INFO] [...] [talker]: Publishing: 'Hello World: 1'
   ...
   [INFO] [launch_ros.actions.load_composable_nodes]: Loaded node '/listener' in container '/my_container'
   [component_container-1] [INFO] [...] [talker]: Publishing: 'Hello World: 2'
   [component_container-1] [INFO] [...] [listener]: I heard: [Hello World: 2]

.. code-block:: console

   $ ros2 component list
   /my_container
     1  /talker
     2  /listener

.. figure:: images/composition.png
   :alt: Both actions call the load_node service of the container, which creates the components inside the container process

   Components are loaded through the ``load_node`` service of the container.

Each component is loaded with a call to the ``~/_container/load_node`` service of the container.
``LoadComposableNodes`` waits for that service to appear, and then waits up to ``response_timeout`` seconds (60 by default) for each answer.
If the service is not there after a second, it logs that it is waiting, and keeps waiting until the service appears or launch is shut down:

.. code-block:: text

   [INFO] [launch_ros.actions.load_composable_nodes]: Waiting for the '/my_container/_container/load_node' service to load node 'listener' in container '/my_container'

``target_container`` is the full name of the container node, or the ``ComposableNodeContainer`` action itself when it is in the same launch file.

Lifecycle nodes
---------------

A `lifecycle (managed) node <https://design.ros2.org/articles/node_lifecycle.html>`__ starts in the ``unconfigured`` state and has to be configured and activated before it does its work.
:class:`launch_ros.actions.LifecycleNode` starts such a node; ``name`` and ``namespace`` are required, so that launch can find its lifecycle services.

The easiest way is ``autostart``, which configures and activates the node as soon as it starts.
``lifecycle_auto.launch.py``, with the talker and listener of the ``lifecycle`` package:

.. code-block:: python

   from launch import LaunchDescription
   from launch_ros.actions import LifecycleNode, Node


   def generate_launch_description():
       return LaunchDescription([
           LifecycleNode(
               package='lifecycle', executable='lifecycle_talker',
               name='lc_talker', namespace='', autostart=True, output='screen'),
           Node(package='lifecycle', executable='lifecycle_listener', output='screen'),
       ])

``lifecycle_auto.launch.xml``:

.. code-block:: xml

   <launch>
     <lifecycle_node pkg="lifecycle" exec="lifecycle_talker" name="lc_talker" namespace=""
                     autostart="true" output="screen"/>
     <node pkg="lifecycle" exec="lifecycle_listener" output="screen"/>
   </launch>

.. code-block:: console

   $ ros2 launch lifecycle_auto.launch.py
   ...
   [lifecycle_talker-1] [INFO] [...] [lc_talker]: on_configure() is called.
   [lifecycle_talker-1] [INFO] [...] [lc_talker]: on_activate() is called.
   ...

.. code-block:: console

   $ ros2 lifecycle get /lc_talker
   active [3]

For more control, emit :class:`launch_ros.events.lifecycle.ChangeState` events and react to state changes with :class:`launch_ros.event_handlers.OnStateTransition`.
``lifecycle_events.launch.py`` configures the talker when it starts, and activates it once it is ``inactive``:

.. code-block:: python

   import lifecycle_msgs.msg
   from launch import LaunchDescription
   from launch.actions import EmitEvent, LogInfo, RegisterEventHandler
   from launch.events import matches_action
   from launch_ros.actions import LifecycleNode
   from launch_ros.event_handlers import OnStateTransition
   from launch_ros.events.lifecycle import ChangeState


   def generate_launch_description():
       talker = LifecycleNode(
           package='lifecycle', executable='lifecycle_talker',
           name='lc_talker', namespace='', output='screen')
       configure = EmitEvent(event=ChangeState(
           lifecycle_node_matcher=matches_action(talker),
           transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE))
       activate = EmitEvent(event=ChangeState(
           lifecycle_node_matcher=matches_action(talker),
           transition_id=lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE))
       return LaunchDescription([
           RegisterEventHandler(OnStateTransition(
               target_lifecycle_node=talker, goal_state='inactive',
               entities=[LogInfo(msg='talker is configured, activating it'), activate])),
           RegisterEventHandler(OnStateTransition(
               target_lifecycle_node=talker, goal_state='active',
               entities=[LogInfo(msg='talker is active')])),
           talker,
           configure,
       ])

.. code-block:: console

   $ ros2 launch lifecycle_events.launch.py
   [INFO] [lifecycle_talker-1]: process started with pid [...]
   [lifecycle_talker-1] [INFO] [...] [lc_talker]: on_configure() is called.
   [INFO] [launch.user]: talker is configured, activating it
   [lifecycle_talker-1] [INFO] [...] [lc_talker]: on_activate() is called.
   [INFO] [launch.user]: talker is active

.. figure:: images/lifecycle.png
   :alt: Launch requests transitions through the change_state service, and receives the new states through the transition_event topic

   How launch drives a lifecycle node.

To trigger transitions by node name, for example on nodes started by another launch file, use :class:`launch_ros.actions.LifecycleTransition`.
``lifecycle_transition.launch.py``:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import TimerAction
   from launch_ros.actions import LifecycleNode, LifecycleTransition
   from lifecycle_msgs.msg import Transition


   def generate_launch_description():
       return LaunchDescription([
           LifecycleNode(
               package='lifecycle', executable='lifecycle_talker',
               name='lc_talker', namespace='', output='screen'),
           TimerAction(period=1.0, actions=[
               LifecycleTransition(
                   lifecycle_node_names=['/lc_talker'],
                   transition_ids=[Transition.TRANSITION_CONFIGURE,
                                   Transition.TRANSITION_ACTIVATE]),
           ]),
       ])

The transitions are requested in order, each one after the previous one has finished.

Simulated time, ROS timers and log directory
--------------------------------------------

:class:`launch_ros.actions.SetUseSimTime` sets the ``use_sim_time`` parameter of every node in scope, so they follow the time published on ``/clock``, e.g. by a simulator or by ``ros2 bag play --clock``.

:class:`launch_ros.actions.RosTimer` is like :class:`launch.actions.TimerAction`, but it counts ROS time instead of wall time.
With ``use_sim_time``, it follows ``/clock``.

To try it, this ``fast_clock.py`` publishes ``/clock`` ten times faster than real time:

.. code-block:: python

   import rclpy
   from rclpy.node import Node
   from rosgraph_msgs.msg import Clock

   rclpy.init()
   node = Node('fast_clock')
   pub = node.create_publisher(Clock, '/clock', 10)
   t = [0]
   def tick():
       t[0] += 100_000_000  # 0.1 s of simulated time every 10 ms: 10x real time
       pub.publish(Clock(clock=rclpy.time.Time(nanoseconds=t[0]).to_msg()))
   node.create_timer(0.01, tick)
   rclpy.spin(node)

``ros_timer.launch.py``:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import ExecuteProcess, LogInfo
   from launch_ros.actions import RosTimer, SetUseSimTime


   def generate_launch_description():
       return LaunchDescription([
           SetUseSimTime(True),
           ExecuteProcess(cmd=['python3', 'fast_clock.py']),
           RosTimer(period=20.0, actions=[LogInfo(msg='20 s of simulated time have passed')]),
       ])

``ros_timer.launch.xml``:

.. code-block:: xml

   <launch>
     <set_use_sim_time value="true"/>
     <executable cmd="python3 fast_clock.py"/>
     <ros_timer period="20.0">
       <log_info message="20 s of simulated time have passed"/>
     </ros_timer>
   </launch>

Run it from the directory that has ``fast_clock.py``.
The message appears after about two seconds of wall time, when ``/clock`` reaches 20 seconds:

.. code-block:: console

   $ ros2 launch ros_timer.launch.py
   [INFO] [python3-1]: process started with pid [...]
   [INFO] [launch.user]: 20 s of simulated time have passed

:class:`launch_ros.actions.SetROSLogDir` changes the directory where the nodes in scope write their log files.
A relative path is added to the current log directory (``ROS_LOG_DIR``, ``~/.ros/log`` by default).
``log_dir.launch.py``:

.. code-block:: python

   from launch import LaunchDescription
   from launch.actions import GroupAction
   from launch_ros.actions import Node, SetROSLogDir


   def generate_launch_description():
       return LaunchDescription([
           GroupAction([
               SetROSLogDir('my_logs'),
               Node(package='demo_nodes_cpp', executable='talker'),
           ]),
           Node(package='demo_nodes_cpp', executable='listener'),
       ])

Here the talker writes its log file in ``~/.ros/log/my_logs``, and the listener in ``~/.ros/log``.
