Getting started
===============

``launch_ros`` adds ROS 2 specific actions and substitutions to `launch <https://docs.ros.org/en/rolling/p/launch/>`__.
``launch`` only knows about generic processes; with ``launch_ros`` a launch file can start nodes, give them names, namespaces, parameters and remappings, load components into containers and drive lifecycle nodes.

Launch files are usually run with ``ros2 launch``, from the ``ros2launch`` package.

A first launch file
-------------------

This launch file starts the ``talker`` node of ``demo_nodes_cpp`` and the ``listener`` node of ``demo_nodes_py``.
Save it as ``talker_listener.launch.py``:

.. code-block:: python

   from launch import LaunchDescription
   from launch_ros.actions import Node


   def generate_launch_description():
       return LaunchDescription([
           Node(package='demo_nodes_cpp', executable='talker', name='talker', output='screen'),
           Node(package='demo_nodes_py', executable='listener', name='listener', output='screen'),
       ])

The same launch file in XML, ``talker_listener.launch.xml``:

.. code-block:: xml

   <launch>
     <node pkg="demo_nodes_cpp" exec="talker" name="talker" output="screen"/>
     <node pkg="demo_nodes_py" exec="listener" name="listener" output="screen"/>
   </launch>

And in YAML, ``talker_listener.launch.yaml``:

.. code-block:: yaml

   launch:
   - node:
       pkg: demo_nodes_cpp
       exec: talker
       name: talker
       output: screen
   - node:
       pkg: demo_nodes_py
       exec: listener
       name: listener
       output: screen

Run any of them:

.. code-block:: console

   $ ros2 launch talker_listener.launch.py
   [INFO] [talker-1]: process started with pid [...]
   [INFO] [listener-2]: process started with pid [...]
   [talker-1] [INFO] [...] [talker]: Publishing: 'Hello World: 1'
   [listener-2] [INFO] [...] [listener]: I heard: [Hello World: 1]
   [talker-1] [INFO] [...] [talker]: Publishing: 'Hello World: 2'
   [listener-2] [INFO] [...] [listener]: I heard: [Hello World: 2]

Press ``Ctrl+C`` to stop both nodes.

A :class:`launch_ros.actions.Node` is a :class:`launch.actions.ExecuteProcess` that finds the executable in a package and adds the ROS arguments for the node name, namespace, parameters and remappings.
So everything that works for processes in ``launch`` (``output``, ``respawn``, ``on_exit``, conditions, event handlers, ...) also works for nodes.

Installing launch files in a package
------------------------------------

To run a launch file by package name, e.g. ``ros2 launch my_package talker_listener.launch.py``, install it into the share directory of the package.

With ``ament_cmake``, in ``CMakeLists.txt``:

.. code-block:: cmake

   install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

With ``ament_python``, in ``setup.py``:

.. code-block:: python

   from glob import glob

   setup(
       # ...
       data_files=[
           # ...
           ('share/' + package_name + '/launch', glob('launch/*.launch.*')),
       ],
   )

Also add ``<exec_depend>launch_ros</exec_depend>`` to ``package.xml``, plus the packages whose nodes the launch file starts.

Where to go next
----------------

- :doc:`tutorials`: configuring nodes, namespaces and scoping, parameters, finding packages, composable nodes, lifecycle nodes and simulated time.
- :doc:`reference`: all actions and substitutions, with their names in XML and YAML.
- The `launch documentation <https://docs.ros.org/en/rolling/p/launch/>`__ explains the launch system itself: arguments, substitutions, conditions, events and how processes are shut down.
- The `design document <https://design.ros2.org/articles/roslaunch.html>`__ describes the goals and design of the ROS 2 launch system.
