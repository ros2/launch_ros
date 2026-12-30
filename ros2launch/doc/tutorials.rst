Tutorials
=========

The tutorials start the talker of demo_nodes_cpp and the listener
of demo_nodes_py.
Each one uses one or more terminals; source your ROS 2 installation in each
new terminal.

.. contents::
   :local:

Running a launch file
---------------------

1. Create a directory for the tutorials and save this file in it as
   ``talker_listener.launch.py``:

   .. code-block:: python
      :caption: talker_listener.launch.py

      from launch import LaunchDescription
      from launch.actions import DeclareLaunchArgument
      from launch.substitutions import LaunchConfiguration
      from launch_ros.actions import Node


      def generate_launch_description():
          return LaunchDescription([
              DeclareLaunchArgument(
                  'topic', default_value='chatter',
                  description='Topic used by the talker and the listener'),
              Node(
                  package='demo_nodes_cpp', executable='talker',
                  remappings=[('chatter', LaunchConfiguration('topic'))]),
              Node(
                  package='demo_nodes_py', executable='listener',
                  remappings=[('chatter', LaunchConfiguration('topic'))]),
          ])

   It declares an argument, ``topic``, and starts two nodes that use it as
   the name of the ``chatter`` topic.

2. Run it from that directory:

   .. code-block:: console

      $ ros2 launch talker_listener.launch.py
      [INFO] [launch]: All log files can be found below ~/.ros/log/2026-12-15-18-33-21-242046-robot1-600222
      [INFO] [launch]: Default logging verbosity is set to INFO
      [INFO] [talker-1]: process started with pid [600244]
      [INFO] [listener-2]: process started with pid [600245]
      [talker-1] [INFO] [1797356002.297248532] [talker]: Publishing: 'Hello World: 1'
      [listener-2] [INFO] [1797356002.302189799] [listener]: I heard: [Hello World: 1]
      [talker-1] [INFO] [1797356003.297161539] [talker]: Publishing: 'Hello World: 2'
      [listener-2] [INFO] [1797356003.297801876] [listener]: I heard: [Hello World: 2]

   The output of each process is prefixed with its name.

3. In a second terminal, list the nodes and the topics:

   .. code-block:: console

      $ ros2 node list
      /listener
      /talker
      $ ros2 topic list
      /chatter
      /parameter_events
      /rosout

4. Stop the launch file with ``Ctrl+C`` in the first terminal.
   Launch stops both nodes before exiting:

   .. code-block:: console

      [WARNING] [launch]: caught SIGINT
      [INFO] [listener-2]: sending signal 'SIGINT' to process[listener-2]
      [talker-1] [INFO] [1797356005.534239052] [rclcpp]: signal_handler(signum=2)
      [INFO] [talker-1]: process has finished cleanly [pid 600244]
      [INFO] [listener-2]: process has finished cleanly [pid 600245]

The same launch file in XML and YAML
------------------------------------

1. In the same directory, save the XML version as
   ``talker_listener.launch.xml``:

   .. code-block:: xml
      :caption: talker_listener.launch.xml

      <launch>
        <arg name="topic" default="chatter" description="Topic used by the talker and the listener"/>
        <node pkg="demo_nodes_cpp" exec="talker">
          <remap from="chatter" to="$(var topic)"/>
        </node>
        <node pkg="demo_nodes_py" exec="listener">
          <remap from="chatter" to="$(var topic)"/>
        </node>
      </launch>

2. And the YAML version as ``talker_listener.launch.yaml``:

   .. code-block:: yaml
      :caption: talker_listener.launch.yaml

      launch:
      - arg:
          name: topic
          default: chatter
          description: Topic used by the talker and the listener
      - node:
          pkg: demo_nodes_cpp
          exec: talker
          remap:
          - from: chatter
            to: $(var topic)
      - node:
          pkg: demo_nodes_py
          exec: listener
          remap:
          - from: chatter
            to: $(var topic)

3. The three files declare the same argument.
   See it with ``--show-args``:

   .. code-block:: console

      $ ros2 launch talker_listener.launch.yaml --show-args
      Arguments (pass arguments as '<name>:=<value>'):

          'topic':
              Topic used by the talker and the listener
              (default: 'chatter')

4. Run the XML version with another topic:

   .. code-block:: console

      $ ros2 launch talker_listener.launch.xml topic:=greetings

5. In the second terminal, check that the nodes now use ``/greetings``:

   .. code-block:: console

      $ ros2 topic list
      /greetings
      /parameter_events
      /rosout
      $ ros2 topic echo /greetings --once
      data: 'Hello World: 6'
      ---

6. Stop the launch file with ``Ctrl+C`` in the first terminal.

Inspecting a launch file
------------------------

``--print`` shows what a launch file would do, without running anything:

.. code-block:: console

   $ ros2 launch talker_listener.launch.xml --print
   <launch.launch_description.LaunchDescription object at 0x7f752ea727b0>
   ├── Action('<launch.actions.declare_launch_argument.DeclareLaunchArgument object at 0x7f752ea71e80>')
   ├── ExecuteProcess(cmd=[ExecInPkg(pkg='demo_nodes_cpp', exec='talker'), '--ros-args'], cwd=None, env=None, shell=False)
   └── ExecuteProcess(cmd=[ExecInPkg(pkg='demo_nodes_py', exec='listener'), '--ros-args'], cwd=None, env=None, shell=False)

Launching from a package
------------------------

Launch files are usually installed with a package, so that they can be run by
package and file name from anywhere.

1. Create a workspace with a package:

   .. code-block:: console

      $ mkdir -p ~/launch_ws/src
      $ cd ~/launch_ws/src
      $ ros2 pkg create my_launch_demo --build-type ament_cmake

2. Copy the three launch files of the previous tutorials to
   ``my_launch_demo/launch/``.

3. In ``my_launch_demo/CMakeLists.txt``, install the ``launch`` directory.
   Add this line before ``ament_package()``:

   .. code-block:: cmake

      install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

4. Build the workspace and source it:

   .. code-block:: console

      $ cd ~/launch_ws
      $ colcon build
      $ source install/setup.bash

5. Run a launch file of the package from any directory:

   .. code-block:: console

      $ ros2 launch my_launch_demo talker_listener.launch.py topic:=greetings
      [INFO] [launch]: All log files can be found below ~/.ros/log/2026-12-15-18-37-59-441319-robot1-603708
      [INFO] [launch]: Default logging verbosity is set to INFO
      [INFO] [talker-1]: process started with pid [603730]
      [INFO] [listener-2]: process started with pid [603731]
      [talker-1] [INFO] [1797356280.496913043] [talker]: Publishing: 'Hello World: 1'

   Stop it with ``Ctrl+C``.

   With ``argcomplete`` enabled, ``Tab`` after the package name completes
   the names of its launch files.

Prefixing the executables
-------------------------

``--launch-prefix`` runs every executable through another command, for
example a debugger, ``valgrind``, or ``nice`` to lower its priority.

1. Run the launch file of the first tutorial with ``nice``:

   .. code-block:: console

      $ ros2 launch talker_listener.launch.py --launch-prefix 'nice -n 10'

2. In the second terminal, check the priority of the nodes:

   .. code-block:: console

      $ ps -o ni,comm -C talker,listener
       NI COMMAND
       10 talker
       10 listener

3. Stop it with ``Ctrl+C``, and run it again with
   ``--launch-prefix-filter`` to apply the prefix only to the talker:

   .. code-block:: console

      $ ros2 launch talker_listener.launch.py --launch-prefix 'nice -n 10' --launch-prefix-filter talker

4. Check again in the second terminal:

   .. code-block:: console

      $ ps -o ni,comm -C talker,listener
       NI COMMAND
       10 talker
        0 listener

5. Stop it with ``Ctrl+C``.

Showing hidden output
---------------------

Processes started with ``output='log'`` only write to the log file.
``-a`` shows their output on the screen too.

1. Save this file as ``quiet.launch.py``:

   .. code-block:: python
      :caption: quiet.launch.py

      from launch import LaunchDescription
      from launch.actions import ExecuteProcess


      def generate_launch_description():
          return LaunchDescription([
              ExecuteProcess(cmd=['echo', 'hello from echo'], output='log'),
          ])

2. Run it, and then run it again with ``-a``:

   .. code-block:: console

      $ ros2 launch quiet.launch.py
      [INFO] [launch]: All log files can be found below ~/.ros/log/2026-12-15-18-37-58-469521-robot1-603626
      [INFO] [launch]: Default logging verbosity is set to INFO
      [INFO] [echo-1]: process started with pid [603648]
      [INFO] [echo-1]: process has finished cleanly [pid 603648]
      $ ros2 launch quiet.launch.py -a
      [INFO] [launch]: All log files can be found below ~/.ros/log/2026-12-15-18-37-58-707880-robot1-603649
      [INFO] [launch]: Default logging verbosity is set to INFO
      [INFO] [echo-1]: process started with pid [603671]
      [echo-1] hello from echo
      [INFO] [echo-1]: process has finished cleanly [pid 603671]

   ``ros2 launch`` exits by itself when all its processes have finished.

3. To see everything that launch does, add ``-d``:

   .. code-block:: console

      $ ros2 launch quiet.launch.py -d
      [DEBUG] [launch.launch_context]: emitting event synchronously: 'launch.events.IncludeLaunchDescription'
      [INFO] [launch]: All log files can be found below ~/.ros/log/2026-12-15-18-37-58-965625-robot1-603672
      [INFO] [launch]: Default logging verbosity is set to DEBUG
      ...
      [INFO] [echo-1]: process started with pid [603696]
      [DEBUG] [launch.launch_context]: emitting event: 'launch.events.process.ProcessStarted'
      ...
