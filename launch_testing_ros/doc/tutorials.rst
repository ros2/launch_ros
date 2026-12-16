Tutorials
=========

Each tutorial is a launch test that you can run with ``launch_test <file>``.
They start nodes from ``demo_nodes_py``, so install it, or add it as a ``test_depend`` of your package.
:doc:`getting_started` explains the structure of a launch test.

.. contents::
   :local:
   :depth: 1

Waiting for messages with ``WaitForTopics``
-------------------------------------------

:class:`~launch_testing_ros.WaitForTopics` creates its own ROS node, subscribes to a list of ``(topic, message type)`` pairs, and waits until every topic has received at least one message.

.. image:: images/wait_for_topics.png
   :width: 320px
   :alt: WaitForTopics subscribes, waits for a publisher, calls the trigger, waits for messages, and returns True or False

There are two ways to use it:

- As a context manager, with ``with``. Entering the block waits; if a topic gets no message, it raises ``RuntimeError``. Leaving the block always shuts the node down.
- Calling ``wait()`` yourself. It returns ``True`` or ``False``. You must call ``shutdown()`` afterwards, also when the test fails, so put it in a ``finally`` block. Otherwise the thread that spins the node keeps running and the test process does not exit.

The test below starts the ``talker`` in the ``robot1`` namespace and shows every option.

``test_wait_for_topics_launch.py``:

.. code-block:: python

   import time
   import unittest

   import launch
   import launch_ros.actions
   import launch_testing.actions
   from launch_testing_ros import WaitForTopics
   from launch_testing_ros.actions import EnableRmwIsolation
   import pytest
   from rcl_interfaces.msg import Parameter
   from rcl_interfaces.msg import ParameterEvent
   from rcl_interfaces.msg import ParameterType
   from rcl_interfaces.srv import SetParameters
   from std_msgs.msg import String


   @pytest.mark.rostest
   def generate_test_description():
       return launch.LaunchDescription([
           EnableRmwIsolation(),
           launch_ros.actions.Node(
               package='demo_nodes_py', executable='talker', namespace='robot1'),
           launch_testing.actions.ReadyToTest(),
       ])


   def set_use_sim_time(node, value):
       """Trigger: ask the talker to change a parameter."""
       client = node.create_client(SetParameters, '/robot1/talker/set_parameters')
       assert client.wait_for_service(timeout_sec=5.0)
       request = SetParameters.Request()
       request.parameters = [Parameter(name='use_sim_time')]
       request.parameters[0].value.type = ParameterType.PARAMETER_BOOL
       request.parameters[0].value.bool_value = value
       client.call(request)
       node.destroy_client(client)


   class TestWaitForTopics(unittest.TestCase):

       def test_manual_wait(self):
           wait_for_topics = WaitForTopics(
               [('/robot1/chatter', String)], timeout=10.0,
               messages_received_buffer_length=3)
           try:
               self.assertTrue(wait_for_topics.wait())
               print('received:', wait_for_topics.topics_received())
               print('missing:', wait_for_topics.topics_not_received())
               time.sleep(3.0)  # the talker keeps publishing, only the last 3 are kept
               for msg in wait_for_topics.received_messages('/robot1/chatter'):
                   print(msg.data)
           finally:
               wait_for_topics.shutdown()

       def test_node_namespace(self):
           with WaitForTopics([('chatter', String)], timeout=10.0, node_namespace='robot1'):
               pass

       def test_missing_topic(self):
           topics = [('/robot1/chatter', String), ('/robot2/chatter', String)]
           wait_for_topics = WaitForTopics(topics, timeout=2.0)
           try:
               start = time.monotonic()
               self.assertFalse(wait_for_topics.wait())
               print(f'wait() returned False after {time.monotonic() - start:.1f} s')
               print('missing:', wait_for_topics.topics_not_received())
           finally:
               wait_for_topics.shutdown()

       def test_missing_topic_with(self):
           with self.assertRaises(RuntimeError) as cm:
               with WaitForTopics([('/robot2/chatter', String)], timeout=1.0):
                   pass
           print('RuntimeError:', cm.exception)

       def test_trigger(self):
           wait_for_topics = WaitForTopics(
               [('/parameter_events', ParameterEvent)], timeout=10.0,
               trigger=set_use_sim_time)
           try:
               self.assertTrue(wait_for_topics.wait(True))  # wait() passes True to the trigger
               event = wait_for_topics.received_messages('/parameter_events')[0]
               print(event.node, [(p.name, p.value.bool_value) for p in event.changed_parameters])
           finally:
               wait_for_topics.shutdown()

What each test prints:

.. code-block:: text

   test_manual_wait
   received: {'/robot1/chatter'}
   missing: set()
   Hello World: 1
   Hello World: 2
   Hello World: 3

   test_missing_topic
   wait() returned False after 2.1 s
   missing: {'/robot2/chatter'}

   test_missing_topic_with
   RuntimeError: ('Did not receive messages on these topics: ', {'/robot2/chatter'})

   test_trigger
   /robot1/talker [('use_sim_time', True)]

- ``messages_received_buffer_length`` (10 by default) is how many messages are kept per topic. ``received_messages()`` returns them, oldest first. After 3 seconds the talker has published more than 3 messages, so only the last 3 are left.
- ``node_namespace`` puts the internal node in a namespace, so relative topic names like ``chatter`` resolve inside it, here to ``/robot1/chatter``.
- ``qos_profile`` (a depth of 10 by default) is the QoS of the subscriptions. Use it when the publisher needs a matching QoS, for example ``transient_local`` durability.
- ``timeout`` is used twice. ``wait()`` first waits up to ``timeout`` seconds for a publisher to connect to any of the topics, and then up to ``timeout`` seconds for the messages. In ``test_missing_topic`` the talker is already connected, so ``wait()`` returns after about 2 seconds. When no topic has a publisher at all, it returns after twice the timeout: with ``timeout=2.0``, after 4 seconds.
- ``trigger`` is a function that ``wait()`` calls after the subscriptions are connected and before waiting for messages. It receives the internal node, plus any arguments given to ``wait()``. Use it when the messages only arrive after the test does something. Here it changes a parameter of the talker, which then publishes the change on ``/parameter_events``.

Each call to ``wait()`` forgets the messages received before, and waits again.

Isolating tests with ``EnableRmwIsolation``
-------------------------------------------

Launch tests often run at the same time, for example when ``colcon test`` tests several packages in parallel.
If they all use the same ``ROS_DOMAIN_ID``, a test can receive messages from the nodes of another test.

:class:`~launch_testing_ros.actions.EnableRmwIsolation` avoids that.
It picks a ``ROS_DOMAIN_ID`` that no other test is using, using the ``rmw_test_fixture`` package, and sets it in the test process.
The nodes started after it, and the nodes created by the tests, use that domain.
When launch shuts down, the previous ``ROS_DOMAIN_ID`` is restored.

This test checks that there is exactly one publisher on ``/chatter``.

``test_isolation_launch.py``:

.. code-block:: python

   import os
   import time
   import unittest

   import launch
   import launch_ros.actions
   import launch_testing.actions
   from launch_testing_ros.actions import EnableRmwIsolation
   import pytest
   import rclpy


   @pytest.mark.rostest
   def generate_test_description():
       return launch.LaunchDescription([
           EnableRmwIsolation(),
           launch_ros.actions.Node(package='demo_nodes_py', executable='talker'),
           launch_testing.actions.ReadyToTest(),
       ])


   class TestIsolation(unittest.TestCase):

       def test_only_our_talker(self):
           print('ROS_DOMAIN_ID =', os.environ.get('ROS_DOMAIN_ID'))
           context = rclpy.Context()
           rclpy.init(context=context)
           try:
               node = rclpy.create_node('checker', context=context)
               time.sleep(3.0)  # give discovery some time
               self.assertEqual(node.count_publishers('/chatter'), 1)
               node.destroy_node()
           finally:
               rclpy.shutdown(context=context)

To see the difference, start another talker in a terminal:

.. code-block:: console

   $ ros2 run demo_nodes_py talker

Then, in a second terminal, run the test twice: once as it is, and once without the ``EnableRmwIsolation()`` line (saved as ``test_no_isolation_launch.py``):

.. code-block:: console

   $ launch_test test_no_isolation_launch.py
   ...
   ROS_DOMAIN_ID = 82
   ...
   AssertionError: 2 != 1
   ...
   FAILED (failures=1)

   $ launch_test test_isolation_launch.py
   ...
   ROS_DOMAIN_ID = 10
   ...
   OK

Without isolation, the test runs in the same domain as the other talker (82 in this example) and sees both publishers.
With isolation, it runs in its own domain and only sees its own talker.

Put ``EnableRmwIsolation()`` first in the launch description.
It only changes the environment of the processes started after it: with the talker before it, the test above sees no publisher at all (``AssertionError: 0 != 1``).

To turn isolation off, for example to look at the test with ``ros2 topic echo`` from another terminal, set ``RMW_TEST_FIXTURE_DISABLE_ISOLATION=1``:

.. code-block:: console

   $ RMW_TEST_FIXTURE_DISABLE_ISOLATION=1 launch_test test_isolation_launch.py
   ...
   ROS_DOMAIN_ID = 82
   ...
   OK

Using a ROS node in the test
----------------------------

A test can create its own ROS node to publish or subscribe.
The node must be spun for its callbacks to run.
:class:`~launch_testing_ros.MessagePump` does that in a background thread, so the test code can just wait.

:class:`~launch_testing_ros.DataRepublisher` uses such a node to sit between two other nodes.
It subscribes to one topic, passes each message to a function, and publishes the result on another topic.
If the function returns ``None``, the message is dropped.

This test starts the ``talker`` and the ``listener`` with their ``chatter`` topics remapped, so that they don't talk to each other directly.
The ``DataRepublisher`` connects them and changes ``Hello`` to ``Aloha``.

``test_republisher_launch.py``:

.. code-block:: python

   import time
   import unittest

   import launch
   import launch_ros.actions
   import launch_testing.actions
   import launch_testing_ros
   from launch_testing_ros.actions import EnableRmwIsolation
   import pytest
   import rclpy
   from std_msgs.msg import String


   @pytest.mark.rostest
   def generate_test_description():
       talker = launch_ros.actions.Node(
           package='demo_nodes_py', executable='talker',
           remappings=[('chatter', 'talker_chatter')])
       listener = launch_ros.actions.Node(
           package='demo_nodes_py', executable='listener',
           remappings=[('chatter', 'listener_chatter')])
       return launch.LaunchDescription([
           EnableRmwIsolation(),
           talker,
           listener,
           launch_testing.actions.ReadyToTest(),
       ]), {'listener': listener}


   class TestRepublisher(unittest.TestCase):

       @classmethod
       def setUpClass(cls):
           cls.context = rclpy.Context()
           rclpy.init(context=cls.context)
           cls.node = rclpy.create_node('test_node', context=cls.context)
           cls.pump = launch_testing_ros.MessagePump(cls.node, context=cls.context)
           cls.pump.start()

       @classmethod
       def tearDownClass(cls):
           cls.pump.stop()
           cls.node.destroy_node()
           rclpy.shutdown(context=cls.context)

       def test_listener_gets_changed_data(self, proc_output, listener):
           def to_aloha(msg):
               return String(data=msg.data.replace('Hello', 'Aloha'))

           republisher = launch_testing_ros.DataRepublisher(
               self.node, 'talker_chatter', 'listener_chatter', String, to_aloha)
           try:
               end_time = time.time() + 10
               while republisher.get_num_republished() < 3 and time.time() < end_time:
                   time.sleep(0.1)
               self.assertGreaterEqual(republisher.get_num_republished(), 3)
               proc_output.assertWaitFor('I heard: [Aloha World', process=listener, timeout=10)
               print('received:', republisher.get_num_received(),
                     'republished:', republisher.get_num_republished())
               print('get_republished():', [m.data for m in republisher.get_republished()])
           finally:
               republisher.shutdown()

The listener prints the changed messages:

.. code-block:: console

   $ launch_test test_republisher_launch.py
   ...
   [talker-1] [INFO] [1797436930.502372967] [talker]: Publishing: "Hello World: 0"
   [listener-2] [INFO] [1797436930.519808575] [listener]: I heard: [Aloha World: 0]
   [talker-1] [INFO] [1797436931.492503620] [talker]: Publishing: "Hello World: 1"
   [listener-2] [INFO] [1797436931.493790596] [listener]: I heard: [Aloha World: 1]
   [talker-1] [INFO] [1797436932.492575662] [talker]: Publishing: "Hello World: 2"
   [listener-2] [INFO] [1797436932.493854443] [listener]: I heard: [Aloha World: 2]
   ok
   received: 3 republished: 3
   get_republished(): ['Aloha World: 0', 'Aloha World: 1', 'Aloha World: 2']
   ...
   OK

- The test node, the ``MessagePump`` and the ROS context are created once in ``setUpClass()`` and destroyed in ``tearDownClass()``.
- The test uses its own ``rclpy.Context``, so it does not depend on, or change, the global context of ``rclpy``.
- ``get_num_received()`` and ``get_num_republished()`` count the messages. They differ when the function drops messages.
- ``get_republished()`` returns the messages that were published, as the function returned them.
- ``shutdown()`` destroys the subscription and the publisher of the ``DataRepublisher``.

Checking the output of a command
--------------------------------

``launch_testing`` can compare the output of a process with the exact lines you expect.
With ROS processes this is harder, because the middleware may print its own messages, and some commands list nodes created by the test tools.
:func:`launch_testing_ros.tools.basic_output_filter` creates a filter that removes those lines:

- ``filtered_prefixes``: lines that start with one of these strings. The default removes lines that start with ``pid`` or ``rc``.
- ``filtered_patterns``: lines that match one of these regular expressions.
- ``filtered_rmw_implementation``: the name of an RMW implementation. The prefixes and patterns that it registers in the ament index (``rmw_output_prefixes`` and ``rmw_output_patterns``) are added. For example, ``rmw_cyclonedds_cpp`` registers the network interface warnings of Cyclone DDS.

This test runs ``ros2 node list`` while the ``talker`` is running, and checks that the only node is ``/talker``.

``test_node_list_launch.py``:

.. code-block:: python

   import unittest

   import launch
   from launch.actions import ExecuteProcess
   import launch_ros.actions
   import launch_testing.actions
   import launch_testing.asserts
   import launch_testing.tools
   from launch_testing_ros.actions import EnableRmwIsolation
   import launch_testing_ros.tools
   import pytest
   from rclpy.utilities import get_rmw_implementation_identifier


   @pytest.mark.rostest
   def generate_test_description():
       return launch.LaunchDescription([
           EnableRmwIsolation(),
           launch_ros.actions.Node(package='demo_nodes_py', executable='talker'),
           launch_testing.actions.ReadyToTest(),
       ])


   class TestNodeList(unittest.TestCase):

       def test_node_list(self, launch_service, proc_info, proc_output):
           command = ExecuteProcess(
               cmd=['ros2', 'node', 'list', '--all', '--no-daemon'],
               additional_env={'PYTHONUNBUFFERED': '1'},
               name='node-list')
           output_filter = launch_testing_ros.tools.basic_output_filter(
               # hide the node of launch_ros and the one of the ros2 command itself
               filtered_patterns=['.*launch_ros.*', '.*_ros2cli.*'],
               # hide the messages the middleware may print
               filtered_rmw_implementation=get_rmw_implementation_identifier())
           with launch_testing.tools.launch_process(
               launch_service, command, proc_info, proc_output, output_filter=output_filter
           ) as node_list:
               self.assertTrue(node_list.wait_for_shutdown(timeout=20))
           self.assertEqual(node_list.exit_code, launch_testing.asserts.EXIT_OK)
           print('unfiltered output:', repr(''.join(
               o.text.decode() for o in proc_output[command])))
           print('filtered output:', repr(node_list.output))
           self.assertTrue(launch_testing.tools.expect_output(
               expected_lines=['/talker'], text=node_list.output, strict=True))

.. code-block:: text

   unfiltered output: '/_ros2cli_319055\n/talker\n'
   filtered output: '/talker\n'

``ros2 node list --all`` also lists the hidden node that the command itself creates. The filter removes it, so the output can be compared with ``strict=True``.

Running the tests
-----------------

With ``launch_test``
^^^^^^^^^^^^^^^^^^^^

``launch_test`` runs one launch test file, as shown in the tutorials above.
It is installed by ``launch_testing``.

With ``pytest`` and the ``rostest`` marker
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

``pytest`` treats every file with a ``generate_test_description()`` function as a launch test.
The marker on that function chooses who runs it:

- ``@pytest.mark.launch_test`` uses the runner of ``launch_testing``.
- ``@pytest.mark.rostest`` uses :class:`launch_testing_ros.LaunchTestRunner`, the runner of ``launch_testing_ros``. It is a subclass of the ``launch_testing`` runner and runs the tests the same way.
- Without a marker, the runner of ``launch_testing`` is used.

The marker is also a regular pytest marker, so ``pytest -m rostest`` runs only the ROS launch tests.

From a CMake package
^^^^^^^^^^^^^^^^^^^^

In an ``ament_cmake`` package, register the test with ``add_launch_test()`` from ``launch_testing_ament_cmake``.

``CMakeLists.txt``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(my_cmake_pkg)

   find_package(ament_cmake REQUIRED)

   if(BUILD_TESTING)
     find_package(launch_testing_ament_cmake REQUIRED)
     add_launch_test(test/test_talker_launch.py TIMEOUT 60)
   endif()

   ament_package()

``package.xml``:

.. code-block:: xml

   <?xml version="1.0"?>
   <package format="3">
     <name>my_cmake_pkg</name>
     <version>0.0.0</version>
     <description>Example</description>
     <maintainer email="user@example.com">user</maintainer>
     <license>Apache-2.0</license>

     <buildtool_depend>ament_cmake</buildtool_depend>

     <test_depend>demo_nodes_py</test_depend>
     <test_depend>launch_testing_ament_cmake</test_depend>
     <test_depend>launch_testing_ros</test_depend>
     <test_depend>std_msgs</test_depend>

     <export>
       <build_type>ament_cmake</build_type>
     </export>
   </package>

With the test in ``test/test_talker_launch.py``:

.. code-block:: console

   $ colcon build --packages-select my_cmake_pkg
   $ colcon test --packages-select my_cmake_pkg
   $ colcon test-result --all
   build/my_cmake_pkg/Testing/20261216-1603/Test.xml: 1 test, 0 errors, 0 failures, 0 skipped
   build/my_cmake_pkg/test_results/my_cmake_pkg/test_test_talker_launch.py.xunit.xml: 3 tests, 0 errors, 0 failures, 0 skipped

   Summary: 4 tests, 0 errors, 0 failures, 0 skipped

``add_launch_test()`` runs the file with ``launch_test`` and reports each test method.

From a Python package
^^^^^^^^^^^^^^^^^^^^^

In an ``ament_python`` package, ``colcon test`` runs ``pytest`` on the ``test`` directory, which finds the launch tests by itself.
``colcon`` only uses ``pytest`` when ``setup.py`` lists it as a test requirement:

``setup.py``:

.. code-block:: python

   from setuptools import setup

   setup(
       name='my_py_pkg',
       version='0.0.0',
       packages=['my_py_pkg'],
       data_files=[
           ('share/ament_index/resource_index/packages', ['resource/my_py_pkg']),
           ('share/my_py_pkg', ['package.xml']),
       ],
       install_requires=['setuptools'],
       extras_require={'test': ['pytest']},
   )

``package.xml``:

.. code-block:: xml

   <?xml version="1.0"?>
   <package format="3">
     <name>my_py_pkg</name>
     <version>0.0.0</version>
     <description>Example</description>
     <maintainer email="user@example.com">user</maintainer>
     <license>Apache-2.0</license>

     <test_depend>demo_nodes_py</test_depend>
     <test_depend>launch_testing_ros</test_depend>
     <test_depend>python3-pytest</test_depend>
     <test_depend>std_msgs</test_depend>

     <export>
       <build_type>ament_python</build_type>
     </export>
   </package>

With the test in ``test/test_talker_launch.py``:

.. code-block:: console

   $ colcon build --packages-select my_py_pkg
   $ colcon test --packages-select my_py_pkg
   $ colcon test-result --all
   build/my_py_pkg/pytest.xml: 1 test, 0 errors, 0 failures, 0 skipped

   Summary: 1 test, 0 errors, 0 failures, 0 skipped

Here the whole launch test counts as one test.
