Getting started
===============

``launch_testing_ros`` adds ROS helpers to `launch_testing <https://docs.ros.org/en/rolling/p/launch_testing/>`__.
A launch test is still a ``launch_testing`` test: a ``generate_test_description()`` function that returns what to launch, plus ``unittest`` test cases that check it.
If you have not written one before, read the ``launch_testing`` documentation first.

What ``launch_testing_ros`` adds:

- :class:`~launch_testing_ros.WaitForTopics` waits until messages arrive on one or more topics.
- :class:`~launch_testing_ros.actions.EnableRmwIsolation` gives each test its own ``ROS_DOMAIN_ID``, so tests that run at the same time do not see each other's nodes.
- :class:`~launch_testing_ros.MessagePump` spins a node in a background thread, so tests can use their own ROS node.
- :class:`~launch_testing_ros.DataRepublisher` sits between two nodes and changes the messages that pass through.
- :func:`launch_testing_ros.tools.basic_output_filter` hides the lines that the middleware prints, so you can compare the output of a process exactly.
- A ``rostest`` pytest marker for launch tests.

.. image:: images/test_process.png
   :alt: launch_test sets the ROS_DOMAIN_ID, starts the talker, and the test methods subscribe to its topic and read its output

Dependencies
------------

Add the packages your test uses as test dependencies in ``package.xml``:

.. code-block:: xml

   <test_depend>launch_testing_ros</test_depend>
   <test_depend>demo_nodes_py</test_depend>
   <test_depend>std_msgs</test_depend>

A first test
------------

This test starts the ``talker`` from ``demo_nodes_py`` and checks three things: that it publishes ``Hello World`` messages on ``chatter``, that it logs what it publishes, and that it exits cleanly at the end.

``test_talker_launch.py``:

.. code-block:: python

   import unittest

   import launch
   import launch_ros.actions
   import launch_testing.actions
   import launch_testing.asserts
   from launch_testing_ros import WaitForTopics
   from launch_testing_ros.actions import EnableRmwIsolation
   import pytest
   from std_msgs.msg import String


   @pytest.mark.rostest
   def generate_test_description():
       talker = launch_ros.actions.Node(package='demo_nodes_py', executable='talker')
       return launch.LaunchDescription([
           EnableRmwIsolation(),
           talker,
           launch_testing.actions.ReadyToTest(),
       ]), {'talker': talker}


   class TestTalker(unittest.TestCase):

       def test_publishes_hello_world(self):
           with WaitForTopics([('chatter', String)], timeout=10.0) as wait_for_topics:
               messages = wait_for_topics.received_messages('chatter')
               self.assertTrue(messages[0].data.startswith('Hello World'))

       def test_logs_what_it_publishes(self, proc_output, talker):
           proc_output.assertWaitFor('Publishing: ', process=talker, timeout=10)


   @launch_testing.post_shutdown_test()
   class TestTalkerShutdown(unittest.TestCase):

       def test_exit_code(self, proc_info):
           launch_testing.asserts.assertExitCodes(proc_info)

- ``EnableRmwIsolation()`` must come first, before the nodes, so that they start in the test's own ``ROS_DOMAIN_ID``.
- ``ReadyToTest()`` tells ``launch_testing`` to start running the tests.
- The second value returned by ``generate_test_description()`` is a dictionary. Its keys can be used as test method arguments, like ``talker`` here.
- ``WaitForTopics`` subscribes to ``chatter`` and waits up to 10 seconds for a message. Used with ``with``, it fails the test if nothing arrives.
- ``proc_output`` gives access to the output of the launched processes. ``proc_info`` (used after shutdown) gives their exit codes.

Run it with ``launch_test``:

.. code-block:: console

   $ launch_test test_talker_launch.py
   [INFO] [launch]: All log files can be found below <ROS_LOG_DIR>/...
   [INFO] [launch]: Default logging verbosity is set to INFO
   test_logs_what_it_publishes (test_talker_launch.TestTalker.test_logs_what_it_publishes) ... [INFO] [talker-1]: process started with pid [261365]
   [talker-1] [INFO] [1797436801.158600585] [talker]: Publishing: "Hello World: 0"
   ok
   test_publishes_hello_world (test_talker_launch.TestTalker.test_publishes_hello_world) ... [talker-1] [INFO] [1797436802.148823095] [talker]: Publishing: "Hello World: 1"
   [talker-1] [INFO] [1797436803.148794183] [talker]: Publishing: "Hello World: 2"
   [talker-1] [INFO] [1797436804.148817189] [talker]: Publishing: "Hello World: 3"
   ok

   ----------------------------------------------------------------------
   Ran 2 tests in 4.272s

   OK
   [INFO] [talker-1]: sending signal 'SIGINT' to process[talker-1]
   [INFO] [talker-1]: process has finished cleanly [pid 261365]
   test_exit_code (test_talker_launch.TestTalkerShutdown.test_exit_code) ... ok

   ----------------------------------------------------------------------
   Ran 1 test in 0.000s

   OK

The tests run while the talker is running.
When they finish, ``launch_testing`` shuts the launch down and runs the ``post_shutdown_test`` tests.

The same file also runs with ``pytest``, which is what ``colcon test`` uses in ``ament_python`` packages:

.. code-block:: console

   $ python3 -m pytest test_talker_launch.py
   ...
   collected 1 item

   test_talker_launch.py .                                                  [100%]

   ============================== 1 passed in 2.81s ===============================

``pytest`` reports the whole launch test as one item.
See :doc:`tutorials` for how to run the tests from ``colcon test`` in CMake and Python packages.

Where to go next
----------------

- :doc:`tutorials` shows each helper in a test that you can run.
- :doc:`reference` lists the public API.
- The `launch_testing_examples <https://github.com/ros2/examples/tree/rolling/launch_testing/launch_testing_examples>`__ package has more complete tests.
