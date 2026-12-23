^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package launch_testing_ros
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.31.1 (2026-12-23)
-------------------

0.31.0 (2026-12-09)
-------------------
* Stop treating launch_testing_ros tests as examples (`#607 <https://github.com/ros2/launch_ros/issues/607>`_)
  The files in launch_testing_ros/test/examples are run as tests, and are
  the only functional tests of this package, but they were also installed
  and documented as examples.
  Three of them (set_param, check_node, check_msgs) are duplicated in the
  launch_testing_examples package in ros2/examples and exercise nothing
  specific to launch_testing_ros, so remove them, along with the
  parameter_blackboard node and the rcl_interfaces test dependency that
  only they used.
  Move the remaining tests and their helper nodes directly into test/,
  stop installing them to share/launch_testing_ros/examples, and point
  the README at launch_testing_examples instead.
  While here, fix wait_for_topic_launch_test to check the messages
  received by the second WaitForTopics object rather than the first one,
  which has already been shut down at that point.
  Co-authored-by: Claude Fable 5.2 <noreply@anthropic.com>
* Add missing rcl_interfaces test dependency to launch_testing_ros (`#599 <https://github.com/ros2/launch_ros/issues/599>`_)
  The set_param_launch_test example uses rcl_interfaces, but it was not
  declared as a test dependency.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Always shut down WaitForTopics in wait_for_topic_launch_test (`#591 <https://github.com/ros2/launch_ros/issues/591>`_)
  * Bound hangs outside tests and clean up leaked processes in launch_testing_ros
  The per-test pytest-timeout from `#587 <https://github.com/ros2/launch_ros/issues/587>`_ did not stop ci.ros2.org
  nightly_linux-aarch64_debug `#3744 <https://github.com/ros2/launch_ros/issues/3744>`_ from hanging in launch_testing_ros until
  the 600 minute build timeout. pytest-timeout only covers test setup, call
  and teardown, so a hang during collection, between tests, or in interpreter
  shutdown after the session (non-daemon thread joins, atexit) is unbounded.
  Arm a faulthandler watchdog over those phases so such a hang dumps every
  thread's stack and exits. Also terminate any processes the tests left
  running at session finish, since they can keep the interpreter from exiting
  or hold the output pipe open so colcon never sees the package finish.
  * Don't terminate multiprocessing helper processes as leaked
  multiprocessing's resource tracker and forkserver (started by flake8's
  parallel jobs) belong to the pytest interpreter itself, and were being
  terminated at session finish on Linux CI.
  * Always shut down WaitForTopics in wait_for_topic_launch_test
  WaitForTopics spins on a non-daemon thread that only shutdown() stops. The
  manual wait()/shutdown() cases called shutdown() after their assertions, so
  when wait() timed out the assertion failed, the spin thread kept running,
  and the interpreter hung at exit after pytest finished. That is what kept
  nightly_linux-aarch64_debug `#3744 <https://github.com/ros2/launch_ros/issues/3744>`_ running until the 600 minute build timeout.
  Call shutdown() in a finally block, and raise the 2 second timeouts that
  wait() was intermittently exceeding on Debug builds.
  * Show shutdown() in a finally block in the WaitForTopics docstring
  The manual wait()/shutdown() examples called shutdown() after an assert, the
  same pattern that left a spin thread running and hung the interpreter at exit
  in launch_testing_ros's own test. Recommend the context manager, and show
  shutdown() in a finally block for the manual forms. Also fix the example's
  call to the nonexistent messages_received() (it is received_messages()).
  * Remove the conftest watchdog and leaked-process cleanup
  These were diagnostics for tracking down the hang, which is now fixed
  by always calling WaitForTopics.shutdown() in the test. Drop them and
  the python3-psutil test dependency, per review.
  ---------
* Support multi-line rmw_output_prefixes resources (`#589 <https://github.com/ros2/launch_ros/issues/589>`_)
  launch_testing's basic_output_filter now accepts a prefix that spans
  several lines, written as a string containing newline characters. An
  RMW registering its prefixes through the rmw_output_prefixes ament index
  resource has no way to express that, because the resource format treats
  each line of the file as one independent prefix.
  Let an entry in the resource contain the two-character escape '\n' to
  stand for a newline inside the prefix. get_rmw_output_filter() decodes
  the escape into a real newline before handing the prefixes to
  launch_testing, so launch_testing keeps seeing plain strings. The escape
  is only decoded for prefixes; patterns are regexes, where '\n' already
  has a meaning of its own.
* Contributors: Chris Lalancette, Michael Carroll

0.30.3 (2026-10-23)
-------------------
* Add a per-test timeout to launch_testing_ros (`#587 <https://github.com/ros2/launch_ros//issues/587>`_)
* Contributors: Michael Carroll

0.30.2 (2026-10-06)
-------------------
* Remove unused args parameter from main() in Python files (`#580 <https://github.com/ros2/launch_ros/issues/580>`_)
* Use the SPDX identifier Apache-2.0 in license declarations (`#578 <https://github.com/ros2/launch_ros/issues/578>`_)
* Contributors: Michael Carroll, mahatsafa

0.30.1 (2026-07-02)
-------------------

0.30.0 (2026-05-07)
-------------------
* Fix launch_testing_ros so it works with pytest 7. (`#543 <https://github.com/ros2/launch_ros/issues/543>`_)
* Fix Pytest 8/9 compatibility in launch_testing_ros hooks (`#540 <https://github.com/ros2/launch_ros/issues/540>`_)
* Contributors: Chris Lalancette, Michael Carroll

0.29.7 (2026-04-09)
-------------------
* Add tests isolation in launch_testing_ros (`#528 <https://github.com/ros2/launch_ros//issues/528>`_)
* Surpressing multi-threaded process warning from flake8. (`#520 <https://github.com/ros2/launch_ros//issues/520>`_)
* correct typos (`#524 <https://github.com/ros2/launch_ros//issues/524>`_)
* Contributors: Auguste Lalande, Julien Enoch, Tomoya Fujita

0.29.6 (2026-02-09)
-------------------

0.29.5 (2026-01-12)
-------------------
* Fix launch_ros_testing shutdown race in WaitForTopics (`#511 <https://github.com/ros2/launch_ros/issues/511>`_)
* Give the option to inject a quality of service profile (`#493 <https://github.com/ros2/launch_ros/issues/493>`_)
* Contributors: Giorgio Pintaudi, Michael Carroll

0.29.4 (2025-11-07)
-------------------

0.29.3 (2025-10-17)
-------------------

0.29.2 (2025-07-29)
-------------------
* fix setuptools deprecations (`#475 <https://github.com/ros2/launch_ros/issues/475>`_)
* `WaitForTopics`: wait for publisher-subscriber connection to be established (`#474 <https://github.com/ros2/launch_ros/issues/474>`_)
* Contributors: Giorgio Pintaudi, mosfet80

0.29.1 (2025-06-19)
-------------------

0.29.0 (2025-04-25)
-------------------

0.28.1 (2025-04-18)
-------------------
* `WaitForTopics`: let the user inject a trigger function to be executed after starting the subscribers (`#356 <https://github.com/ros2/launch_ros/issues/356>`_)
* Add EnableRmwIsolation action for starting rmw_test_fixture (`#459 <https://github.com/ros2/launch_ros/issues/459>`_)
* Fix function params indentation (`#446 <https://github.com/ros2/launch_ros/issues/446>`_)
* Contributors: Christophe Bedard, Giorgio Pintaudi, Scott K Logan

0.28.0 (2024-11-20)
-------------------
* Add ament_xmllint to the ament_python packages. (`#423 <https://github.com/ros2/launch_ros/issues/423>`_)
* Contributors: Chris Lalancette

0.27.3 (2024-10-03)
-------------------

0.27.2 (2024-07-29)
-------------------
* Switch to use rclpy.init context manager. (`#402 <https://github.com/ros2/launch_ros/issues/402>`_)
* Contributors: Chris Lalancette

0.27.1 (2024-06-17)
-------------------

0.27.0 (2024-04-26)
-------------------

0.26.5 (2024-03-28)
-------------------
* Make launch_testing_ros examples more robust. (`#394 <https://github.com/ros2/launch_ros/issues/394>`_)
* Contributors: Chris Lalancette

0.26.4 (2024-01-24)
-------------------

0.26.3 (2023-12-26)
-------------------
* added type hinting to launch_testing_ros/test/examples (`#386 <https://github.com/ros2/launch_ros/issues/386>`_)
* Contributors: Yaswanth

0.26.2 (2023-09-07)
-------------------
* Handle spin() ExternalShutdownException. (`#378 <https://github.com/ros2/launch_ros/issues/378>`_)
* Increase the timeout in wait_for_topic_launch_test. (`#377 <https://github.com/ros2/launch_ros/issues/377>`_)
* Contributors: Chris Lalancette

0.26.1 (2023-08-21)
-------------------

0.26.0 (2023-07-11)
-------------------
* `WaitForTopics`: get content of messages for each topic (`#353 <https://github.com/ros2/launch_ros/issues/353>`_)
* Contributors: Giorgio Pintaudi

0.25.0 (2023-04-27)
-------------------

0.24.0 (2023-04-11)
-------------------
* Increase the timeouts in wait_for_topic_launch_test. (`#360 <https://github.com/ros2/launch_ros/issues/360>`_)
* Enable document generation using rosdoc2 (`#359 <https://github.com/ros2/launch_ros/issues/359>`_)
* exit() methods should not reraise the passed-in exception (`#357 <https://github.com/ros2/launch_ros/issues/357>`_)
* Contributors: Chris Lalancette, Giorgio Pintaudi, Yadu

0.23.0 (2023-02-14)
-------------------
* Inherit markers from generate_test_description (`#330 <https://github.com/ros2/launch_ros/issues/330>`_)
* [rolling] Update maintainers - 2022-11-07 (`#331 <https://github.com/ros2/launch_ros/issues/331>`_)
* Contributors: Audrow Nash, Scott K Logan

0.22.0 (2022-11-02)
-------------------

0.21.0 (2022-09-13)
-------------------

0.20.0 (2022-04-29)
-------------------
* Fix long wait during shutdown in WaitForTopics (`#314 <https://github.com/ros2/launch_ros/issues/314>`_)
* Contributors: Keng12

0.19.2 (2022-04-08)
-------------------
* Add `hz` param to `talker.py` to fix wait_for_topic_launch_test (`#309 <https://github.com/ros2/launch_ros/issues/309>`_)
* Contributors: Shane Loretz

0.19.1 (2022-04-05)
-------------------

0.19.0 (2022-03-24)
-------------------

0.18.0 (2022-03-01)
-------------------

0.17.0 (2021-12-14)
-------------------
* Revert WaitForTopics (`#288 <https://github.com/ros2/launch_ros/issues/288>`_)
* Contributors: Jacob Perron

0.16.0 (2021-11-29)
-------------------
* Update maintainers in setup.py (`#287 <https://github.com/ros2/launch_ros/issues/287>`_)
* Move pytest entrypoints to own module (`#278 <https://github.com/ros2/launch_ros/issues/278>`_)
* Update package maintainers (`#284 <https://github.com/ros2/launch_ros/issues/284>`_)
* Check that future is done, and always call rclpy.shutdown (`#273 <https://github.com/ros2/launch_ros/issues/273>`_)
* Revert "launch testing : Wait for topics to publish (`#274 <https://github.com/ros2/launch_ros/issues/274>`_)" (`#276 <https://github.com/ros2/launch_ros/issues/276>`_)
* Contributors: Audrow Nash, Jorge Perez, Michel Hidalgo, Shane Loretz

0.15.0 (2021-10-07)
-------------------
* Add WaitForTopics utility for waiting on publishers (`#274 <https://github.com/ros2/launch_ros/issues/274>`_)
* Remove unused code, Future.result() already raises (`#270 <https://github.com/ros2/launch_ros/issues/270>`_)
* Add timeout to wait for service response in example (`#271 <https://github.com/ros2/launch_ros/issues/271>`_)
* Add examples (`#263 <https://github.com/ros2/launch_ros/issues/263>`_)
* Contributors: Aditya Pande, Shane Loretz

0.14.2 (2021-04-26)
-------------------
* Use underscores in setup.cfg instead of dashes. (`#227 <https://github.com/ros2/launch_ros/issues/227>`_)
* Contributors: Mike Purvis

0.14.1 (2021-04-12)
-------------------

0.14.0 (2021-04-06)
-------------------

0.13.0 (2021-01-25)
-------------------

0.12.0 (2020-12-08)
-------------------
* Merge pull request `#183 <https://github.com/ros2/launch_ros/issues/183>`_ from ros2/update-maintainers
* Move Pete to author, per clalancette
* Update the package.xml files with the latest Open Robotics maintainers
* Add pytest.ini so local tests don't display warning (`#152 <https://github.com/ros2/launch_ros/issues/152>`_)
* Contributors: Chris Lalancette, Michael Jeronimo

0.10.2 (2020-05-26)
-------------------
* Call LaunchROSTestModule with the new API. (`#150 <https://github.com/ros2/launch_ros/issues/150>`_)
* Contributors: Chris Lalancette

0.10.1 (2020-05-13)
-------------------

0.10.0 (2020-04-29)
-------------------
* Deprecated 'node_executable' parameter and replace with 'executable' (`#140 <https://github.com/ros2/launch_ros/issues/140>`_)
* Avoid deprecation warning, use from_parent (`#141 <https://github.com/ros2/launch_ros/issues/141>`_)
* Show error strings as part of the flake8 test (`#135 <https://github.com/ros2/launch_ros/issues/135>`_)
* Remove unused 'launch' import (`#133 <https://github.com/ros2/launch_ros/issues/133>`_)
* Enable implicit ROS startup by launch_ros actions  (`#128 <https://github.com/ros2/launch_ros/issues/128>`_)
* Fix launch_testing_ros example (`#121 <https://github.com/ros2/launch_ros/issues/121>`_)
* Contributors: Dirk Thomas, Jacob Perron, Michel Hidalgo

0.9.4 (2019-11-19)
------------------
* fix new linter warnings as of flake8-comprehensions 3.1.0 (`#94 <https://github.com/ros2/launch_ros/issues/94>`_)
* Contributors: Dirk Thomas

0.9.3 (2019-11-13)
------------------

0.9.2 (2019-10-23)
------------------
* Remove self.proc_output and ready_fn (`#90 <https://github.com/ros2/launch_ros/issues/90>`_)
* Add support for launching nodes not in a package (`#82 <https://github.com/ros2/launch_ros/issues/82>`_)
* Contributors: Michel Hidalgo, Peter Baughman

0.9.1 (2019-09-28)
------------------
* Make launch_testing_ros examples standalone. (`#80 <https://github.com/ros2/launch_ros/issues/80>`_)
* Contributors: Michel Hidalgo

0.9.0 (2019-09-25)
------------------
* install package manifest (`#71 <https://github.com/ros2/launch_ros/issues/71>`_)
* Do not import rclpy nor launch_ros at module level. (`#69 <https://github.com/ros2/launch_ros/issues/69>`_)
* Unindent setup.cfg options. (`#66 <https://github.com/ros2/launch_ros/issues/66>`_)
* Support launch_ros test runner in pytest (`#54 <https://github.com/ros2/launch_ros/issues/54>`_)
* Contributors: Dirk Thomas, Michel Hidalgo

0.8.4 (2019-05-30)
------------------

0.8.3 (2019-05-29)
------------------

0.8.2 (2019-05-20)
------------------
* fix example test logic (`#28 <https://github.com/ros2/launch_ros/issues/28>`_)
* Add custom LaunchTestRunner with ROS specific preamble (`#26 <https://github.com/ros2/launch_ros/issues/26>`_)
* Fix deprecation warnings (`#25 <https://github.com/ros2/launch_ros/issues/25>`_)
* Contributors: Dirk Thomas, Jacob Perron, Michel Hidalgo

0.8.1 (2019-05-08)
------------------
* try local import (`#20 <https://github.com/ros2/launch_ros/issues/20>`_)
* Merge apex_launchtest_ros functionality into launch_testing_ros (`#8 <https://github.com/ros2/launch_ros/issues/8>`_)
* Contributors: Dirk Thomas, Michel Hidalgo

0.8.0 (2019-04-14)
------------------
