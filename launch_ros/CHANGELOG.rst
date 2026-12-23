^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package launch_ros
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.31.1 (2026-12-23)
-------------------
* Update parameters typing to use recursive types (`#610 <https://github.com/ros2/launch_ros/issues/610>`_)
  Use a recursive TypeAlias for SomeParametersDict instead of the Any-typed _SomeParametersDict workaround, clean up the ParametersDict comment, modernize type annotations and mypy workarounds in normalize_parameters.py, and add a 3-level nested dictionary test case.
* Contributors: KimKyuHo

0.31.0 (2026-12-09)
-------------------
* Make the launch_ros node name unique across PID namespaces (`#603 <https://github.com/ros2/launch_ros/issues/603>`_)
  The node that launch_ros creates for its own use was named
  launch_ros\_<pid>. A PID is only unique within one PID namespace, so
  every `ros2 launch` running as the entrypoint of a container is PID 1
  and ends up as /launch_ros_1 in the same ROS graph.
  Build the name from the host name, the PID and a random suffix
  instead, as launch.substitutions.AnonName does. The random suffix is
  required because containers sharing the host network also share the
  host name.
  Fixes `#602 <https://github.com/ros2/launch_ros/issues/602>`_
  Co-authored-by: Claude Fable 5.2 <noreply@anthropic.com>
* Remove deprecated launch_ros.events.lifecycle.matches_node_name (`#601 <https://github.com/ros2/launch_ros/issues/601>`_)
  `launch_ros.events.lifecycle.matches_node_name()` has been deprecated
  since https://github.com/ros2/launch_ros/pull/282 (Humble) in favor of
  `launch_ros.events.matches_node_name()`.
* Remove stale default note from LifecycleNode docstring (`#600 <https://github.com/ros2/launch_ros/issues/600>`_)
  The `name` parameter of `LifecycleNode` has not had a default value
  since https://github.com/ros2/launch_ros/pull/190, so the docstring
  should not say that it defaults to `None` and that the default will be
  removed.
* Time out waiting for a LoadNode response in LoadComposableNodes (`#588 <https://github.com/ros2/launch_ros/issues/588>`_)
  _load_node waits on the service response with no deadline. If the response
  is lost, which rmw_fastrtps does when the server's response writer has not
  yet matched the client's response reader, the action blocks forever and
  test_load_node_with_param_file hangs until the pytest timeout.
  Add response_timeout, defaulting to 60 seconds, after which the request is
  logged as failed and abandoned. It is not re-sent, as the container may
  already have loaded the node. None keeps the old behavior.
* Contributors: Christophe Bedard, Michael Carroll, Tomoya Fujita

0.30.3 (2026-10-23)
-------------------

0.30.2 (2026-10-06)
-------------------
* Use the SPDX identifier Apache-2.0 in license declarations (`#578 <https://github.com/ros2/launch_ros/issues/578>`_)
* Release ROS adapter resources during shutdown (`#566 <https://github.com/ros2/launch_ros/issues/566>`_)
* Add ament-index resource substitution (`#522 <https://github.com/ros2/launch_ros/issues/522>`_)
* Contributors: Michael Carroll, Nathan Wiebe Neufeldt, ktyang

0.30.1 (2026-07-02)
-------------------
* fix: reject deprecated node-name frontend key (`#538 <https://github.com/ros2/launch_ros/issues/538>`_)
* Contributors: Lidang Jiang

0.30.0 (2026-05-07)
-------------------

0.29.7 (2026-04-09)
-------------------
* Fix flake8 (`#529 <https://github.com/ros2/launch_ros//issues/529>`_)
* correct typos (`#524 <https://github.com/ros2/launch_ros//issues/524>`_)
* Fix regression (`#521 <https://github.com/ros2/launch_ros//issues/521>`_)
* Fix rhel10 flake8 error (`#515 <https://github.com/ros2/launch_ros//issues/515>`_)
* Contributors: Auguste Lalande, Michael Carlstrom

0.29.6 (2026-02-09)
-------------------
* Compatiblity with 'Populate Transitions' `ros2/rcl#1269 <https://github.com/ros2/rcl/issues/1269>`_ (`#495 <https://github.com/ros2/launch_ros/issues/495>`_)
* Contributors: Jasper van Brakel

0.29.5 (2026-01-12)
-------------------
* remove importlib (`#508 <https://github.com/ros2/launch_ros/issues/508>`_)
* Contributors: Michael Carlstrom

0.29.4 (2025-11-07)
-------------------
* Make FindPackage substitutions a Path to get operator / (`#494 <https://github.com/ros2/launch_ros/issues/494>`_)
* Expose lifecycle_node (`#327 <https://github.com/ros2/launch_ros/issues/327>`_) (with test) (`#482 <https://github.com/ros2/launch_ros/issues/482>`_)
* Contributors: Emerson Knapp, Jasper van Brakel

0.29.3 (2025-10-17)
-------------------
* Expose composable_lifecycle_node in front-end (`#480 <https://github.com/ros2/launch_ros/issues/480>`_)
* Switch osrf_pycommon dependency to system package (`#431 <https://github.com/ros2/launch_ros/issues/431>`_)
* Fix SetUseSimTime for launch frontends (`#488 <https://github.com/ros2/launch_ros/issues/488>`_)
* Contributors: Christophe Bedard, Jasper van Brakel, Scott K Logan

0.29.2 (2025-07-29)
-------------------
* fix setuptools deprecations (`#475 <https://github.com/ros2/launch_ros/issues/475>`_)
* Contributors: mosfet80

0.29.1 (2025-06-19)
-------------------
* improve type readability in errors (`#469 <https://github.com/ros2/launch_ros/issues/469>`_)
* Fix: LoadComposableNodes fails to parse wildcard param files correctly (`#460 <https://github.com/ros2/launch_ros/issues/460>`_) (`#465 <https://github.com/ros2/launch_ros/issues/465>`_)
* Contributors: Emre Kuru, Kenji Brameld

0.29.0 (2025-04-25)
-------------------

0.28.1 (2025-04-18)
-------------------
* Remove the slash stripping since leading slash matters (`#456 <https://github.com/ros2/launch_ros/issues/456>`_)
* Fixing lifecycle node autostart issue `#445 <https://github.com/ros2/launch_ros/issues/445>`_ (`#449 <https://github.com/ros2/launch_ros/issues/449>`_)
* Change docstring markdown code blocks to RST (`#450 <https://github.com/ros2/launch_ros/issues/450>`_)
* Autostarting lifecycle nodes and example launch file demo (`#430 <https://github.com/ros2/launch_ros/issues/430>`_)
* Add YAML dumper representator for str type to keep quotes always. (`#436 <https://github.com/ros2/launch_ros/issues/436>`_)
* Mock launch components causing rosdoc2 to fail Python API (`#425 <https://github.com/ros2/launch_ros/issues/425>`_)
* Contributors: Christophe Bedard, Olivia/F.F., R Kent James, Steve Macenski, Tomoya Fujita

0.28.0 (2024-11-20)
-------------------
* Add ament_xmllint to the ament_python packages. (`#423 <https://github.com/ros2/launch_ros/issues/423>`_)
* Contributors: Chris Lalancette

0.27.3 (2024-10-03)
-------------------
* Fix url in setup.py (`#413 <https://github.com/ros2/launch_ros/issues/413>`_)
* Contributors: Wei HU

0.27.2 (2024-07-29)
-------------------

0.27.1 (2024-06-17)
-------------------

0.27.0 (2024-04-26)
-------------------

0.26.5 (2024-03-28)
-------------------
* Fix: typing. Iterable doesn't have __getitem_\_ (`#393 <https://github.com/ros2/launch_ros/issues/393>`_)
* Cleanup some type annotations. (`#392 <https://github.com/ros2/launch_ros/issues/392>`_)
* Contributors: Chris Lalancette, Matthijs van der Burgh

0.26.4 (2024-01-24)
-------------------

0.26.3 (2023-12-26)
-------------------

0.26.2 (2023-09-07)
-------------------
* Create py.typed to mark this library as typed (`#379 <https://github.com/ros2/launch_ros/issues/379>`_)
* Contributors: Jonas Otto

0.26.1 (2023-08-21)
-------------------
* Remove create_future implementation. (`#372 <https://github.com/ros2/launch_ros/issues/372>`_)
* Contributors: Chris Lalancette

0.26.0 (2023-07-11)
-------------------
* cache lookup of importlib metadata in Node action (`#365 <https://github.com/ros2/launch_ros/issues/365>`_)
* Get rid of unnecessary checks in composable_node_container. (`#364 <https://github.com/ros2/launch_ros/issues/364>`_)
* Contributors: Chris Lalancette, William Woodall

0.25.0 (2023-04-27)
-------------------

0.24.0 (2023-04-11)
-------------------
* Use SomeEntitiesType for type checking. (`#358 <https://github.com/ros2/launch_ros/issues/358>`_)
* Contributors: Chris Lalancette

0.23.0 (2023-02-14)
-------------------
* Fix normalize_parameters_dict for multiple nodes in the same namespace (`#347 <https://github.com/ros2/launch_ros/issues/347>`_)
* Implement None check for ComposableNodeContainer (`#341 <https://github.com/ros2/launch_ros/issues/341>`_)
* Add LifecyleTransition action (`#317 <https://github.com/ros2/launch_ros/issues/317>`_)
* Improve evaluate_paramenter_dict exceptions error message (`#320 <https://github.com/ros2/launch_ros/issues/320>`_)
* Ensure load_composable_nodes respects condition (`#339 <https://github.com/ros2/launch_ros/issues/339>`_)
* fix: return text value to avoid exception (`#338 <https://github.com/ros2/launch_ros/issues/338>`_)
* [rolling] Update maintainers - 2022-11-07 (`#331 <https://github.com/ros2/launch_ros/issues/331>`_)
* Contributors: Alexey Merzlyakov, Audrow Nash, Christoph Hellmann Santos, Daisuke Nishimatsu, Felipe Gomes de Melo, methylDragon

0.22.0 (2022-11-02)
-------------------
* RosTimer -> ROSTimer and PushRosNamespace -> PushROSNamespace, to follow PEP8 (`#326 <https://github.com/ros2/launch_ros/issues/326>`_)
* add SetROSLogDir action (`#325 <https://github.com/ros2/launch_ros/issues/325>`_)
* Contributors: William Woodall

0.21.0 (2022-09-13)
-------------------
* Support default values in parameter substitution (`#313 <https://github.com/ros2/launch_ros/issues/313>`_)
* Contributors: Kenji Miyake

0.20.0 (2022-04-29)
-------------------
* Run condition for composable nodes (`#311 <https://github.com/ros2/launch_ros/issues/311>`_)
* Contributors: Aditya Pande

0.19.2 (2022-04-08)
-------------------
* Fix importlib_metadata warning on Python 3.10. (`#307 <https://github.com/ros2/launch_ros/issues/307>`_)
* Contributors: Chris Lalancette

0.19.1 (2022-04-05)
-------------------

0.19.0 (2022-03-24)
-------------------
* Use correct namespace when evaluating parameter files for composable nodes (`#303 <https://github.com/ros2/launch_ros/issues/303>`_)
* Handle empty strings when evaluating parameters (`#300 <https://github.com/ros2/launch_ros/issues/300>`_)
* Contributors: Jacob Perron

0.18.0 (2022-03-01)
-------------------
* Add parameter substitution (`#297 <https://github.com/ros2/launch_ros/issues/297>`_)
* Contributors: Kenji Miyake

0.17.0 (2021-12-14)
-------------------

0.16.0 (2021-11-29)
-------------------
* fix bug in warning when an entry point fails to load (`#243 <https://github.com/ros2/launch_ros/issues/243>`_)
* More Helpful Error Messages (`#275 <https://github.com/ros2/launch_ros/issues/275>`_)
* Update maintainers in setup.py (`#287 <https://github.com/ros2/launch_ros/issues/287>`_)
* Set parameters from file for composable nodes (`#281 <https://github.com/ros2/launch_ros/issues/281>`_)
* Update package maintainers (`#284 <https://github.com/ros2/launch_ros/issues/284>`_)
* Update node name matcher (`#282 <https://github.com/ros2/launch_ros/issues/282>`_)
* Support both parameter file configurations for composable nodes (`#259 <https://github.com/ros2/launch_ros/issues/259>`_)
* Contributors: Aditya Pande, Audrow Nash, David V. Lu!!, Jacob Perron, Michel Hidalgo, Rebecca Butler, William Woodall

0.15.0 (2021-10-07)
-------------------
* Handle substitutions in RosTimer (`#264 <https://github.com/ros2/launch_ros/issues/264>`_)
* Add SetParametersFromFile action (`#260 <https://github.com/ros2/launch_ros/issues/260>`_)
* Properly support ros_args attribute through launch frontends (`#253 <https://github.com/ros2/launch_ros/issues/253>`_)
* Add 'push_ros_namespace' alias to 'push-ros-namespace' (`#250 <https://github.com/ros2/launch_ros/issues/250>`_)
* Add ros_arguments option to Node action (`#249 <https://github.com/ros2/launch_ros/issues/249>`_)
* Refactor RosTimer to extend TimerAction (`#248 <https://github.com/ros2/launch_ros/issues/248>`_)
* ROS Timer Action (`#244 <https://github.com/ros2/launch_ros/issues/244>`_)
* Support container in frontend (`#235 <https://github.com/ros2/launch_ros/issues/235>`_)
* Fix a small typo in a comment (`#237 <https://github.com/ros2/launch_ros/issues/237>`_)
* Better document parameter handling in Node (`#234 <https://github.com/ros2/launch_ros/issues/234>`_)
* Contributors: Aditya Pande, Chris Lalancette, Christophe Bedard, Felix Divo, Jacob Perron, Kenji Miyake, Rebecca Butler

0.14.2 (2021-04-26)
-------------------

0.14.1 (2021-04-12)
-------------------
* Support Python 3.8 importlib.metadata, declare dependency (`#229 <https://github.com/ros2/launch_ros/issues/229>`_)
* Contributors: Scott K Logan

0.14.0 (2021-04-06)
-------------------
* Add options extensions to ros2launch and extensibility to the node action (`#216 <https://github.com/ros2/launch_ros/issues/216>`_)
* Contributors: Geoffrey Biggs

0.13.0 (2021-01-25)
-------------------
* Make sure ParameterFile __del_\_ works without exception. (`#212 <https://github.com/ros2/launch_ros/issues/212>`_)
* Contributors: Chris Lalancette

0.12.0 (2020-12-08)
-------------------
* Fix docblock in LoadComposableNodes (`#207 <https://github.com/ros2/launch_ros/issues/207>`_)
* Validate complex attributes of 'node' action (`#198 <https://github.com/ros2/launch_ros/issues/198>`_)
* Node.__init_\_() executable and ComposableNode.__init_\_() plugin arguments aren't optional (`#197 <https://github.com/ros2/launch_ros/issues/197>`_)
* Remove constructors arguments deprecated since Foxy (`#190 <https://github.com/ros2/launch_ros/issues/190>`_)
* Make name and namespace mandatory in ComposableNodeContainer, remove deprecated alternatives (`#189 <https://github.com/ros2/launch_ros/issues/189>`_)
* Merge pull request `#183 <https://github.com/ros2/launch_ros/issues/183>`_ from ros2/update-maintainers
  Update the package.xml files with the latest Open Robotics maintainers
* Move previous maintainer to <author>
* Update the package.xml files with the latest Open Robotics maintainers
* Fix AttributeError when accessing component container name (`#177 <https://github.com/ros2/launch_ros/issues/177>`_)
* Handle any substitution types for SetParameter name argument (`#182 <https://github.com/ros2/launch_ros/issues/182>`_)
* Asynchronously wait for load node service response (`#174 <https://github.com/ros2/launch_ros/issues/174>`_)
* Fix case where list of composable nodes is zero (`#173 <https://github.com/ros2/launch_ros/issues/173>`_)
* Do not use event handler for loading composable nodes (`#170 <https://github.com/ros2/launch_ros/issues/170>`_)
* Fix race with launch context changes when loading composable nodes (`#166 <https://github.com/ros2/launch_ros/issues/166>`_)
* Substitutions in parameter files (`#168 <https://github.com/ros2/launch_ros/issues/168>`_)
* Fix documentation typo (`#167 <https://github.com/ros2/launch_ros/issues/167>`_)
* Fix problems when parsing a `Command` `Substitution` as a parameter value (`#137 <https://github.com/ros2/launch_ros/issues/137>`_)
* Add a way to set remapping rules for all nodes in the same scope (`#163 <https://github.com/ros2/launch_ros/issues/163>`_)
* Resolve libyaml warning when loading parameters from file (`#161 <https://github.com/ros2/launch_ros/issues/161>`_)
* Fix ComposableNode ignoring PushRosNamespace actions (`#162 <https://github.com/ros2/launch_ros/issues/162>`_)
* Add a SetParameter action that sets a parameter to all nodes in the same scope (`#158 <https://github.com/ros2/launch_ros/issues/158>`_)
* Make namespace parameter mandatory in LifecycleNode constructor (`#157 <https://github.com/ros2/launch_ros/issues/157>`_)
* Avoid using a wildcard to specify parameters if possible (`#154 <https://github.com/ros2/launch_ros/issues/154>`_)
* Fix no specified namespace (`#153 <https://github.com/ros2/launch_ros/issues/153>`_)
* Add pytest.ini so local tests don't display warning (`#152 <https://github.com/ros2/launch_ros/issues/152>`_)
* Contributors: Chris Lalancette, Dereck Wonnacott, Ivan Santiago Paunovic, Jacob Perron, Michael Jeronimo

0.10.2 (2020-05-26)
-------------------

0.10.1 (2020-05-13)
-------------------
* Fix new flake8 errors (`#148 <https://github.com/ros2/launch_ros/issues/148>`_)
* Contributors: Michel Hidalgo

0.10.0 (2020-04-29)
-------------------
* Avoid using sys.argv in rclpy.init (`#144 <https://github.com/ros2/launch_ros/issues/144>`_)
* Deprecated 'node_executable' parameter and replace with 'executable' (`#140 <https://github.com/ros2/launch_ros/issues/140>`_)
* Bump node_name warning stacklevel (`#138 <https://github.com/ros2/launch_ros/issues/138>`_)
* More verbose test_flake8 error messages (same as `ros2/launch_ros#135 <https://github.com/ros2/launch_ros/issues/135>`_)
* Enable implicit ROS startup by launch_ros actions  (`#128 <https://github.com/ros2/launch_ros/issues/128>`_)
* Add warning message when launching Non-Uniquely Named Nodes (`#127 <https://github.com/ros2/launch_ros/issues/127>`_)
* Rename node-related parameters (`#122 <https://github.com/ros2/launch_ros/issues/122>`_)
* Fix LoadComposableNodes action so that loading happens asynchronously (`#113 <https://github.com/ros2/launch_ros/issues/113>`_)
* Fix frontend topic remapping (`#111 <https://github.com/ros2/launch_ros/issues/111>`_)
* Check for shutdown while waiting for a service response to avoid hang during shutdown (`#104 <https://github.com/ros2/launch_ros/issues/104>`_)
* Fix misleading deprecated warnings when using launch arguments (`#106 <https://github.com/ros2/launch_ros/issues/106>`_)
* Use imperative mood in constructor docstrings (`#103 <https://github.com/ros2/launch_ros/issues/103>`_)
* Maintain order of parameters regarding name and from (`#99 <https://github.com/ros2/launch_ros/issues/99>`_)
* Allow separate launch composition (`#77 <https://github.com/ros2/launch_ros/issues/77>`_)
* Fix push-ros-namespace in xml/yaml launch files (`#100 <https://github.com/ros2/launch_ros/issues/100>`_)
* Pass the node-name attribute through the substitution parser (`#101 <https://github.com/ros2/launch_ros/issues/101>`_)
* Add pid to launch_ros node name as suffix (`#98 <https://github.com/ros2/launch_ros/issues/98>`_)
* Contributors: Brian Ezequiel Marchi, Brian Marchi, Dirk Thomas, Eric Fang, Grey, Ivan Santiago Paunovic, Jacob Perron, Miaofei Mei, Michel Hidalgo, Shane Loretz, Steven! Ragnarök, William Woodall

0.9.4 (2019-11-19)
------------------
* fix new linter warnings as of flake8-comprehensions 3.1.0 (`#94 <https://github.com/ros2/launch_ros/issues/94>`_)
* Contributors: Dirk Thomas

0.9.3 (2019-11-13)
------------------

0.9.2 (2019-10-23)
------------------
* Fix launch_ros.actions.Node parsing function (`#83 <https://github.com/ros2/launch_ros/issues/83>`_)
* Add support for launching nodes not in a package (`#82 <https://github.com/ros2/launch_ros/issues/82>`_)
* Contributors: Michel Hidalgo

0.9.1 (2019-09-28)
------------------

0.9.0 (2019-09-25)
------------------
* Refactor Node parse() function. (`#73 <https://github.com/ros2/launch_ros/issues/73>`_)
* Handle zero-width string parameters. (`#72 <https://github.com/ros2/launch_ros/issues/72>`_)
* Promote special CLI rules to flags (`#68 <https://github.com/ros2/launch_ros/issues/68>`_)
* Add substitution for finding package share directory (`#57 <https://github.com/ros2/launch_ros/issues/57>`_)
* Use of -r/--remap flags where appropriate. (`#59 <https://github.com/ros2/launch_ros/issues/59>`_)
* install package marker and manifest (`#62 <https://github.com/ros2/launch_ros/issues/62>`_)
* Adapt to '--ros-args ... [--]'-based ROS args extraction (`#52 <https://github.com/ros2/launch_ros/issues/52>`_)
* Use node namespace if no other was specified (`#51 <https://github.com/ros2/launch_ros/issues/51>`_)
* [launch frontend] Rename some tag attributes (`#47 <https://github.com/ros2/launch_ros/issues/47>`_)
* Fix PushRosNamespace action (`#44 <https://github.com/ros2/launch_ros/issues/44>`_)
* Add PushRosNamespace action (`#42 <https://github.com/ros2/launch_ros/issues/42>`_)
* Add frontend parsing methods for Node, ExecutableInPackage and FindPackage substitution (`#23 <https://github.com/ros2/launch_ros/issues/23>`_)
* Restrict yaml loading in evaluate_parameters (`#33 <https://github.com/ros2/launch_ros/issues/33>`_)
* Fix typo
* Use wildcard syntax in generated parameter YAML files (`#35 <https://github.com/ros2/launch_ros/issues/35>`_)
* Contributors: Dan Rose, Dirk Thomas, Jacob Perron, Michel Hidalgo, Scott K Logan, ivanpauno

0.8.4 (2019-05-30)
------------------
* Update usage of 'noqa' for imports (`#32 <https://github.com/ros2/launch_ros/issues/32>`_)
* Contributors: Jacob Perron

0.8.3 (2019-05-29)
------------------
* Added the ``FindPackage`` substitution. (`#22 <https://github.com/ros2/launch_ros/issues/22>`_)
* Changed interpretation of Parameter values which are passed to ``Node()`` so that they get evaluated by yaml rules. (`#31 <https://github.com/ros2/launch_ros/issues/31>`_)
* Contributors: Shane Loretz, ivanpauno

0.8.2 (2019-05-20)
------------------
* Fix deprecation warnings (`#25 <https://github.com/ros2/launch_ros/issues/25>`_)
* Corrected matches_action usage in lifecycle_pub_sub example (`#21 <https://github.com/ros2/launch_ros/issues/21>`_)
* Contributors: Jacob Perron, ivanpauno

0.8.1 (2019-05-08)
------------------

0.8.0 (2019-04-14)
------------------
* Make 'ros2 launch' work again. (`launch #201 <https://github.com/ros2/launch_ros/issues/201>`_)
* Added LaunchLogger class (`launch #145 <https://github.com/ros2/launch/issues/145>`_)
* Changed logger.warn (deprecated) to logger.warning. (`launch #199 <https://github.com/ros2/launch/issues/199>`_)
* Added Plumb rclpy.init context to get_default_launch_description. (`launch #193 <https://github.com/ros2/launch/issues/193>`_)
* Added normalize_parameters and evaluate_paramters. (`launch #192 <https://github.com/ros2/launch/issues/192>`_)
* Added normalize_remap_rule and types. (`launch #173 <https://github.com/ros2/launch/issues/173>`_)
* Contributors: Chris Lalancette, Dirk Thomas, Jacob Perron, Peter Baughman, Shane Loretz

0.7.3 (2018-12-13)
------------------

0.7.2 (2018-12-06)
------------------

0.7.1 (2018-11-16)
------------------
* Fixed setup.py versions (`#155 <https://github.com/ros2/launch/issues/155>`_)
* Contributors: Steven! Ragnarök

0.7.0 (2018-11-16)
------------------
* Renamed transitions to match changes in ``lifecycle_msgs`` (`launch #153 <https://github.com/ros2/launch/issues/153>`_)
  * TRANSITION_SHUTDOWN was deleted in ``lifecycle_msgs/msg/Transition.msg``
  * Align with the code changes from https://github.com/ros2/rcl_interfaces/commit/852a37ba3ae0f7e58f4314fa432a8ea7f0cbf639
  * Signed-off-by: Chris Ye <chris.ye@intel.com>
* Added 'handle_once' property for unregistering an EventHandler after one event (`#141 <https://github.com/ros2/launch/issues/141>`_)
* Added support for passing parameters as a dictionary to a Node (`launch #138 <https://github.com/ros2/launch/issues/138>`_)
* Made various fixes and added tests for remappings passed to Node actions (`launch #137 <https://github.com/ros2/launch/issues/137>`_)
* Added ability to pass parameter files to Node actions (`#135 <https://github.com/ros2/launch/issues/135>`_)
* Added ability to define and pass launch arguments to launch files (`#123 <https://github.com/ros2/launch/issues/123>`_)
  * See changelog in ``launch`` for details.
  * Signed-off-by: William Woodall <william@osrfoundation.org>
* Contributors: Chris Ye, Jacob Perron, William Woodall, dhood

0.6.0 (2018-08-20)
------------------
* Fixed a bug where launch would hang on exit by destroying the rclpy node on shutdown (`#124 <https://github.com/ros2/launch/issues/124>`_)
  * Signed-off-by: William Woodall <william@osrfoundation.org>
* Fixed a race condition in emitting events by using loop.call_soon_threadsafe() (`#119 <https://github.com/ros2/launch/issues/119>`_)
  * Signed-off-by: William Woodall <william@osrfoundation.org>
* Contributors: William Woodall

0.5.2 (2018-07-17)
------------------

0.5.1 (2018-06-27)
------------------
* Various Windows fixes. (`#87 <https://github.com/ros2/launch/issues/87>`_)
* Contributors: William Woodall

0.5.0 (2018-06-19)
------------------
* Changed to use variable typing in comments to support python 3.5 (`#81 <https://github.com/ros2/launch/issues/81>`_)
* First commit of the ROS specific launch API (`#75 <https://github.com/ros2/launch/issues/75>`_)
  * ROS specific functionality for the new launch API.
* Contributors: William Woodall, dhood
