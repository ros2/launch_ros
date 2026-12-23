^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package test_launch_ros
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
* Cap thread_num in test_component_container at the CPU count (`#609 <https://github.com/ros2/launch_ros/issues/609>`_)
* Time out waiting for a LoadNode response in LoadComposableNodes (`#588 <https://github.com/ros2/launch_ros/issues/588>`_)
  _load_node waits on the service response with no deadline. If the response
  is lost, which rmw_fastrtps does when the server's response writer has not
  yet matched the client's response reader, the action blocks forever and
  test_load_node_with_param_file hangs until the pytest timeout.
  Add response_timeout, defaulting to 60 seconds, after which the request is
  logged as failed and abandoned. It is not re-sent, as the container may
  already have loaded the node. None keeps the old behavior.
* Contributors: Michael Carroll, Tomoya Fujita

0.30.3 (2026-10-23)
-------------------

0.30.2 (2026-10-06)
-------------------
* Use the SPDX identifier Apache-2.0 in license declarations (`#578 <https://github.com/ros2/launch_ros/issues/578>`_)
* Release ROS adapter resources during shutdown (`#566 <https://github.com/ros2/launch_ros/issues/566>`_)
* Add ament-index resource substitution (`#522 <https://github.com/ros2/launch_ros/issues/522>`_)
* Enable rmw test isolation (`#567 <https://github.com/ros2/launch_ros/issues/567>`_)
* test: add regression test for isolated component_container load race (`#563 <https://github.com/ros2/launch_ros/issues/563>`_)
* Contributors: Michael Carroll, Nathan Wiebe Neufeldt, Tony Najjar, ktyang, yadunund

0.30.1 (2026-07-02)
-------------------

0.30.0 (2026-05-07)
-------------------
* Add tests for new component container refactor (`#536 <https://github.com/ros2/launch_ros/issues/536>`_)
* Contributors: Skyler Medeiros

0.29.7 (2026-04-09)
-------------------
* Surpressing multi-threaded process warning from flake8. (`#520 <https://github.com/ros2/launch_ros//issues/520>`_)
* correct typos (`#524 <https://github.com/ros2/launch_ros//issues/524>`_)
* set PYTHONUNBUFFERED to 1 to avoid hangs due to lost buffers (`#519 <https://github.com/ros2/launch_ros//issues/519>`_)
* Contributors: Auguste Lalande, Clara Berendsen, Tomoya Fujita

0.29.6 (2026-02-09)
-------------------

0.29.5 (2026-01-12)
-------------------

0.29.4 (2025-11-07)
-------------------
* Make FindPackage substitutions a Path to get operator / (`#494 <https://github.com/ros2/launch_ros/issues/494>`_)
* Expose lifecycle_node (`#327 <https://github.com/ros2/launch_ros/issues/327>`_) (with test) (`#482 <https://github.com/ros2/launch_ros/issues/482>`_)
* Contributors: Emerson Knapp, Jasper van Brakel

0.29.3 (2025-10-17)
-------------------
* Switch osrf_pycommon dependency to system package (`#431 <https://github.com/ros2/launch_ros/issues/431>`_)
* Fix SetUseSimTime for launch frontends (`#488 <https://github.com/ros2/launch_ros/issues/488>`_)
* Contributors: Christophe Bedard, Scott K Logan

0.29.2 (2025-07-29)
-------------------
* fix setuptools deprecations (`#475 <https://github.com/ros2/launch_ros/issues/475>`_)
* Contributors: mosfet80

0.29.1 (2025-06-19)
-------------------
* Fix: LoadComposableNodes fails to parse wildcard param files correctly (`#460 <https://github.com/ros2/launch_ros/issues/460>`_) (`#465 <https://github.com/ros2/launch_ros/issues/465>`_)
* Contributors: Emre Kuru

0.29.0 (2025-04-25)
-------------------

0.28.1 (2025-04-18)
-------------------
* Add python3-pytest-timeout to test_launch_ros. (`#454 <https://github.com/ros2/launch_ros/issues/454>`_)
* Autostarting lifecycle nodes and example launch file demo (`#430 <https://github.com/ros2/launch_ros/issues/430>`_)
* Contributors: Steve Macenski, Tomoya Fujita

0.28.0 (2024-11-20)
-------------------
* Add ament_xmllint to the ament_python packages. (`#423 <https://github.com/ros2/launch_ros/issues/423>`_)
* Contributors: Chris Lalancette

0.27.3 (2024-10-03)
-------------------
* Add in a timeout for test_launch_ros. (`#417 <https://github.com/ros2/launch_ros/issues/417>`_)
* Fix url in setup.py (`#413 <https://github.com/ros2/launch_ros/issues/413>`_)
* Contributors: Chris Lalancette, Wei HU

0.27.2 (2024-07-29)
-------------------
* Revamp the test_load_composable_nodes test. (`#403 <https://github.com/ros2/launch_ros/issues/403>`_)
* Switch to use rclpy.init context manager. (`#402 <https://github.com/ros2/launch_ros/issues/402>`_)
* Contributors: Chris Lalancette

0.27.1 (2024-06-17)
-------------------

0.27.0 (2024-04-26)
-------------------

0.26.5 (2024-03-28)
-------------------
* Small fixes for modern flake8. (`#395 <https://github.com/ros2/launch_ros/issues/395>`_)
* Contributors: Chris Lalancette

0.26.4 (2024-01-24)
-------------------
* add "--log-file-name" command line argument for test. (`#387 <https://github.com/ros2/launch_ros/issues/387>`_)
* Contributors: Tomoya Fujita

0.26.3 (2023-12-26)
-------------------

0.26.2 (2023-09-07)
-------------------

0.26.1 (2023-08-21)
-------------------

0.26.0 (2023-07-11)
-------------------
* Fix an assert in the test_launch_ros tests. (`#367 <https://github.com/ros2/launch_ros/issues/367>`_)
* Fix misspelled "receive". (`#362 <https://github.com/ros2/launch_ros/issues/362>`_)
* Contributors: Chris Lalancette

0.25.0 (2023-04-27)
-------------------

0.24.0 (2023-04-11)
-------------------
* Enable document generation using rosdoc2 (`#359 <https://github.com/ros2/launch_ros/issues/359>`_)
* Contributors: Yadu

0.23.0 (2023-02-14)
-------------------
* Fix normalize_parameters_dict for multiple nodes in the same namespace (`#347 <https://github.com/ros2/launch_ros/issues/347>`_)
* Implement None check for ComposableNodeContainer (`#341 <https://github.com/ros2/launch_ros/issues/341>`_)
* Add LifecyleTransition action (`#317 <https://github.com/ros2/launch_ros/issues/317>`_)
* Ensure load_composable_nodes respects condition (`#339 <https://github.com/ros2/launch_ros/issues/339>`_)
* [rolling] Update maintainers - 2022-11-07 (`#331 <https://github.com/ros2/launch_ros/issues/331>`_)
* Contributors: Alexey Merzlyakov, Audrow Nash, Christoph Hellmann Santos, methylDragon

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
* Load composable nodes in sequence (`#315 <https://github.com/ros2/launch_ros/issues/315>`_)
* Contributors: Aditya Pande, Shane Loretz

0.19.2 (2022-04-08)
-------------------

0.19.1 (2022-04-05)
-------------------
* Increase test time tolerance (`#305 <https://github.com/ros2/launch_ros/issues/305>`_)
* Contributors: Jorge Perez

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
* More Helpful Error Messages (`#275 <https://github.com/ros2/launch_ros/issues/275>`_)
* Update maintainers in setup.py (`#287 <https://github.com/ros2/launch_ros/issues/287>`_)
* Set parameters from file for composable nodes (`#281 <https://github.com/ros2/launch_ros/issues/281>`_)
* Update package maintainers (`#284 <https://github.com/ros2/launch_ros/issues/284>`_)
* Update node name matcher (`#282 <https://github.com/ros2/launch_ros/issues/282>`_)
* Support both parameter file configurations for composable nodes (`#259 <https://github.com/ros2/launch_ros/issues/259>`_)
* Contributors: Aditya Pande, Audrow Nash, David V. Lu!!, Jacob Perron, Michel Hidalgo, Rebecca Butler

0.15.0 (2021-10-07)
-------------------
* Shutdown context after test (`#267 <https://github.com/ros2/launch_ros/issues/267>`_)
* Handle substitutions in RosTimer (`#264 <https://github.com/ros2/launch_ros/issues/264>`_)
* Add SetParametersFromFile action (`#260 <https://github.com/ros2/launch_ros/issues/260>`_)
* Properly support ros_args attribute through launch frontends (`#253 <https://github.com/ros2/launch_ros/issues/253>`_)
* Add 'push_ros_namespace' alias to 'push-ros-namespace' (`#250 <https://github.com/ros2/launch_ros/issues/250>`_)
* Add ros_arguments option to Node action (`#249 <https://github.com/ros2/launch_ros/issues/249>`_)
* ROS Timer Action (`#244 <https://github.com/ros2/launch_ros/issues/244>`_)
* Support container in frontend (`#235 <https://github.com/ros2/launch_ros/issues/235>`_)
* Contributors: Aditya Pande, Christophe Bedard, Jacob Perron, Kenji Miyake, Rebecca Butler

0.14.2 (2021-04-26)
-------------------

0.14.1 (2021-04-12)
-------------------
* Add a package marker to test_launch_ros. (`#226 <https://github.com/ros2/launch_ros/issues/226>`_)
* Contributors: Chris Lalancette

0.14.0 (2021-04-06)
-------------------

0.13.0 (2021-01-25)
-------------------
* Re-order shutdown vs node destruction (`#213 <https://github.com/ros2/launch_ros/issues/213>`_)
* Contributors: Scott K Logan

0.12.0 (2020-12-08)
-------------------
* Increase test_composable_node_container timeout (`#195 <https://github.com/ros2/launch_ros/issues/195>`_)
* Remove constructors arguments deprecated since Foxy (`#190 <https://github.com/ros2/launch_ros/issues/190>`_)
* Merge pull request `#183 <https://github.com/ros2/launch_ros/issues/183>`_ from ros2/update-maintainers
* Move previous maintainer to <author>
* Update the package.xml files with the latest Open Robotics maintainers
* Handle any substitution types for SetParameter name argument (`#182 <https://github.com/ros2/launch_ros/issues/182>`_)
* Address security bug in yaml loading (`#175 <https://github.com/ros2/launch_ros/issues/175>`_)
* Resolve TODO in test (`#172 <https://github.com/ros2/launch_ros/issues/172>`_)
* Fix case where list of composable nodes is zero (`#173 <https://github.com/ros2/launch_ros/issues/173>`_)
* Do not use event handler for loading composable nodes (`#170 <https://github.com/ros2/launch_ros/issues/170>`_)
* Fix race with launch context changes when loading composable nodes (`#166 <https://github.com/ros2/launch_ros/issues/166>`_)
* Substitutions in parameter files (`#168 <https://github.com/ros2/launch_ros/issues/168>`_)
* Fix problems when parsing a `Command` `Substitution` as a parameter value (`#137 <https://github.com/ros2/launch_ros/issues/137>`_)
* Drop double single-quoted params. (`#164 <https://github.com/ros2/launch_ros/issues/164>`_)
* Add a way to set remapping rules for all nodes in the same scope (`#163 <https://github.com/ros2/launch_ros/issues/163>`_)
* Fix ComposableNode ignoring PushRosNamespace actions (`#162 <https://github.com/ros2/launch_ros/issues/162>`_)
* Add a SetParameter action that sets a parameter to all nodes in the same scope (`#158 <https://github.com/ros2/launch_ros/issues/158>`_)
* Make namespace parameter mandatory in LifecycleNode constructor (`#157 <https://github.com/ros2/launch_ros/issues/157>`_)
* Avoid using a wildcard to specify parameters if possible (`#154 <https://github.com/ros2/launch_ros/issues/154>`_)
* Remove the loop parameter from async.sleep. (`#155 <https://github.com/ros2/launch_ros/issues/155>`_)
* Fix no specified namespace (`#153 <https://github.com/ros2/launch_ros/issues/153>`_)
* Fix test_node_frontend (`#146 <https://github.com/ros2/launch_ros/issues/146>`_)
* Add pytest.ini so local tests don't display warning (`#152 <https://github.com/ros2/launch_ros/issues/152>`_)
* Contributors: Chris Lalancette, Dan Rose, Ivan Santiago Paunovic, Jacob Perron, Michael Jeronimo, Michel Hidalgo, Víctor Mayoral Vilches

0.10.2 (2020-05-26)
-------------------

0.10.1 (2020-05-13)
-------------------
* Clean up various pytest warnings (`#143 <https://github.com/ros2/launch_ros/issues/143>`_)
* Contributors: Michael Carroll

0.10.0 (2020-04-29)
-------------------
* Deprecated 'node_executable' parameter and replace with 'executable' (`#140 <https://github.com/ros2/launch_ros/issues/140>`_)
* More verbose test_flake8 error messages (same as `ros2/launch_ros#135 <https://github.com/ros2/launch_ros/issues/135>`_)
* Enable implicit ROS startup by launch_ros actions.  (`#128 <https://github.com/ros2/launch_ros/issues/128>`_)
* Fix flake8 linter errors (`#130 <https://github.com/ros2/launch_ros/issues/130>`_)
* Add warning message when launching Non-Uniquely Named Nodes (`#127 <https://github.com/ros2/launch_ros/issues/127>`_)
* Rename node-related parameters (`#122 <https://github.com/ros2/launch_ros/issues/122>`_)
* Fix frontend topic remapping (`#111 <https://github.com/ros2/launch_ros/issues/111>`_)
* Maintain order of parameters regarding name and from (`#99 <https://github.com/ros2/launch_ros/issues/99>`_)
* Fix push-ros-namespace in xml/yaml launch files (`#100 <https://github.com/ros2/launch_ros/issues/100>`_)
* Contributors: Brian Marchi, Dirk Thomas, Ivan Santiago Paunovic, Jacob Perron, Miaofei Mei, Michel Hidalgo

0.9.4 (2019-11-19)
------------------

0.9.3 (2019-11-13)
------------------
* Install package.xml (`#92 <https://github.com/ros2/launch_ros/issues/92>`_)
* Contributors: Gaël Écorchard

0.9.2 (2019-10-23)
------------------
* Fix launch_ros.actions.Node parsing function (`#83 <https://github.com/ros2/launch_ros/issues/83>`_)
* Contributors: Michel Hidalgo

0.9.1 (2019-09-28)
------------------

0.9.0 (2019-09-25)
------------------
* Handle zero-width string parameters. (`#72 <https://github.com/ros2/launch_ros/issues/72>`_)
* Add substitution for finding package share directory (`#57 <https://github.com/ros2/launch_ros/issues/57>`_)
* Adapt to '--ros-args ... [--]'-based ROS args extraction (`#52 <https://github.com/ros2/launch_ros/issues/52>`_)
* Use node namespace if no other was specified (`#51 <https://github.com/ros2/launch_ros/issues/51>`_)
* [launch frontend] Rename some tag attributes (`#47 <https://github.com/ros2/launch_ros/issues/47>`_)
* Fix PushRosNamespace action (`#44 <https://github.com/ros2/launch_ros/issues/44>`_)
* Add PushRosNamespace action (`#42 <https://github.com/ros2/launch_ros/issues/42>`_)
* Add frontend parsing methods for Node, ExecutableInPackage and FindPackage substitution (`#23 <https://github.com/ros2/launch_ros/issues/23>`_)
* Restrict yaml loading in evaluate_parameters (`#33 <https://github.com/ros2/launch_ros/issues/33>`_)
* Use wildcard syntax in generated parameter YAML files (`#35 <https://github.com/ros2/launch_ros/issues/35>`_)
* Contributors: Jacob Perron, Michel Hidalgo, Scott K Logan, ivanpauno

0.8.4 (2019-05-30)
------------------

0.8.3 (2019-05-29)
------------------
* Added the ``FindPackage`` substitution. (`#22 <https://github.com/ros2/launch_ros/issues/22>`_)
* Changed interpretation of Parameter values which are passed to ``Node()`` so that they get evaluated by yaml rules. (`#31 <https://github.com/ros2/launch_ros/issues/31>`_)
* Contributors: Shane Loretz, ivanpauno

0.8.2 (2019-05-20)
------------------

0.8.1 (2019-05-08)
------------------

0.8.0 (2019-04-14)
------------------
* Added normalize_parameters and evaluate_paramters. (`#192 <https://github.com/ros2/launch/issues/192>`_)
* Added normalize_remap_rule and types. (`launch #173 <https://github.com/ros2/launch/issues/173>`_)
* Added support for required nodes. (`#179 <https://github.com/ros2/launch/issues/179>`_)
* Contributors: Kyle Fazzari, Shane Loretz

0.7.3 (2018-12-13)
------------------

0.7.2 (2018-12-06)
------------------

0.7.1 (2018-11-16)
------------------
* Fixed setup.py versions (`launch #155 <https://github.com/ros2/launch/issues/155>`_)
* Contributors: Steven! Ragnarök

0.7.0 (2018-11-16)
------------------
* Fixed a bug to ensure that shutdown event is handled correctly (`launch #154 <https://github.com/ros2/launch/issues/154>`_)
  * There was a potential race condition in between when the shutdown event is emitted and the rest of the shutdown handling code.
  * This introduces an additional await to ensure that the event is emitted before proceeding.
* Added support for passing parameters as a dictionary to a Node (`#138 <https://github.com/ros2/launch/issues/138>`_)
* Made various fixes and added tests for remappings passed to Node actions (`launch #137 <https://github.com/ros2/launch/issues/137>`_)
* Added ability to pass parameter files to Node actions (`#135 <https://github.com/ros2/launch/issues/135>`_)
* Contributors: Michael Carroll, dhood
