Using ros2 launch
=================

``ros2launch`` provides the ``ros2 launch`` command, which runs a launch file:
a description of the nodes and processes to start, written in Python, XML or
YAML.
The launch file format itself is documented in
`launch <https://docs.ros.org/en/rolling/p/launch/>`_ and
`launch_ros <https://docs.ros.org/en/rolling/p/launch_ros/>`_.

.. contents::
   :local:

Running a launch file
---------------------

There are two ways to tell ``ros2 launch`` which file to run:

From a package
   ``ros2 launch <package> <file name> [name:=value ...]``

   The file is searched by name in the ``share`` directory of the package and
   in all its subdirectories, usually ``share/<package>/launch``.
   The name must match exactly one file; if there are two files with the same
   name in different subdirectories, ``ros2 launch`` stops with an error that
   lists both.

From a path
   ``ros2 launch <path to the file> [name:=value ...]``

   If the first argument is an existing file, it is run directly, and the
   package is not needed.

If the file name is missing after a package name, ``ros2 launch`` stops and
lists the launch files of the package.
A path to a file that does not exist, or to a directory, is reported as such
and not looked up as a package name.

.. image:: images/resolve_and_run.png
   :alt: ros2 launch checks whether the first argument is a file. If not, it
         searches the package share directory for the file name. The file is
         loaded by its extension and then printed, or run by the launch
         service.

Launch arguments
----------------

Arguments declared in the launch file are given as ``name:=value`` after the
file name.
If the same argument is given twice, the last one wins.
An argument without ``:=`` is an error:

.. code-block:: console

   $ ros2 launch talker_listener.launch.py topic=greetings
   malformed launch argument 'topic=greetings', expected format '<name>:=<value>'

To see which arguments a launch file accepts, with their description and
default value, use ``--show-args``.

Formats
-------

The format is chosen by the extension of the file:

* ``.py``: a Python file with a ``generate_launch_description()`` function.
* ``.xml``: the XML format, from ``launch_xml``.
* ``.yaml`` or ``.yml``: the YAML format, from ``launch_yaml``.

The usual names end in ``.launch.py``, ``.launch.xml`` and ``.launch.yaml``.
A file with another extension, or none, is tried with every format.

Options
-------

``-s``, ``--show-args``, ``--show-arguments``
   Print the arguments of the launch file and exit.
   Arguments declared inside a condition are marked with ``*``.

``-p``, ``--print``, ``--print-description``
   Print the tree of actions of the launch file and exit, without running it.
   Can't be combined with ``--show-args``.

``--launch-prefix``, ``--prefix``
   A command to put before every executable, for example ``'nice -n 10'`` or
   ``'xterm -e gdb -ex run --args'``.
   Use quotes if it contains spaces.

``--launch-prefix-filter``, ``--prefix-filter``
   A regular expression: apply ``--launch-prefix`` only to the executables
   whose name matches.
   It needs ``--launch-prefix``.

``-a``, ``--show-all-subprocesses-output``
   Show the output of every process on the screen, also of the ones that are
   configured to send it only to the log file (``output='log'``).

``-f``, ``--log-file-name``
   Name of the launch log file, by default ``launch``.
   ``.log`` is added if missing.

``-d``, ``--debug``
   Debug mode: print every event that the launch system processes.

``-n``, ``--noninteractive``
   Run without a terminal.
   On shutdown, launch then always sends ``SIGINT`` to its processes itself,
   which is needed when a script stops launch by signaling only the
   ``ros2 launch`` process.
   This is the default when the standard input is not a terminal.

Other packages can add options with the ``ros2launch.option`` extension point.

Logs
----

Each run creates a new directory under ``~/.ros/log`` (or under
``$ROS_LOG_DIR`` or ``$ROS_HOME/log`` when they are set), named after the date,
the host and the process id.
The first line of the output gives its path:

.. code-block:: console

   [INFO] [launch]: All log files can be found below ~/.ros/log/2026-12-15-18-33-21-242046-robot1-600222

The launch log file, ``launch.log`` by default, has everything that launch
printed.

Stopping
--------

``Ctrl+C`` stops all the processes and then ``ros2 launch``.

Exit code
---------

``ros2 launch`` exits with:

* ``0`` when it stops normally, for example after ``Ctrl+C``, or when all its
  processes have finished, even if some of them failed;
* ``1`` when the launch file can't be found or loaded, an argument is
  malformed, or an exception is raised while launching, for example for an
  executable that does not exist.

Shell completion
----------------

With ``argcomplete`` installed and enabled for ``ros2``, the ``Tab`` key
completes package names and paths after ``ros2 launch``, and launch file names
after a package name.
