Reference
=========

Everything below can be imported from ``launch_testing_ros``, except where another module is given.

Classes and functions
---------------------

.. list-table::
   :header-rows: 1

   * - Name
     - Use
   * - :class:`~launch_testing_ros.wait_for_topics.WaitForTopics`
     - Wait for messages on a list of topics
   * - :class:`~launch_testing_ros.actions.enable_rmw_isolation.EnableRmwIsolation`
     - Launch action: use a free ``ROS_DOMAIN_ID``
   * - :class:`~launch_testing_ros.message_pump.MessagePump`
     - Spin a node in a background thread
   * - :class:`~launch_testing_ros.data_republisher.DataRepublisher`
     - Change messages between two topics
   * - :func:`~launch_testing_ros.tools.output.basic_output_filter`
     - Filter out middleware lines from output
   * - :class:`~launch_testing_ros.test_runner.LaunchTestRunner`
     - Runner used by the ``rostest`` marker

``EnableRmwIsolation`` is in ``launch_testing_ros.actions``, and ``basic_output_filter`` in ``launch_testing_ros.tools``.

``WaitForTopics``
-----------------

.. code-block:: python

   WaitForTopics(topic_tuples, timeout=5.0, messages_received_buffer_length=10,
                 trigger=None, node_namespace=None, qos_profile=10)

.. list-table::
   :header-rows: 1

   * - Argument
     - Meaning
   * - ``topic_tuples``
     - List of ``(topic name, message type)``
   * - ``timeout``
     - Seconds for each of the two waits of ``wait()``
   * - ``messages_received_buffer_length``
     - Messages kept per topic
   * - ``trigger``
     - Called as ``trigger(node, *args, **kwargs)``
   * - ``node_namespace``
     - Namespace of the internal node
   * - ``qos_profile``
     - QoS profile or depth of the subscriptions

.. list-table::
   :header-rows: 1

   * - Method
     - Returns
   * - ``wait(*args, **kwargs)``
     - ``True`` if every topic got a message
   * - ``shutdown()``
     - Stops the node and its thread
   * - ``topics_received()``
     - Set of topics with messages
   * - ``topics_not_received()``
     - Set of topics without messages
   * - ``received_messages(topic)``
     - Kept messages of ``topic``, oldest first

``received_messages()`` raises ``KeyError`` for a topic that ``wait()`` has not subscribed to.
Used with ``with``, entering the block calls ``wait()`` and raises ``RuntimeError`` if it returns ``False``; leaving the block calls ``shutdown()``.

``DataRepublisher``
-------------------

.. code-block:: python

   DataRepublisher(node, listen_topic, publish_topic, msg_type, transform_fn)

``transform_fn`` receives each message from ``listen_topic`` and returns the message to publish on ``publish_topic``, or ``None`` to drop it.

.. list-table::
   :header-rows: 1

   * - Method
     - Returns
   * - ``get_num_received()``
     - Messages received
   * - ``get_num_republished()``
     - Messages published
   * - ``get_republished()``
     - Received messages that were republished
   * - ``shutdown()``
     - Destroys the subscription and the publisher

pytest
------

.. list-table::
   :header-rows: 1

   * - Marker
     - Use
   * - ``@pytest.mark.rostest``
     - Run with the ``launch_testing_ros`` runner
   * - ``@pytest.mark.launch_test``
     - Run with the ``launch_testing`` runner

The ``launch_testing_ros`` pytest plugin is registered as ``launch_ros`` and loads by itself when the package is installed.

Environment variables
---------------------

.. list-table::
   :header-rows: 1

   * - Variable
     - Effect
   * - ``RMW_TEST_FIXTURE_DISABLE_ISOLATION``
     - If set, ``EnableRmwIsolation`` does nothing
