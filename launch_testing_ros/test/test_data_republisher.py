# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import time

from launch_testing_ros import DataRepublisher

import pytest
import rclpy
import rclpy.executors

from std_msgs.msg import String


@pytest.fixture
def node():
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('test_data_republisher', context=context)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    yield node, executor
    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown(context=context)


def spin_until(executor, condition, timeout=10.0):
    end_time = time.monotonic() + timeout
    while not condition() and time.monotonic() < end_time:
        executor.spin_once(timeout_sec=0.1)
    return condition()


def test_get_republished_returns_transformed_messages(node):
    node, executor = node
    received = []
    node.create_subscription(String, 'republisher_out', lambda msg: received.append(msg.data), 10)
    pub = node.create_publisher(String, 'republisher_in', 10)

    def transform(msg):
        if msg.data.endswith('drop'):
            return None
        # Return a new message, leaving the received one unchanged
        return String(data=msg.data.replace('Hello', 'Aloha'))

    republisher = DataRepublisher(node, 'republisher_in', 'republisher_out', String, transform)
    try:
        assert spin_until(executor, lambda: pub.get_subscription_count() > 0 and
                          node.count_publishers('republisher_out') > 0)
        for data in ['Hello 0', 'Hello drop', 'Hello 1']:
            pub.publish(String(data=data))
        assert spin_until(executor, lambda: len(received) == 2)

        assert republisher.get_num_received() == 3
        assert republisher.get_num_republished() == 2
        assert [m.data for m in republisher.get_republished()] == ['Aloha 0', 'Aloha 1']
        assert received == ['Aloha 0', 'Aloha 1']
    finally:
        republisher.shutdown()
