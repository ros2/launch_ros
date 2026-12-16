# Copyright 2018-2020 Open Source Robotics Foundation, Inc.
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

"""Module containing ROS specific adapters and their initialization."""

import os
import re
import secrets
import socket
import threading
from typing import List
from typing import Optional

import launch
import launch.events

import rclpy
from rclpy.executors import SingleThreadedExecutor


def _generate_node_name() -> str:
    """
    Generate a node name that is unique across hosts and PID namespaces.

    A PID is only unique within a single PID namespace, e.g. `ros2 launch` is
    PID 1 in every container that uses it as the entrypoint.
    The host name does not help either when containers share the host network,
    hence the random suffix.
    """
    # Node names can only contain alphanumerics and underscores.
    hostname = re.sub('[^A-Za-z0-9]+', '_', socket.gethostname())[:63].strip('_')
    return '_'.join(filter(None, [
        'launch_ros', hostname, str(os.getpid()), secrets.token_hex(8)
    ]))


class ROSAdapter:
    """Wraps rclpy API to ease ROS node usage in `launch_ros` actions."""

    def __init__(
        self,
        *,
        argv: Optional[List[str]] = None,
        autostart: bool = True
    ):
        """
        Construct adapter.

        :param: argv List of global arguments for rclpy context initialization.
        :param: autostart Whether to start adapter on construction or not.
        """
        # Do not use `None` here, as `rclpy.init` will use `sys.argv` in that case.
        self.__argv = [] if argv is None else argv
        self.__ros_context = None
        self.__ros_node = None
        self.__ros_executor = None
        self.__ros_executor_thread = None
        self.__is_running = False

        if autostart:
            self.start()

    def start(self):
        """Start ROS adapter."""
        if self.__is_running:
            raise RuntimeError('Cannot start a ROS adapter that is already running')
        self.__ros_context = rclpy.Context()
        rclpy.init(args=self.__argv, context=self.__ros_context)
        self.__ros_node = rclpy.create_node(
            _generate_node_name(),
            context=self.__ros_context
        )
        self.__ros_executor = SingleThreadedExecutor(context=self.__ros_context)
        self.__is_running = True

        self.__ros_executor_thread = threading.Thread(target=self._run)
        self.__ros_executor_thread.start()

    def _run(self):
        try:
            self.__ros_executor.add_node(self.__ros_node)
            while self.__is_running:
                # TODO(wjwwood): switch this to `spin()` when it considers
                #   asynchronously added subscriptions.
                #   see: https://github.com/ros2/rclpy/issues/188
                self.__ros_executor.spin_once(timeout_sec=1.0)
        except KeyboardInterrupt:
            pass
        finally:
            self.__ros_executor.remove_node(self.__ros_node)

    def shutdown(self):
        """Shutdown ROS adapter."""
        if not self.__is_running:
            raise RuntimeError('Cannot shutdown a ROS adapter that is not running')
        self.__is_running = False
        self.__ros_executor_thread.join()
        self.__ros_executor.shutdown()
        self.__ros_node.destroy_node()
        rclpy.shutdown(context=self.__ros_context)
        self.__ros_executor_thread = None
        self.__ros_node = None

    @property
    def argv(self):
        return self.__argv

    @property
    def ros_context(self):
        return self.__ros_context

    @property
    def ros_node(self):
        return self.__ros_node

    @property
    def ros_executor(self):
        return self.__ros_executor

    def run_in_spin_thread(self, callback, *args, **kwargs):
        """
        Run a callback in the executor spin thread and return its result.

        Creating or destroying entities (subscriptions, clients, services,
        timers, ...) on :attr:`ros_node` from a thread other than the executor
        spin thread races with the wait set the executor builds in `_run`,
        which can crash the process at the rcl layer (observed as an access
        violation on Windows). Marshalling such calls to the spin thread makes
        them inherently safe, as all entity mutation then happens on the same
        thread that builds the wait set.
        """
        if not self.__is_running or threading.current_thread() is self.__ros_executor_thread:
            # No spin thread to race with, or already on it; call directly.
            return callback(*args, **kwargs)

        result = []
        exception = []
        done = threading.Event()

        def _task():
            # Never let an exception propagate into the executor, as the spin
            # loop in `_run` would re-raise it and exit; capture it here and
            # re-raise it in the calling thread instead.
            try:
                result.append(callback(*args, **kwargs))
            except Exception as e:
                exception.append(e)
            finally:
                done.set()

        # `Executor.create_task` is thread-safe and wakes the executor, so the
        # task is executed promptly even if the executor is mid-wait.
        self.__ros_executor.create_task(_task)
        while not done.wait(timeout=0.1):
            if not self.__is_running:
                # The adapter is shutting down; once the spin thread has exited
                # the task can no longer run, so fall back to calling directly.
                self.__ros_executor_thread.join()
                if done.is_set():
                    break
                return callback(*args, **kwargs)
        if exception:
            raise exception[0]
        return result[0]


def get_ros_adapter(context: launch.LaunchContext):
    """
    Get the ROS adapter managed by the given launch context.

    If no adapter is found, one will be created.

    This function is reentrant but concurrent calls on the
    same `context` are not safe.
    """
    if not hasattr(context.locals, 'ros_adapter'):
        ros_adapter = ROSAdapter()
        context.extend_globals({'ros_adapter': ros_adapter})
        context.register_event_handler(launch.event_handlers.OnShutdown(
            on_shutdown=lambda *args, **kwargs: ros_adapter.shutdown()
        ))
    return context.locals.ros_adapter


def get_ros_node(context: launch.LaunchContext):
    """
    Get the ROS node managed by the given launch context.

    If no node is found, one will be created.

    This function is reentrant but concurrent calls on the
    same `context` are not safe.
    """
    return get_ros_adapter(context).ros_node
