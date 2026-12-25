# Copyright 2026 usb_cam Authors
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

"""
Load composable nodes into a container and restart it on failure.

``launch_ros``'s ``LoadComposableNodes`` only logs a failed ``load_node``
service response.  The container process keeps running (without the failed
component), so the launch's ``respawn=True`` never triggers and a camera
failing during startup leaves an empty fused container alive forever.

``LoadComposableNodesOrRestart`` performs the same load but terminates the
container process when a component cannot be loaded (service failure,
exception, timeout), so the launch respawn policy restarts the whole fused
camera stack.
"""

import os
import signal
import threading
import time

from composition_interfaces.srv import LoadNode
from launch.action import Action
import launch.logging
from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
from launch_ros.ros_adapters import get_ros_node
from launch_ros.utilities import add_node_name

# A healthy usb_cam component needs a few seconds to construct (device open,
# stabilization wait).  A component whose load service never appears or whose
# load request never completes is treated as failed after this timeout.
DEFAULT_LOAD_TIMEOUT_S = 60.0


def process_alive(pid):
    """Return False if ``pid`` is missing or a zombie; True otherwise."""
    if not pid:
        return True
    try:
        with open(f'/proc/{pid}/stat', 'rb') as stat_file:
            stat = stat_file.read()
    except FileNotFoundError:
        return False
    except OSError:
        return True
    closing = stat.rfind(b')')
    if closing == -1 or closing + 2 >= len(stat):
        return True
    # /proc/<pid>/stat: "pid (comm) state ..."; comm may contain spaces and
    # parentheses, so read the state after the last ')'.
    return stat[closing + 2:closing + 3] != b'Z'


def terminate_process(pid):
    """
    SIGKILL ``pid``; return False if it was already gone or cannot be killed.

    SIGKILL is intentional: a partially initialized component may block its
    destructor on a wedged V4L2 fd (the same reason ``UsbCamNode::fatalExit``
    uses ``_Exit``), and launch only respawns the container after it exits.
    """
    if not pid:
        return False
    try:
        os.kill(pid, signal.SIGKILL)
    except ProcessLookupError:
        return False
    except OSError:
        return False
    return True


class LoadComposableNodesOrRestart(Action):
    """Load nodes sequentially; kill the container when loading fails."""

    def __init__(self, *, composable_node_descriptions, target_container,
                 container_pid, timeout_s=DEFAULT_LOAD_TIMEOUT_S):
        super().__init__()
        self.__composable_node_descriptions = list(composable_node_descriptions)
        self.__target_container = target_container
        self.__container_pid = container_pid
        self.__timeout_s = timeout_s
        self.__logger = launch.logging.get_logger(__name__)

    @property
    def container_name(self):
        return self.__target_container.node_name

    @property
    def container_pid(self):
        return self.__container_pid

    def execute(self, context):
        """Start loading in the background (launch must not block)."""
        client = get_ros_node(context).create_client(
            LoadNode,
            f'{self.__target_container.node_name}/_container/load_node',
        )
        # Build requests before execute() returns, matching launch_ros: the
        # launch context may change when execute() exits.
        requests = [
            get_composable_node_load_request(description, context)
            for description in self.__composable_node_descriptions
        ]
        deadline = time.monotonic() + self.__timeout_s
        context.add_completion_future(
            context.asyncio_loop.run_in_executor(
                None, self._load_in_sequence, requests, context, client, deadline)
        )
        return None

    def _load_in_sequence(self, requests, context, client, deadline):
        for request in requests:
            if not self._load_one(request, context, client, deadline):
                return

    def _load_one(self, request, context, client, deadline):
        while not client.wait_for_service(timeout_sec=1.0):
            if context.is_shutdown or not process_alive(self.__container_pid):
                return False
            if time.monotonic() > deadline:
                self._restart_container(
                    'timed out waiting for the load_node service of container '
                    f"'{self.__target_container.node_name}'")
                return False
        if not process_alive(self.__container_pid):
            return False
        if time.monotonic() > deadline:
            self._restart_container(
                'timed out before loading node '
                f"'{request.node_name or request.plugin_name}' into container "
                f"'{self.__target_container.node_name}'")
            return False

        event = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: event.set())
        while not event.wait(1.0):
            if context.is_shutdown:
                future.cancel()
                return False
            if not process_alive(self.__container_pid):
                future.cancel()
                return False
            if time.monotonic() > deadline:
                future.cancel()
                self._restart_container(
                    "timed out loading node '{}' of type '{}' into container '{}'".format(
                        request.node_name, request.plugin_name,
                        self.__target_container.node_name))
                return False

        if future.exception() is not None:
            self._restart_container(
                "load_node request for '{}' failed: {}".format(
                    request.node_name or request.plugin_name, future.exception()))
            return False
        response = future.result()
        node_name = response.full_node_name if response.full_node_name else request.node_name
        if response.success:
            if node_name:
                add_node_name(context, node_name)
            self.__logger.info(
                "Loaded node '{}' in container '{}'".format(
                    response.full_node_name, self.__target_container.node_name))
            return True
        self._restart_container(
            "Failed to load node '{}' of type '{}' in container '{}': {}".format(
                node_name, request.plugin_name, self.__target_container.node_name,
                response.error_message))
        return False

    def _restart_container(self, reason):
        self.__logger.error(
            "{}; terminating container '{}' (pid {}) so the launch respawns it".format(
                reason, self.__target_container.node_name, self.__container_pid))
        if not terminate_process(self.__container_pid):
            self.__logger.error(
                "could not terminate container '{}' (pid {}); it is already gone or "
                'cannot be signalled'.format(
                    self.__target_container.node_name, self.__container_pid))
